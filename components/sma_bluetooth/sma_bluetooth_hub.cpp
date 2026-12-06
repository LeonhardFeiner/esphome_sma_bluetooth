/* MIT License — based on work by Lupo135, darrylb123, keerekeerweere */

#include "sma_bluetooth_hub.h"
#include "sma_inverter_device.h"
#include "esphome/core/application.h"
#include "esphome/core/log.h"
#include "esp_idf_version.h"
#include "nvs_flash.h"
#include "nvs.h"

#include <algorithm>
#include <strings.h>

namespace esphome {
namespace sma_bluetooth {

static const char *const TAG = "sma_bluetooth";

SmaBluetoothHub *SmaBluetoothHub::instance_ = nullptr;

// ============================================================
//  ESPHome lifecycle
// ============================================================

void SmaBluetoothHub::setup() {
  ESP_LOGCONFIG(TAG, "Setting up SMA Bluetooth Hub...");
  instance_ = this;
  device_mutex_ = xSemaphoreCreateMutex();
  if (device_mutex_ == nullptr) {
    mark_failed();
    return;
  }

  // Default passwords if none configured
  if (passwords_.empty()) {
    passwords_.push_back("0000");
    passwords_.push_back("1111");
  }

  // Restore cached inverter MACs from NVS (for autodiscovery persistence across reboots).
  // With discovery disabled, every inverter comes from configuration. Wipe NVS cache
  // to prevent unbounded growth across reboots.
  if (discovery_enabled_) {
    restore_cached_inverters_();
  } else {
    erase_nvs_cache();
  }

  // Pre-create devices + sensors for all known inverters (configured or cached)
  // so they are registered BEFORE the API sends list_entities to HA.
  pre_create_devices_();

  if (!init_bt_stack()) {
    ESP_LOGE(TAG, "BT stack init failed");
    mark_failed();
    return;
  }

  bt_initialized_ = true;

  // Start the FreeRTOS BT task on core 0
  if (xTaskCreatePinnedToCore(bt_task_entry, "sma_bt", 8192, this, 2,
                            (TaskHandle_t *)&bt_task_handle_, 0) != pdPASS) {
    ESP_LOGE(TAG, "Could not start BT task");
    mark_failed();
    return;
  }
  ESP_LOGI(TAG, "BT task launched");

  // Start lightweight HTTP server for on-demand history streaming on core 1
  history_done_sem_ = xSemaphoreCreateBinary();
  xTaskCreatePinnedToCore(http_server_task, "sma_http", 4096, this, 1,
                          (TaskHandle_t *)&http_server_task_handle_, 1);
  ESP_LOGI(TAG, "History HTTP server task launched on port 8234");
}

void SmaBluetoothHub::loop() {
  App.feed_wdt();

  // Publish sensor data from any device that has fresh data
  bool new_sensors_created = false;
  for (auto *device : get_devices_()) {
    if (device->publish_sensors()) new_sensors_created = true;
  }

  // If new auto-sensors were just created at runtime, wait for the BT task to
  // finish one full poll cycle before rebooting. This minimizes reboot count by
  // letting all discovered inverters create their sensors in one pass.
  if (new_sensors_created) {
    reboot_pending_ = true;
    poll_cycle_complete_ = false;  // clear stale signal from previous cycle
    ESP_LOGI(TAG, "New sensors created — will reboot after current poll cycle completes...");
  }

  if (reboot_pending_ && poll_cycle_complete_ && !should_stop()) {
    poll_cycle_complete_ = false;
    reboot_pending_ = false;
    ESP_LOGW(TAG, "Poll cycle complete — rebooting in 3s so Home Assistant discovers all sensors...");
    this->set_timeout("reboot_for_sensors", 3000, [this]() {
      if (should_stop()) {
        reboot_pending_ = true;
        return;
      }
      App.safe_reboot();
    });
  }

  // Monitor task health
  if (task_error_) {
    ESP_LOGE(TAG, "BT task failed to initialize");
    mark_failed();
  }
}

void SmaBluetoothHub::on_shutdown() {
  stop_task_ = true;
  set_paused(true);
}

void SmaBluetoothHub::set_paused(bool paused) {
  paused_ = paused;
  if (!paused || !spp_mutex_) return;
  xSemaphoreTake(spp_mutex_, portMAX_DELAY);
  spp_session_.cancel();
  uint32_t handle = spp_handle_;
  bt_connected_ = false;
  xSemaphoreGive(spp_mutex_);
  if (handle != 0) esp_spp_disconnect(handle);
}

void SmaBluetoothHub::dump_config() {
  ESP_LOGCONFIG(TAG, "SMA Bluetooth Hub:");
  ESP_LOGCONFIG(TAG, "  Discovery: %s", discovery_enabled_ ? "enabled" : "disabled");
  ESP_LOGCONFIG(TAG, "  Query delay: %u ms", query_delay_ms_);
  ESP_LOGCONFIG(TAG, "  Inter-inverter delay: %u ms", inter_inverter_delay_ms_);
  ESP_LOGCONFIG(TAG, "  Default passwords: %d configured", (int)passwords_.size());
  ESP_LOGCONFIG(TAG, "  Inverter configs: %d", (int)inverter_configs_.size());
  ESP_LOGCONFIG(TAG, "  Registered devices: %d", (int)get_devices_().size());
  ESP_LOGCONFIG(TAG, "  Free heap: %u bytes", esp_get_free_heap_size());
}

void SmaBluetoothHub::register_device(SmaInverterDevice *device) {
  if (device_mutex_) xSemaphoreTake(device_mutex_, portMAX_DELAY);
  devices_.push_back(device);
  if (device_mutex_) xSemaphoreGive(device_mutex_);
}

std::vector<SmaInverterDevice *> SmaBluetoothHub::get_devices_() const {
  if (device_mutex_) xSemaphoreTake(device_mutex_, portMAX_DELAY);
  auto devices = devices_;
  if (device_mutex_) xSemaphoreGive(device_mutex_);
  return devices;
}

// ============================================================
//  BT stack initialization
// ============================================================

bool SmaBluetoothHub::init_bt_stack() {
  rx_stream_buf_ = xStreamBufferCreate(4096, 1);
  bt_event_group_ = xEventGroupCreate();
  spp_mutex_ = xSemaphoreCreateMutex();
  if (!rx_stream_buf_ || !bt_event_group_ || !spp_mutex_) {
    ESP_LOGE(TAG, "Failed to create FreeRTOS primitives");
    return false;
  }

  // Release BLE memory — we only need Classic BT
  esp_err_t ret = esp_bt_controller_mem_release(ESP_BT_MODE_BLE);
  if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
    ESP_LOGW(TAG, "mem_release BLE: %s", esp_err_to_name(ret));
  }

  esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
  ret = esp_bt_controller_init(&bt_cfg);
  if (ret != ESP_OK) { ESP_LOGE(TAG, "controller_init: %s", esp_err_to_name(ret)); return false; }

  ret = esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT);
  if (ret != ESP_OK) { ESP_LOGE(TAG, "controller_enable: %s", esp_err_to_name(ret)); return false; }

  ret = esp_bluedroid_init();
  if (ret != ESP_OK) { ESP_LOGE(TAG, "bluedroid_init: %s", esp_err_to_name(ret)); return false; }

  ret = esp_bluedroid_enable();
  if (ret != ESP_OK) { ESP_LOGE(TAG, "bluedroid_enable: %s", esp_err_to_name(ret)); return false; }

  ret = esp_bt_gap_register_callback(gap_callback);
  if (ret != ESP_OK) { ESP_LOGE(TAG, "gap_register: %s", esp_err_to_name(ret)); return false; }

  ret = esp_spp_register_callback(spp_callback);
  if (ret != ESP_OK) { ESP_LOGE(TAG, "spp_register: %s", esp_err_to_name(ret)); return false; }

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
  esp_spp_cfg_t spp_cfg = {
      .mode = ESP_SPP_MODE_CB,
      .enable_l2cap_ertm = true,
      .tx_buffer_size = 0,
  };
  ret = esp_spp_enhanced_init(&spp_cfg);
#else
  ret = esp_spp_init(ESP_SPP_MODE_CB);
#endif
  if (ret != ESP_OK) { ESP_LOGE(TAG, "spp_init: %s", esp_err_to_name(ret)); return false; }

  const char pin[] = "0000";
  esp_bt_gap_set_device_name("ESP32toSMA");
  esp_bt_gap_set_pin(ESP_BT_PIN_TYPE_FIXED, 4, (uint8_t *)pin);
  esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);

  return true;
}

// ============================================================
//  Static BT callbacks
// ============================================================

void SmaBluetoothHub::spp_callback(esp_spp_cb_event_t event, esp_spp_cb_param_t *param) {
  auto *self = instance_;
  if (!self) return;

  switch (event) {
    case ESP_SPP_INIT_EVT:
      ESP_LOGD(TAG, "SPP_INIT_EVT status=%d", param->init.status);
      if (param->init.status == ESP_SPP_SUCCESS)
        xEventGroupSetBits(self->bt_event_group_, BT_EVT_SPP_INIT);
      break;

    case ESP_SPP_DISCOVERY_COMP_EVT: {
      xSemaphoreTake(self->spp_mutex_, portMAX_DELAY);
      if (!self->spp_session_.finish_discovery()) {
        xSemaphoreGive(self->spp_mutex_);
        break;
      }
      if (param->disc_comp.status == ESP_SPP_SUCCESS && param->disc_comp.scn_num > 0) {
        self->discovered_scn_ = param->disc_comp.scn[0];
        ESP_LOGD(TAG, "SPP discovery: SCN=%d", self->discovered_scn_);
      } else {
        self->discovered_scn_ = 1;  // fallback
        ESP_LOGW(TAG, "SPP discovery failed, using SCN=1");
      }
      xEventGroupSetBits(self->bt_event_group_, BT_EVT_DISC_DONE);
      xSemaphoreGive(self->spp_mutex_);
      break;
    }

    case ESP_SPP_CL_INIT_EVT:
      xSemaphoreTake(self->spp_mutex_, portMAX_DELAY);
      if (self->spp_session_.client_initialized(
              param->cl_init.status == ESP_SPP_SUCCESS, param->cl_init.handle)) {
        xEventGroupSetBits(self->bt_event_group_, BT_EVT_DISCONNECTED);
      }
      xSemaphoreGive(self->spp_mutex_);
      break;

    case ESP_SPP_OPEN_EVT: {
      xSemaphoreTake(self->spp_mutex_, portMAX_DELAY);
      bool accepted = self->spp_session_.finish_open(
          param->open.status == ESP_SPP_SUCCESS, param->open.rem_bda, self->should_stop());
      if (accepted) {
        self->spp_handle_ = param->open.handle;
        self->bt_connected_ = true;
        xEventGroupSetBits(self->bt_event_group_, BT_EVT_CONNECTED);
      } else {
        xEventGroupSetBits(self->bt_event_group_, BT_EVT_DISCONNECTED);
      }
      xSemaphoreGive(self->spp_mutex_);
      if (!accepted && param->open.status == ESP_SPP_SUCCESS)
        esp_spp_disconnect(param->open.handle);
      break;
    }

    case ESP_SPP_CLOSE_EVT:
      xSemaphoreTake(self->spp_mutex_, portMAX_DELAY);
      if (self->spp_session_.close_pending(param->close.handle))
        xEventGroupSetBits(self->bt_event_group_, BT_EVT_DISCONNECTED);
      if (param->close.handle == self->spp_handle_) {
        self->bt_connected_ = false;
        self->spp_handle_ = 0;
        xEventGroupSetBits(self->bt_event_group_, BT_EVT_DISCONNECTED);
      }
      xSemaphoreGive(self->spp_mutex_);
      break;

    case ESP_SPP_DATA_IND_EVT:
      if (self->bt_connected_ && param->data_ind.handle == self->spp_handle_ &&
          param->data_ind.len > 0 && self->rx_stream_buf_) {
        size_t written = xStreamBufferSend(self->rx_stream_buf_, param->data_ind.data,
                                           param->data_ind.len, 0);
        if (written != param->data_ind.len) {
          self->bt_connected_ = false;
          esp_spp_disconnect(param->data_ind.handle);
          xEventGroupSetBits(self->bt_event_group_, BT_EVT_DISCONNECTED);
        }
      }
      break;

    default:
      break;
  }
}

void SmaBluetoothHub::gap_callback(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param) {
  auto *self = instance_;
  if (!self) return;

  switch (event) {
    case ESP_BT_GAP_DISC_RES_EVT: {
      // Device discovered during GAP inquiry
      DiscoveredDevice dev;
      memcpy(dev.mac, param->disc_res.bda, 6);

      // Extract device name from properties
      for (int i = 0; i < param->disc_res.num_prop; i++) {
        if (param->disc_res.prop[i].type == ESP_BT_GAP_DEV_PROP_BDNAME) {
          const char *name = (const char *)param->disc_res.prop[i].val;
          int len = param->disc_res.prop[i].len;
          dev.name = std::string(name, len);
          break;
        }
      }

      // Filter: only accept devices with "SMA" prefix
      if (dev.name.size() >= 3 &&
          (dev.name[0] == 'S' || dev.name[0] == 's') &&
          (dev.name[1] == 'M' || dev.name[1] == 'm') &&
          (dev.name[2] == 'A' || dev.name[2] == 'a')) {
        ESP_LOGD(TAG, "Discovered SMA device: %s [%02X:%02X:%02X:%02X:%02X:%02X]",
                 dev.name.c_str(),
                 dev.mac[0], dev.mac[1], dev.mac[2],
                 dev.mac[3], dev.mac[4], dev.mac[5]);
        xSemaphoreTake(self->device_mutex_, portMAX_DELAY);
        self->discovered_.push_back(dev);
        xSemaphoreGive(self->device_mutex_);
      }
      break;
    }

    case ESP_BT_GAP_DISC_STATE_CHANGED_EVT:
      if (param->disc_st_chg.state == ESP_BT_GAP_DISCOVERY_STOPPED) {
        ESP_LOGD(TAG, "GAP discovery completed");
        self->discovery_complete_ = true;
      }
      break;

    case ESP_BT_GAP_AUTH_CMPL_EVT:
      if (param->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS) {
        ESP_LOGD(TAG, "BT auth success: %s", param->auth_cmpl.device_name);
      } else {
        ESP_LOGW(TAG, "BT auth failed: status=%d", param->auth_cmpl.stat);
      }
      break;

    case ESP_BT_GAP_PIN_REQ_EVT: {
      esp_bt_pin_code_t pin = {'0', '0', '0', '0'};
      esp_bt_gap_pin_reply(param->pin_req.bda, true, 4, pin);
      break;
    }

    default:
      break;
  }
}

// ============================================================
//  BT I/O methods (called from device protocol methods)
// ============================================================

void SmaBluetoothHub::bt_send_packet(uint8_t *data, uint16_t len) {
  if (should_stop() || !bt_connected_ || spp_handle_ == 0) {
    ESP_LOGW(TAG, "bt_send_packet: not connected");
    return;
  }
  esp_err_t err = esp_spp_write((uint32_t)spp_handle_, len, data);
  if (err != ESP_OK) {
    ESP_LOGW(TAG, "esp_spp_write: %s", esp_err_to_name(err));
  }
}

uint8_t SmaBluetoothHub::bt_get_byte(uint32_t timeout_ms) {
  uint8_t byte = 0;
  TickType_t start = xTaskGetTickCount();
  TickType_t timeout = pdMS_TO_TICKS(timeout_ms);
  while (!should_stop() && bt_connected_) {
    TickType_t elapsed = xTaskGetTickCount() - start;
    if (elapsed >= timeout) break;
    TickType_t wait = std::min(timeout - elapsed, pdMS_TO_TICKS(100));
    if (xStreamBufferReceive(rx_stream_buf_, &byte, 1, wait) == 1) {
      read_timeout_ = false;
      return byte;
    }
  }
  read_timeout_ = true;
  return 0;
}

void SmaBluetoothHub::bt_flush_rx() {
  if (!rx_stream_buf_) return;
  uint8_t tmp[64];
  for (size_t discarded = 0; discarded < 4096 &&
       xStreamBufferReceive(rx_stream_buf_, tmp, sizeof(tmp), 0) > 0; discarded += sizeof(tmp)) {
    // discard
  }
}

// ============================================================
//  SPP connection management
// ============================================================

bool SmaBluetoothHub::wait_or_stop(uint32_t delay_ms) const {
  const TickType_t start = xTaskGetTickCount();
  const TickType_t duration = pdMS_TO_TICKS(delay_ms);
  while (!should_stop()) {
    TickType_t elapsed = xTaskGetTickCount() - start;
    if (elapsed >= duration) return true;
    vTaskDelay(std::min(duration - elapsed, std::max<TickType_t>(1, pdMS_TO_TICKS(100))));
  }
  return false;
}

EventBits_t SmaBluetoothHub::wait_bt_event_(EventBits_t events, uint32_t timeout_ms) {
  const TickType_t start = xTaskGetTickCount();
  const TickType_t timeout = pdMS_TO_TICKS(timeout_ms);
  while (!should_stop()) {
    TickType_t elapsed = xTaskGetTickCount() - start;
    if (elapsed >= timeout) break;
    EventBits_t bits = xEventGroupWaitBits(bt_event_group_, events, pdFALSE, pdFALSE,
        std::min(timeout - elapsed, std::max<TickType_t>(1, pdMS_TO_TICKS(100))));
    if (bits & events) return bits;
  }
  return 0;
}

bool SmaBluetoothHub::spp_connect(const uint8_t mac[6]) {
  // Retry the entire SPP connect sequence (discovery + connect) once on failure.
  // Some inverters need a second attempt after the BT link warms up.
  for (int attempt = 0; attempt < 2; attempt++) {
    if (should_stop()) return false;
    if (attempt > 0) {
      ESP_LOGD(TAG, "SPP connect retry (attempt %d)", attempt + 1);
      // Tear down any partial connection (ACL link may exist even without SPP handle)
      spp_disconnect_full(mac);
      if (!wait_or_stop(3000)) return false;
    }

    xSemaphoreTake(spp_mutex_, portMAX_DELAY);
    bool started = !should_stop() && spp_session_.begin_discovery(mac);
    xEventGroupClearBits(bt_event_group_, BT_EVT_DISC_DONE | BT_EVT_CONNECTED | BT_EVT_DISCONNECTED);
    xSemaphoreGive(spp_mutex_);
    if (!started) {
      ESP_LOGD(TAG, "Waiting for previous SPP request to finish");
      return false;
    }
    bt_flush_rx();

    // Phase 1: SPP service discovery
    ESP_LOGD(TAG, "SPP discovery for %02X:%02X:%02X:%02X:%02X:%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    esp_err_t err = esp_spp_start_discovery((uint8_t *)mac);
    if (err != ESP_OK) {
      ESP_LOGE(TAG, "spp_start_discovery: %s", esp_err_to_name(err));
      xSemaphoreTake(spp_mutex_, portMAX_DELAY);
      spp_session_.finish_discovery();
      xSemaphoreGive(spp_mutex_);
      continue;
    }

    EventBits_t bits = wait_bt_event_(BT_EVT_DISC_DONE, 20000);
    if (!(bits & BT_EVT_DISC_DONE)) {
      spp_disconnect();
      return false;
    }

    // Phase 2: SPP connect
    ESP_LOGD(TAG, "SPP connecting, SCN=%d", discovered_scn_);
    xSemaphoreTake(spp_mutex_, portMAX_DELAY);
    started = !should_stop() && spp_session_.begin_open();
    xEventGroupClearBits(bt_event_group_, BT_EVT_CONNECTED | BT_EVT_DISCONNECTED);
    xSemaphoreGive(spp_mutex_);
    if (!started) {
      spp_disconnect();
      return false;
    }

    err = esp_spp_connect(ESP_SPP_SEC_AUTHENTICATE, ESP_SPP_ROLE_MASTER,
                           discovered_scn_, (uint8_t *)mac);
    if (err != ESP_OK) {
      ESP_LOGE(TAG, "spp_connect: %s", esp_err_to_name(err));
      xSemaphoreTake(spp_mutex_, portMAX_DELAY);
      spp_session_.finish_open(false, mac, true);
      xSemaphoreGive(spp_mutex_);
      continue;
    }

    bits = wait_bt_event_(BT_EVT_CONNECTED | BT_EVT_DISCONNECTED, 30000);
    if (!(bits & BT_EVT_CONNECTED) || !bt_connected_ || spp_handle_ == 0 || should_stop()) {
      spp_disconnect();
      if (!(bits & BT_EVT_DISCONNECTED) || should_stop()) return false;
      continue;
    }

    ESP_LOGD(TAG, "SPP connected");
    return true;
  }

  spp_disconnect();
  return false;
}

void SmaBluetoothHub::spp_disconnect() {
  xSemaphoreTake(spp_mutex_, portMAX_DELAY);
  spp_session_.cancel();
  bt_connected_ = false;
  uint32_t handle = spp_handle_;
  xSemaphoreGive(spp_mutex_);
  if (handle != 0) {
    xEventGroupClearBits(bt_event_group_, BT_EVT_DISCONNECTED);
    esp_spp_disconnect(handle);
    // Wait briefly for disconnect event
    xEventGroupWaitBits(bt_event_group_, BT_EVT_DISCONNECTED,
                         pdFALSE, pdFALSE, pdMS_TO_TICKS(3000));
    // Always clear the handle — if the callback didn't arrive in time the
    // handle is stale and must not be used for the next connection attempt.
    xSemaphoreTake(spp_mutex_, portMAX_DELAY);
    if (spp_handle_ == handle) spp_handle_ = 0;
    xSemaphoreGive(spp_mutex_);
  }
  bt_connected_ = false;
}

void SmaBluetoothHub::spp_disconnect_full(const uint8_t mac[6]) {
  // First try graceful SPP disconnect
  spp_disconnect();

  // Also tear down the underlying ACL link — a failed SPP connect can leave
  // a stale HCI connection (spp_handle_==0 but ACL link still up), which
  // causes HCI command timeouts on subsequent discovery attempts.
  esp_err_t err = esp_bt_gap_remove_bond_device((uint8_t *)mac);
  if (err == ESP_OK) {
    ESP_LOGD(TAG, "Removed bond for clean reconnect");
  }
  // Small delay for the HCI disconnect to propagate
  wait_or_stop(500);
}

// ============================================================
//  Discovery
// ============================================================

void SmaBluetoothHub::run_discovery_scan() {
  xSemaphoreTake(device_mutex_, portMAX_DELAY);
  discovered_.clear();
  xSemaphoreGive(device_mutex_);
  discovery_complete_ = false;

  ESP_LOGD(TAG, "Starting GAP discovery scan...");
  esp_err_t err = esp_bt_gap_start_discovery(ESP_BT_INQ_MODE_GENERAL_INQUIRY, 10, 0);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "gap_start_discovery: %s", esp_err_to_name(err));
    return;
  }

  // Wait for discovery to complete (max ~13s)
  uint32_t start = xTaskGetTickCount();
  while (!discovery_complete_ && !should_stop()) {
    vTaskDelay(pdMS_TO_TICKS(500));
    if ((xTaskGetTickCount() - start) > pdMS_TO_TICKS(20000)) {
      ESP_LOGD(TAG, "GAP discovery timeout, cancelling");
      esp_bt_gap_cancel_discovery();
      break;
    }
  }
  if (!discovery_complete_) {
    esp_bt_gap_cancel_discovery();
    return;
  }

  // Process discovered devices
  xSemaphoreTake(device_mutex_, portMAX_DELAY);
  auto discovered = discovered_;
  xSemaphoreGive(device_mutex_);
  for (const auto &disc : discovered) {
    // Check configured inverters list
    if (!inverter_configs_.empty() && !is_configured(disc.mac)) {
      ESP_LOGD(TAG, "Skipping %s (not in inverters list)", disc.name.c_str());
      continue;
    }

    // Check if already registered
    if (find_device_by_mac(disc.mac) != nullptr) {
      ESP_LOGD(TAG, "Device %s already registered", disc.name.c_str());
      continue;
    }

    // Create new device
    auto *dev = create_discovered_device(disc.mac, disc.name);
    if (dev) {
      ESP_LOGD(TAG, "Auto-registered device: %s", disc.name.c_str());
    }
  }
}

bool SmaBluetoothHub::is_configured(const uint8_t mac[6]) const {
  for (const auto &entry : inverter_configs_) {
    if (memcmp(entry.mac, mac, 6) == 0) return true;
  }
  return false;
}

const InverterConfig *SmaBluetoothHub::find_inverter_config(const uint8_t mac[6]) const {
  for (const auto &entry : inverter_configs_) {
    if (memcmp(entry.mac, mac, 6) == 0) return &entry;
  }
  return nullptr;
}

SmaInverterDevice *SmaBluetoothHub::find_device_by_mac(const uint8_t mac[6]) const {
  for (auto *dev : get_devices_()) {
    if (memcmp(dev->bt_address(), mac, 6) == 0) return dev;
  }
  return nullptr;
}

SmaInverterDevice *SmaBluetoothHub::create_discovered_device(const uint8_t mac[6],
                                                               const std::string &bt_name) {
  if (get_devices_().size() >= max_devices_) {
    ESP_LOGW(TAG, "Discovery reached max_devices=%u", (unsigned)max_devices_);
    return nullptr;
  }
  auto *dev = new SmaInverterDevice();

  char mac_str[18];
  snprintf(mac_str, sizeof(mac_str), "%02X:%02X:%02X:%02X:%02X:%02X",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  dev->set_mac_address(std::string(mac_str));

  // Check inverter configs for per-inverter settings
  const auto *cfg = find_inverter_config(mac);
  if (cfg) {
    if (!cfg->password.empty()) {
      dev->set_password(cfg->password);
    }
    if (!cfg->name.empty()) {
      dev->set_name_prefix(cfg->name);
    }
  }

  // If no name prefix set from user config, leave it empty.
  // poll() will use serial number once it's known.

  register_device(dev);
  return dev;
}

void SmaBluetoothHub::trigger_discovery() {
  discovery_requested_ = true;
}

void SmaBluetoothHub::erase_nvs_cache() {
  nvs_handle_t handle;
  if (nvs_open("sma_bt", NVS_READWRITE, &handle) == ESP_OK) {
    nvs_erase_all(handle);
    nvs_commit(handle);
    nvs_close(handle);
    ESP_LOGW(TAG, "NVS cache erased — will rediscover on next cycle");
  }
}

// ============================================================
//  Night mode (simplified — based on time of day)
// ============================================================

bool SmaBluetoothHub::is_nighttime() const {
  time_t now = time(nullptr);
  if (now < MIN_VALID_TIME) return false;  // time not yet synced, don't sleep

  struct tm local_tm;
  localtime_r(&now, &local_tm);
  int hour = local_tm.tm_hour;
  // Consider night from 22:00 to 05:00
  return (hour >= 22 || hour < 5);
}

// ============================================================
//  FreeRTOS BT task
// ============================================================

void SmaBluetoothHub::bt_task_entry(void *param) {
  auto *self = static_cast<SmaBluetoothHub *>(param);
  self->bt_task_loop();
}

void SmaBluetoothHub::bt_task_loop() {
  static const char *TTAG = "sma_bt_task";

  ESP_LOGD(TTAG, "BT task started, waiting for SPP init...");

  // Wait for SPP stack ready
  EventBits_t bits = xEventGroupWaitBits(bt_event_group_, BT_EVT_SPP_INIT,
                                          pdFALSE, pdFALSE, pdMS_TO_TICKS(15000));
  if (!(bits & BT_EVT_SPP_INIT)) {
    ESP_LOGE(TTAG, "Timeout waiting for SPP init");
    task_error_ = true;
    bt_task_handle_ = nullptr;
    vTaskDelete(nullptr);
    return;
  }

  ESP_LOGI(TTAG, "SPP ready, starting poll loop");
  uint32_t last_discovery_ms = 0;
  bool nvs_passwords_saved = false;

  while (!stop_task_) {
    // Service on-demand historical data streaming request
    if (pending_history_sock_ >= 0) {
      handle_history_streaming();
    }

    // External pause gate (see set_paused())
    if (paused_) {
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }

    // Night mode check
    if (is_nighttime()) {
      ESP_LOGD(TTAG, "Night mode, sleeping 60 s");
      wait_or_stop(60 * 1000);
      continue;
    }

    // Run discovery periodically if enabled
    bool requested = discovery_requested_.exchange(false);
    if (discovery_enabled_ || requested) {
      uint32_t now_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
      if (requested || last_discovery_ms == 0 || (now_ms - last_discovery_ms) > 5 * 60 * 1000) {
        run_discovery_scan();
        last_discovery_ms = now_ms;
      }
    }

    // No devices? Wait and retry
    auto devices = get_devices_();
    if (devices.empty()) {
      ESP_LOGD(TTAG, "No devices registered, waiting 30s...");
      wait_or_stop(30000);
      continue;
    }

    // Poll each device sequentially
    bool any_polled = false;
    for (auto *device : devices) {
      if (stop_task_ || paused_) break;

      // Check if it's time to poll this device
      uint32_t now_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
      if (device->last_poll_ms() != 0 &&
          (now_ms - device->last_poll_ms()) < device->update_interval_ms()) {
        continue;
      }

      // Exponential backoff on errors
      if (device->consecutive_errors() >= 3) {
        uint32_t backoff = std::min(device->consecutive_errors(), uint32_t(10)) * 30000;
        if (device->last_poll_ms() != 0 &&
            (now_ms - device->last_poll_ms()) < backoff) {
          continue;
        }
      }

      ESP_LOGD(TTAG, "Polling %s...", device->mac_string().c_str());

      bool ok = device->poll(this);
      // An intentional pause/shutdown is not an inverter failure.
      if (should_stop()) break;
      device->set_last_poll_ms(xTaskGetTickCount() * portTICK_PERIOD_MS);

      if (ok) {
        device->reset_errors();
        ESP_LOGD(TTAG, "Poll OK for %s", device->mac_string().c_str());
      } else {
        device->increment_errors();
        // Require >= 3 consecutive failed polls before zeroing out power readings
        // so transient RF interference or packet collisions do not drop power to 0 W.
        if (device->consecutive_errors() >= 3) {
          device->publish_unavailable();
        }
        if (device->consecutive_errors() <= 3) {
          ESP_LOGD(TTAG, "Poll failed for %s (errors: %lu)",
                   device->mac_string().c_str(), (unsigned long)device->consecutive_errors());
        } else {
          ESP_LOGW(TTAG, "Poll failed for %s (errors: %lu)",
                   device->mac_string().c_str(), (unsigned long)device->consecutive_errors());
        }

      }

      any_polled = true;

      // Inter-inverter delay
      if (!stop_task_) {
        wait_or_stop(inter_inverter_delay_ms_);
      }
    }

    // Signal main loop that one full pass through all devices is done.
    // Never schedule the discovery reboot while a user has paused polling.
    if (any_polled && !should_stop()) {
      // Save working passwords to NVS after first successful cycle
      if (!nvs_passwords_saved || reboot_pending_) {
        save_cached_inverters_();
        nvs_passwords_saved = true;
      }
      poll_cycle_complete_ = true;
    }

    if (!any_polled) {
      // All devices recently polled; sleep until next one is due
      wait_or_stop(5000);
    }
  }

  ESP_LOGI(TTAG, "BT task stopping");
  bt_task_handle_ = nullptr;
  vTaskDelete(nullptr);
}

// ============================================================
//  NVS cache — persist discovered inverter MACs across reboots
// ============================================================

static const char *NVS_NAMESPACE = "sma_bt";
static const char *NVS_KEY_COUNT = "inv_count";
// Keys: "inv_mac_0", "inv_mac_1", ... store MAC strings
// Keys: "inv_name_0", "inv_name_1", ... store name prefixes
// Keys: "inv_pw_0", "inv_pw_1", ... store working passwords

// Case-insensitive MAC string comparison
bool SmaBluetoothHub::same_mac_(const std::string &a, const std::string &b) {
  return a.size() == b.size() && strcasecmp(a.c_str(), b.c_str()) == 0;
}

void SmaBluetoothHub::save_cached_inverters_() {
  if (!discovery_enabled_) return;  // Cache only serves discovery mode
  nvs_handle_t handle;
  esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
  if (err != ESP_OK) {
    ESP_LOGW(TAG, "NVS open failed: %s", esp_err_to_name(err));
    return;
  }

  // Deduplicate entries by MAC to ensure one entry per unique inverter
  std::vector<SmaInverterDevice *> unique;
  for (auto *dev : get_devices_()) {
    bool dup = false;
    for (auto *u : unique) {
      if (same_mac_(u->mac_string(), dev->mac_string())) { dup = true; break; }
    }
    if (!dup && unique.size() < 255) unique.push_back(dev);
  }

  uint8_t count = (uint8_t) unique.size();
  nvs_set_u8(handle, NVS_KEY_COUNT, count);

  for (uint8_t i = 0; i < count; i++) {
    char key_mac[16];
    snprintf(key_mac, sizeof(key_mac), "inv_mac_%u", i);
    nvs_set_str(handle, key_mac, unique[i]->mac_string().c_str());

    // Save working password if known
    char key_pw[16];
    snprintf(key_pw, sizeof(key_pw), "inv_pw_%u", i);
    if (unique[i]->has_password()) {
      nvs_set_str(handle, key_pw, unique[i]->password());
    } else {
      nvs_erase_key(handle, key_pw);
    }
  }

  nvs_commit(handle);
  nvs_close(handle);
  ESP_LOGD(TAG, "Cached %u inverter(s) to NVS", count);
}

void SmaBluetoothHub::restore_cached_inverters_() {
  nvs_handle_t handle;
  esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle);
  if (err != ESP_OK) {
    ESP_LOGI(TAG, "NVS open for read failed: %s (first boot?)", esp_err_to_name(err));
    return;
  }

  uint8_t count = 0;
  if (nvs_get_u8(handle, NVS_KEY_COUNT, &count) != ESP_OK || count == 0) {
    ESP_LOGI(TAG, "NVS: no cached inverter count (first boot)");
    nvs_close(handle);
    return;
  }

  ESP_LOGD(TAG, "NVS: found %u cached inverter(s)", count);

  for (uint8_t i = 0; i < count && cached_inverter_configs_.size() < max_devices_; i++) {
    char key_mac[16];
    snprintf(key_mac, sizeof(key_mac), "inv_mac_%u", i);

    char mac_buf[20] = {0};
    size_t mac_len = sizeof(mac_buf);

    esp_err_t mac_err = nvs_get_str(handle, key_mac, mac_buf, &mac_len);

    bool dup = false;
    if (mac_err == ESP_OK) {
      for (const auto &c : cached_inverter_configs_) {
        if (same_mac_(c.mac_string, mac_buf)) { dup = true; break; }
      }
    }
    if (mac_err == ESP_OK && dup) {
      ESP_LOGD(TAG, "  Skipping duplicate cached inverter[%u]: %s", i, mac_buf);
    } else if (mac_err == ESP_OK) {
      InverterConfig cfg;
      cfg.mac_string = mac_buf;
      cfg.parse_mac_from_string();

      // Restore working password if saved
      char key_pw[16];
      snprintf(key_pw, sizeof(key_pw), "inv_pw_%u", i);
      char pw_buf[16] = {0};
      size_t pw_len = sizeof(pw_buf);
      if (nvs_get_str(handle, key_pw, pw_buf, &pw_len) == ESP_OK && pw_buf[0] != '\0') {
        cfg.password = pw_buf;
        cfg.password_from_cache = true;
        ESP_LOGD(TAG, "  Restored password for inverter[%u]", i);
      }

      cached_inverter_configs_.push_back(cfg);
      ESP_LOGD(TAG, "  Restored cached inverter[%u]: %s", i, mac_buf);
    } else {
      ESP_LOGW(TAG, "  NVS read failed for inverter[%u]: %s", i,
               esp_err_to_name(mac_err));
    }
  }

  nvs_close(handle);
}

// ============================================================
//  Pre-create devices + sensors during setup()
// ============================================================

void SmaBluetoothHub::pre_create_devices_() {
  // Devices registered by the sensor: platform already have YAML-configured
  // sensors; mark auto-sensors as created so the first poll does not create
  // duplicates or trigger an unnecessary reboot.
  for (auto *dev : devices_) dev->skip_auto_sensors();

  // Merge configured inverters and cached (discovered) inverters.
  // Configured entries take priority; cached ones fill in the rest.
  std::vector<InverterConfig *> to_create;

  ESP_LOGD(TAG, "pre_create_devices_: %d configured, %d cached",
           (int)inverter_configs_.size(), (int)cached_inverter_configs_.size());

  for (auto &cfg : inverter_configs_) {
    to_create.push_back(&cfg);
  }

  for (auto &cached : cached_inverter_configs_) {
    // Skip if already in configured list
    bool already = false;
    for (const auto &cfg : inverter_configs_) {
      if (same_mac_(cfg.mac_string, cached.mac_string)) {
        already = true;
        break;
      }
    }
    // Also check against devices registered directly by sensor: platform
    for (const auto *dev : devices_) {
      if (same_mac_(dev->mac_string(), cached.mac_string)) { already = true; break; }
    }
    for (const auto *q : to_create) {
      if (same_mac_(q->mac_string, cached.mac_string)) { already = true; break; }
    }
    if (!already) {
      to_create.push_back(&cached);
    }
  }

  ESP_LOGD(TAG, "pre_create_devices_: will create %d device(s)", (int)to_create.size());

  for (auto *cfg : to_create) {
    if (find_device_by_mac(cfg->mac) != nullptr) continue;
    if (get_devices_().size() >= max_devices_) {
      ESP_LOGW(TAG, "Configured/cached inverters exceed max_devices=%u", (unsigned)max_devices_);
      break;
    }
    // Create the device
    auto *dev = new SmaInverterDevice();
    dev->set_mac_address(cfg->mac_string);
    if (!cfg->password.empty()) {
      if (cfg->password_from_cache) dev->set_working_password(cfg->password);
      else dev->set_password(cfg->password);
    }
    if (!cfg->name.empty()) dev->set_name_prefix(cfg->name);

    // Build device name: user-configured name > MAC (always stable)
    std::string prefix;
    if (!cfg->name.empty()) {
      prefix = cfg->name;
    } else {
      // MAC without colons for clean entity IDs
      std::string mac_clean = cfg->mac_string;
      mac_clean.erase(std::remove(mac_clean.begin(), mac_clean.end(), ':'), mac_clean.end());
      prefix = "SMA " + mac_clean;
    }
    dev->create_auto_sensors(prefix);

    register_device(dev);
    ESP_LOGI(TAG, "Pre-created device + sensors: '%s' (%s)",
             prefix.c_str(), cfg->mac_string.c_str());
  }
}

// ============================================================
//  HTTP Server & Historical Data Streaming
// ============================================================

void SmaBluetoothHub::http_server_task(void *param) {
  auto *hub = static_cast<SmaBluetoothHub *>(param);
  int server_sock = -1;
  while (!hub->stop_task_) {
    server_sock = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    if (server_sock < 0) {
      vTaskDelay(pdMS_TO_TICKS(2000));
      continue;
    }
    int opt = 1;
    setsockopt(server_sock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in dest_addr {};
    dest_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    dest_addr.sin_family = AF_INET;
    dest_addr.sin_port = htons(8234);

    if (bind(server_sock, (struct sockaddr *)&dest_addr, sizeof(dest_addr)) != 0) {
      ESP_LOGW("sma_http", "Failed to bind HTTP socket on port 8234, retrying in 2s...");
      close(server_sock);
      server_sock = -1;
      vTaskDelay(pdMS_TO_TICKS(2000));
      continue;
    }
    if (listen(server_sock, 2) != 0) {
      close(server_sock);
      server_sock = -1;
      vTaskDelay(pdMS_TO_TICKS(2000));
      continue;
    }
    ESP_LOGI("sma_http", "SMA History HTTP server listening on port 8234");
    break;
  }

  while (!hub->stop_task_ && server_sock >= 0) {
    struct sockaddr_in source_addr {};
    socklen_t addr_len = sizeof(source_addr);
    int client_sock = accept(server_sock, (struct sockaddr *)&source_addr, &addr_len);
    if (client_sock < 0) {
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }

    struct timeval tv {};
    tv.tv_sec = 15;
    setsockopt(client_sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(client_sock, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    char req_buf[1024];
    int total_read = 0;
    while (total_read < (int)sizeof(req_buf) - 1) {
      int len = recv(client_sock, req_buf + total_read, sizeof(req_buf) - 1 - total_read, 0);
      if (len <= 0) break;
      total_read += len;
      req_buf[total_read] = '\0';
      if (strstr(req_buf, "\r\n\r\n") != nullptr) break;
    }
    if (total_read <= 0) {
      close(client_sock);
      continue;
    }

    // Drain any remaining headers if the request exceeded buffer
    if (strstr(req_buf, "\r\n\r\n") == nullptr) {
      char drain[128];
      while (true) {
        int r = recv(client_sock, drain, sizeof(drain) - 1, MSG_DONTWAIT);
        if (r <= 0) break;
        drain[r] = '\0';
        if (strstr(drain, "\r\n\r\n") != nullptr) break;
      }
    }

    if (strncmp(req_buf, "GET /history", 12) == 0 || strncmp(req_buf, "GET /api/history", 16) == 0) {
      bool is_daily = (strstr(req_buf, "type=daily") != nullptr || strstr(req_buf, "type=day") != nullptr || strstr(req_buf, "/history/daily") != nullptr);
      bool is_events = (strstr(req_buf, "type=events") != nullptr);

      // Optional explicit window in inverter-clock epoch seconds (needed for inverters whose RTC is off)
      auto query_epoch = [&](const char *key) -> time_t {
        size_t klen = strlen(key);
        for (char *p = strstr(req_buf, key); p; p = strstr(p + 1, key)) {
          if (p > req_buf && (p[-1] == '?' || p[-1] == '&')) return (time_t) strtoll(p + klen, nullptr, 10);
        }
        return 0;
      };
      time_t q_from = query_epoch("from=");
      time_t q_to = query_epoch("to=");

      std::string req_mac;
      char *mac_ptr = strstr(req_buf, "mac=");
      if (mac_ptr) {
        char mac_str[18]{};
        int mi = 0;
        const char *p = mac_ptr + 4;
        while (*p && *p != ' ' && *p != '&' && *p != '\r' && *p != '\n' && mi < 17) {
          mac_str[mi++] = *p++;
        }
        mac_str[mi] = '\0';
        req_mac = std::string(mac_str);
      }

      if (is_events) {
        time_t now = time(nullptr);
        if (q_to <= 0) q_to = now + 86400;
        if (q_from <= 0) q_from = q_to - (time_t) 400 * 86400;
        static const char *HDR =
            "HTTP/1.1 200 OK\r\n"
            "Content-Type: text/csv; charset=utf-8\r\n"
            "Content-Disposition: attachment; filename=\"sma_events.csv\"\r\n"
            "Connection: close\r\n"
            "\r\n"
            "timestamp,datetime,inverter_mac,entry_id,event_code,flags,category,type,group,tag,description\r\n";
        send(client_sock, HDR, strlen(HDR), 0);

        hub->stream_history_request(client_sock, HISTORY_EVENTS, 0, req_mac, 0, q_from, q_to);
      } else if (is_daily) {
        time_t now = time(nullptr);
        struct tm tm_now {};
        localtime_r(&now, &tm_now);
        int current_year = (tm_now.tm_year > 100) ? (tm_now.tm_year + 1900) : 2026;

        int start_year = current_year - 4;  // Inverter ring buffer archive retention max ~1-4 years
        char *start_yr_ptr = strstr(req_buf, "start_year=");
        if (start_yr_ptr) {
          start_year = atoi(start_yr_ptr + 11);
        } else {
          char *years_ptr = strstr(req_buf, "years=");
          if (years_ptr) {
            if (strncmp(years_ptr + 6, "all", 3) != 0) {
              int y = atoi(years_ptr + 6);
              if (y > 0) start_year = current_year - y;
            }
          }
        }
        if (start_year < 2000) start_year = 2000;  // inverters with a reset RTC log under 2000/2001
        if (start_year > current_year) start_year = current_year;

        static const char *HDR =
            "HTTP/1.1 200 OK\r\n"
            "Content-Type: text/csv; charset=utf-8\r\n"
            "Content-Disposition: attachment; filename=\"sma_history_daily.csv\"\r\n"
            "Connection: close\r\n"
            "\r\n"
            "timestamp,date,inverter_mac,total_kwh,day_kwh\r\n";
        send(client_sock, HDR, strlen(HDR), 0);

        hub->stream_history_request(client_sock, HISTORY_DAILY_TOTALS, start_year, req_mac, current_year);
      } else {
        int days = 1;
        char *days_ptr = strstr(req_buf, "days=");
        if (days_ptr) {
          if (strncmp(days_ptr + 5, "all", 3) == 0 || strncmp(days_ptr + 5, "0", 1) == 0) {
            days = 120;  // Full 5-min ring buffer (typically 63-90 days max)
          } else {
            days = atoi(days_ptr + 5);
            if (days < 1) days = 1;
            if (days > 180) days = 180;
          }
        }

        static const char *HDR =
            "HTTP/1.1 200 OK\r\n"
            "Content-Type: text/csv; charset=utf-8\r\n"
            "Content-Disposition: attachment; filename=\"sma_history_spot.csv\"\r\n"
            "Connection: close\r\n"
            "\r\n"
            "timestamp,datetime,inverter_mac,total_kwh,power_w\r\n";
        send(client_sock, HDR, strlen(HDR), 0);

        if (q_from > 0 && q_to <= q_from) q_to = q_from + (time_t) days * 86400;
        hub->stream_history_request(client_sock, HISTORY_SPOT_5MIN, days, req_mac, 0, q_from, q_to);
      }
    } else {
      static const char *HELP =
          "HTTP/1.1 200 OK\r\n"
          "Content-Type: text/plain; charset=utf-8\r\n"
          "Connection: close\r\n"
          "\r\n"
          "SMA Bluetooth Inverter History Streamer\r\n"
          "Usage:\r\n"
          "  GET /history?days=N[&mac=...]               (5-min spot data, N=1..180 or 'all')\r\n"
          "  GET /history?type=daily[&years=N][&mac=...] (Daily lifetime totals, years=N or 'all')\r\n"
          "  GET /history?type=daily[&start_year=YYYY][&mac=...]\r\n"
          "  GET /history?type=events[&from=EPOCH][&to=EPOCH][&mac=...] (user event log, default last 400 days)\r\n"
          "  from=/to= (epoch s, inverter clock) also select the window for 5-min spot data\r\n";
      send(client_sock, HELP, strlen(HELP), 0);
    }
    // Gracefully shut down write side, send FIN, drain any unread bytes, and close
    shutdown(client_sock, SHUT_WR);
    char drain[128];
    while (recv(client_sock, drain, sizeof(drain), MSG_DONTWAIT) > 0) {}
    close(client_sock);
  }
  if (server_sock >= 0) {
    close(server_sock);
  }
  vTaskDelete(nullptr);
}

void SmaBluetoothHub::stream_history_request(int client_sock, HistoryType type, int param, const std::string &mac, int end_year,
                                            time_t from, time_t to) {
  pending_history_sock_ = client_sock;
  history_type_ = type;
  if (type == HISTORY_SPOT_5MIN) {
    history_days_ = param;
  } else if (type == HISTORY_DAILY_TOTALS) {
    history_start_year_ = param;
    history_end_year_ = end_year;
  }
  history_from_ = from;
  history_to_ = to;
  history_mac_ = mac;
  xSemaphoreTake(history_done_sem_, 0);
  xSemaphoreTake(history_done_sem_, pdMS_TO_TICKS(1800000));
}

void SmaBluetoothHub::handle_history_streaming() {
  int sock = pending_history_sock_;
  HistoryType type = history_type_;
  int param = history_days_;
  int start_year = history_start_year_;
  int end_year = history_end_year_;
  std::string mac = history_mac_;
  time_t from = history_from_;
  time_t to = history_to_;

  time_t now = time(nullptr);
  if (now > MIN_VALID_TIME) {
    if (type == HISTORY_SPOT_5MIN) {
      int days = param;
      ESP_LOGI(TAG, "Starting 5-min history stream (%d days) to client socket %d", days, sock);
      time_t start_time = now - ((time_t)days * 86400);
      time_t end_time = now;
      if (from > 0) {
        start_time = from;
        end_time = to;
      }
      struct tm tm_start;
      localtime_r(&start_time, &tm_start);
      tm_start.tm_hour = 0;
      tm_start.tm_min = 0;
      tm_start.tm_sec = 0;
      start_time = mktime(&tm_start);

      for (auto *device : devices_) {
        if (!mac.empty() && !same_mac_(mac, device->mac_string())) {
          continue;
        }
        device->stream_history_data(this, sock, start_time, end_time);
      }
    } else if (type == HISTORY_DAILY_TOTALS) {
      ESP_LOGI(TAG, "Starting daily history stream (%d..%d) to client socket %d", start_year, end_year, sock);
      for (auto *device : devices_) {
        if (!mac.empty() && !same_mac_(mac, device->mac_string())) {
          continue;
        }
        device->stream_daily_history_data(this, sock, start_year, end_year);
      }
    } else if (type == HISTORY_EVENTS) {
      ESP_LOGI(TAG, "Starting event log stream (%ld..%ld) to client socket %d", (long) from, (long) to, sock);
      for (auto *device : devices_) {
        if (!mac.empty() && !same_mac_(mac, device->mac_string())) {
          continue;
        }
        device->stream_event_data(this, sock, from, to);
      }
    }
  } else {
    static const char *ERR = "# Inverter or ESP clock not synchronized yet\r\n";
    send(sock, ERR, strlen(ERR), 0);
  }

  pending_history_sock_ = -1;
  xSemaphoreGive(history_done_sem_);
  ESP_LOGI(TAG, "History stream completed");
}

}  // namespace sma_bluetooth
}  // namespace esphome
