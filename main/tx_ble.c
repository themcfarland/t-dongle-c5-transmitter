#include "tx_ble.h"
#include <stdio.h>
#include <string.h>

#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_check.h"
#include "esp_gap_ble_api.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

static const char *TAG = "ble_tx";
static QueueHandle_t s_events;
static tx_ble_config_t s_config;
static uint8_t s_channel;
static int64_t s_started_us;
static bool s_running;
/* A timeout leaves controller state unknown; disable it before any new command. */
static bool s_fault;

typedef struct {
    esp_gap_ble_cb_event_t event;
    esp_bt_status_t status;
} adv_event_t;

const char *tx_ble_phy_name(uint8_t phy)
{
    static const char *names[] = {"?", "1M", "2M (secondary)", "Coded"};
    return phy >= 1 && phy <= TX_BLE_PHY_COUNT ? names[phy] : names[0];
}

int tx_ble_power_dbm(uint8_t level)
{
    return level < 15 ? -24 + 3 * level : 20;
}

uint16_t tx_ble_frequency(uint8_t channel)
{
    static const uint16_t frequencies[] = {2402, 2426, 2480};
    return channel >= 37 && channel <= 39 ? frequencies[channel - 37] : 0;
}

static void gap_callback(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param)
{
    adv_event_t result = {.event = event};
    switch (event) {
    case ESP_GAP_BLE_EXT_ADV_SET_PARAMS_COMPLETE_EVT: result.status = param->ext_adv_set_params.status; break;
    case ESP_GAP_BLE_EXT_ADV_DATA_SET_COMPLETE_EVT: result.status = param->ext_adv_data_set.status; break;
    case ESP_GAP_BLE_EXT_ADV_START_COMPLETE_EVT: result.status = param->ext_adv_start.status; break;
    case ESP_GAP_BLE_EXT_ADV_STOP_COMPLETE_EVT: result.status = param->ext_adv_stop.status; break;
    default: return;
    }
    xQueueSend(s_events, &result, 0);
}

static esp_err_t wait_for_event(esp_gap_ble_cb_event_t expected)
{
    adv_event_t result;
    if (xQueueReceive(s_events, &result, pdMS_TO_TICKS(2000)) != pdTRUE || result.event != expected) {
        s_fault = true;
        ESP_LOGE(TAG, "advertising acknowledgement missing or unexpected");
        return ESP_ERR_TIMEOUT;
    }
    if (result.status != ESP_BT_STATUS_SUCCESS) {
        ESP_LOGE(TAG, "advertising command %u failed: status %u", expected, result.status);
        return ESP_FAIL;
    }
    return ESP_OK;
}

static esp_err_t enable_controller(void)
{
    if (s_events == NULL) {
        s_events = xQueueCreate(4, sizeof(adv_event_t));
        if (s_events == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }
    if (esp_bt_controller_get_status() == ESP_BT_CONTROLLER_STATUS_IDLE) {
        esp_bt_controller_config_t cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
        ESP_RETURN_ON_ERROR(esp_bt_controller_init(&cfg), TAG, "controller init");
    }
    if (esp_bt_controller_get_status() == ESP_BT_CONTROLLER_STATUS_INITED) {
        ESP_RETURN_ON_ERROR(esp_bt_controller_enable(ESP_BT_MODE_BLE), TAG, "controller enable");
    }
    if (esp_bluedroid_get_status() == ESP_BLUEDROID_STATUS_UNINITIALIZED) {
        ESP_RETURN_ON_ERROR(esp_bluedroid_init(), TAG, "host init");
    }
    if (esp_bluedroid_get_status() == ESP_BLUEDROID_STATUS_INITIALIZED) {
        ESP_RETURN_ON_ERROR(esp_bluedroid_enable(), TAG, "host enable");
    }
    ESP_RETURN_ON_ERROR(esp_ble_gap_register_callback(gap_callback), TAG, "GAP callback");
    return ESP_OK;
}

static esp_err_t stop_advertising(void)
{
    if (!s_running) {
        return ESP_OK;
    }
    uint8_t instance = 0;
    ESP_RETURN_ON_ERROR(esp_ble_gap_ext_adv_stop(1, &instance), TAG, "stop advertising");
    ESP_RETURN_ON_ERROR(wait_for_event(ESP_GAP_BLE_EXT_ADV_STOP_COMPLETE_EVT), TAG, "stop acknowledgement");
    s_running = false;
    return ESP_OK;
}

esp_err_t tx_ble_stop(void)
{
    esp_err_t stop_err = s_fault ? ESP_ERR_INVALID_STATE : stop_advertising();
    /* Also disable after a failed/ambiguous advertising command to guarantee RF silence. */
    if (esp_bluedroid_get_status() == ESP_BLUEDROID_STATUS_ENABLED) {
        ESP_RETURN_ON_ERROR(esp_bluedroid_disable(), TAG, "host disable");
    }
    if (esp_bt_controller_get_status() == ESP_BT_CONTROLLER_STATUS_ENABLED) {
        ESP_RETURN_ON_ERROR(esp_bt_controller_disable(), TAG, "controller disable");
    }
    s_running = false;
    s_fault = false;
    if (s_events != NULL) {
        xQueueReset(s_events);
    }
    if (stop_err != ESP_OK) {
        ESP_LOGW(TAG, "advertising stop failed; controller disabled for recovery");
    }
    return ESP_OK;
}

static esp_err_t start_advertising(void)
{
    const esp_ble_gap_ext_adv_params_t params = {
        .type = s_config.phy == 1 ? ESP_BLE_GAP_SET_EXT_ADV_PROP_LEGACY_NONCONN :
                                   ESP_BLE_GAP_SET_EXT_ADV_PROP_NONCONN_NONSCANNABLE_UNDIRECTED,
        .interval_min = s_config.interval_ms * 8 / 5,
        .interval_max = s_config.interval_ms * 8 / 5,
        .channel_map = 1U << (s_channel - 37),
        .own_addr_type = BLE_ADDR_TYPE_PUBLIC,
        .filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
        .tx_power = tx_ble_power_dbm(s_config.power_level),
        .primary_phy = s_config.phy == 3 ? ESP_BLE_GAP_PHY_CODED : ESP_BLE_GAP_PHY_1M,
        .secondary_phy = s_config.phy == 2 ? ESP_BLE_GAP_PHY_2M :
                         s_config.phy == 3 ? ESP_BLE_GAP_PHY_CODED : ESP_BLE_GAP_PHY_1M,
        .sid = s_config.tx_index - 1,
    };
    xQueueReset(s_events);
    ESP_RETURN_ON_ERROR(esp_ble_gap_ext_adv_set_params(0, &params), TAG, "advertising parameters");
    ESP_RETURN_ON_ERROR(wait_for_event(ESP_GAP_BLE_EXT_ADV_SET_PARAMS_COMPLETE_EVT), TAG, "parameters acknowledgement");
    /* Complete local name; the same device identifier is visible in receiver scans. */
    uint8_t data[31] = {2, 0x01, 0x04};
    char name[24];
    int length = snprintf(name, sizeof(name), "ESPARGOS TX %u", s_config.tx_index);
    data[3] = length + 1;
    data[4] = 0x09;
    memcpy(data + 5, name, length);
    ESP_RETURN_ON_ERROR(esp_ble_gap_config_ext_adv_data_raw(0, length + 5, data), TAG, "advertising data");
    ESP_RETURN_ON_ERROR(wait_for_event(ESP_GAP_BLE_EXT_ADV_DATA_SET_COMPLETE_EVT), TAG, "data acknowledgement");
    const esp_ble_gap_ext_adv_t enable = {.instance = 0, .duration = 0, .max_events = 0};
    ESP_RETURN_ON_ERROR(esp_ble_gap_ext_adv_start(1, &enable), TAG, "start advertising");
    ESP_RETURN_ON_ERROR(wait_for_event(ESP_GAP_BLE_EXT_ADV_START_COMPLETE_EVT), TAG, "start acknowledgement");
    s_running = true;
    s_started_us = esp_timer_get_time();
    ESP_LOGI(TAG, "ADV channel=%u frequency=%uMHz PHY=%s interval=%lums power=%ddBm",
             s_channel, tx_ble_frequency(s_channel), tx_ble_phy_name(s_config.phy),
             (unsigned long)s_config.interval_ms, tx_ble_power_dbm(s_config.power_level));
    return ESP_OK;
}

esp_err_t tx_ble_start(const tx_ble_config_t *config)
{
    if (config->phy < 1 || config->phy > TX_BLE_PHY_COUNT || config->channel < 37 || config->channel > 39 ||
        config->interval_ms < 20 || config->interval_ms > 10000 || config->tx_index < 1 || config->tx_index > 5 ||
        config->power_level < TX_BLE_MIN_POWER_LEVEL || config->power_level > TX_BLE_MAX_POWER_LEVEL || config->dwell_ms < 100 || config->dwell_ms > 60000 ||
        (config->sweep && config->dwell_ms < config->interval_ms + 10)) {
        return ESP_ERR_INVALID_ARG;
    }
    ESP_RETURN_ON_ERROR(tx_ble_stop(), TAG, "stop previous advertising");
    esp_err_t err = enable_controller();
    if (err == ESP_OK) {
        s_config = *config;
        s_channel = config->sweep ? 37 : config->channel;
    }
    if (err == ESP_OK) {
        err = start_advertising();
    }
    if (err != ESP_OK) {
        esp_err_t cleanup_err = tx_ble_stop();
        if (cleanup_err != ESP_OK) {
            ESP_LOGE(TAG, "BLE cleanup failed: %s", esp_err_to_name(cleanup_err));
        }
    }
    return err;
}

esp_err_t tx_ble_poll(void)
{
    if (!s_running || !s_config.sweep ||
        esp_timer_get_time() - s_started_us < s_config.dwell_ms * 1000LL) {
        return ESP_OK;
    }
    esp_err_t err = stop_advertising();
    if (err == ESP_OK) {
        s_channel = 37 + (s_channel - 37 + 1U) % 3U;
        err = start_advertising();
    }
    if (err != ESP_OK) {
        /* Do not leave unacknowledged advertising running after a sweep failure. */
        esp_err_t cleanup_err = tx_ble_stop();
        if (cleanup_err != ESP_OK) {
            ESP_LOGE(TAG, "sweep cleanup failed: %s", esp_err_to_name(cleanup_err));
        }
    }
    return err;
}

uint8_t tx_ble_channel(void) { return s_channel; }
bool tx_ble_running(void) { return s_running; }
