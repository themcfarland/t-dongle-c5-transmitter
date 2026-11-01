#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#define TX_BLE_MIN_POWER_LEVEL 3U /* -15 dBm */
#define TX_BLE_MAX_POWER_LEVEL 15U

/* Advertising PHY: 1M=1, 2M secondary=2, Coded=3. */
#define TX_BLE_PHY_COUNT 3U
typedef struct {
    uint8_t phy;
    uint8_t channel;
    bool sweep;
    uint32_t dwell_ms;
    uint8_t power_level;
    uint32_t interval_ms;
    uint8_t tx_index;
} tx_ble_config_t;

/* Called only by the main task. GAP callbacks only deliver acknowledgements. */
esp_err_t tx_ble_start(const tx_ble_config_t *config);
esp_err_t tx_ble_stop(void);
esp_err_t tx_ble_poll(void);
uint8_t tx_ble_channel(void);
bool tx_ble_running(void);
const char *tx_ble_phy_name(uint8_t phy);
int tx_ble_power_dbm(uint8_t level);

uint16_t tx_ble_frequency(uint8_t channel);
