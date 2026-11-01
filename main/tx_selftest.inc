/* Included only in development builds; uses the same paths as the button UI. */
#include <assert.h>

#if CONFIG_CSI_TX_RF_TEST
static void csi_tx_rf_prepare(const csi_tx_config_t *config, uint8_t receive_channel)
{
    ESP_ERROR_CHECK(tx_ble_stop());
    ESP_LOGI(TAG, "RFTEST PREPARE PHY=%u CH=%u SWEEP=%u INT=%lu PWR=%u TX=%u DWELL=%lu",
             config->ble_config.phy, receive_channel, config->ble_config.sweep,
             (unsigned long)config->ble_config.interval_ms, config->ble_config.power_level,
             config->tx_index, (unsigned long)config->ble_config.dwell_ms);
    vTaskDelay(pdMS_TO_TICKS(3000));
}
#endif

#if CONFIG_CSI_TX_WIFI_RF_TEST
static esp_timer_handle_t s_rf_test_timer;

static void csi_tx_wifi_rf_stage(csi_tx_config_t *config)
{
    csi_tx_resolve_config(config);
    ESP_LOGI(TAG, "WIFITEST PREPARE MOD=%u RATE=%u CH=%u SEC=%d INT=%lu PWR=%d TX=%u",
             config->modulation, config->rate_index, config->channel, config->secondary_channel,
             (unsigned long)config->interval_ms, config->max_tx_power_qdbm, config->tx_index);
    vTaskDelay(pdMS_TO_TICKS(1500));
    ESP_ERROR_CHECK(csi_tx_activate_radio(config));
    csi_tx_update_frame_identity(config->tx_index);
    ESP_LOGI(TAG, "WIFITEST RUN PHY=%u RATE=%u", config->phy_mode, config->phy_rate);
    unsigned packets = config->interval_ms > 100 ? 6 : 100;
    static uint16_t sequence;
    for (unsigned i = 0; i < packets; ++i) {
        uint16_t control = (sequence++ & 0xfff) << 4;
        memcpy(s_frame.sequence_control, &control, sizeof(control));
        ESP_ERROR_CHECK(esp_wifi_80211_tx(WIFI_IF_STA, &s_frame, sizeof(s_frame), false));
        /* esp_timer provides the same intervals used by normal firmware. */
        ulTaskNotifyTake(pdTRUE, 0);
        ESP_ERROR_CHECK(esp_timer_start_once(s_rf_test_timer, config->interval_ms * 1000ULL));
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    }
    vTaskDelay(pdMS_TO_TICKS(200));
    ESP_LOGI(TAG, "WIFITEST END");
}

static void csi_tx_wifi_rf_test(void)
{
    const esp_timer_create_args_t timer_args = {
        .callback = csi_tx_tx_timer_cb, .arg = xTaskGetCurrentTaskHandle(), .name = "rf_test",
    };
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &s_rf_test_timer));
    csi_tx_config_t test = csi_tx_get_active_config();
    test.ble = false;
    test.channel = 5;
    test.interval_ms = 10;
    test.max_tx_power_qdbm = 40;
    for (unsigned mod = CSI_TX_MOD_11B; mod <= CSI_TX_MOD_HE20; ++mod) {
        test.modulation = mod;
        size_t rates;
        csi_tx_get_rate_table(mod, NULL, NULL, &rates);
        for (unsigned direction = 0; direction < (mod == CSI_TX_MOD_HT40 ? 2U : 1U); ++direction) {
            test.secondary_channel = direction ? WIFI_SECOND_CHAN_BELOW : WIFI_SECOND_CHAN_ABOVE;
            for (unsigned rate = 0; rate < rates; ++rate) {
                test.rate_index = rate;
                csi_tx_wifi_rf_stage(&test);
            }
        }
    }
    test.modulation = CSI_TX_MOD_HT20; test.rate_index = 0;
    for (unsigned ch = 1; ch <= 13; ++ch) {
        test.channel = ch; csi_tx_wifi_rf_stage(&test);
    }
    test.modulation = CSI_TX_MOD_HT40;
    for (unsigned direction = 0; direction < 2; ++direction) {
        test.secondary_channel = direction ? WIFI_SECOND_CHAN_BELOW : WIFI_SECOND_CHAN_ABOVE;
        for (unsigned ch = direction ? 5 : 1; ch <= (direction ? 13U : 9U); ++ch) {
            test.channel = ch; csi_tx_wifi_rf_stage(&test);
        }
    }
    test.modulation = CSI_TX_MOD_HT20; test.channel = 5;
    for (size_t i = 0; i < sizeof(s_interval_options_ms)/sizeof(s_interval_options_ms[0]); ++i) {
        test.interval_ms = s_interval_options_ms[i]; csi_tx_wifi_rf_stage(&test);
    }
    test.interval_ms = 10;
    for (size_t i = 0; i < sizeof(s_tx_power_options_qdbm)/sizeof(s_tx_power_options_qdbm[0]); ++i) {
        test.max_tx_power_qdbm = s_tx_power_options_qdbm[i]; csi_tx_wifi_rf_stage(&test);
    }
    for (unsigned index = 1; index <= 5; ++index) {
        test.tx_index = index; csi_tx_wifi_rf_stage(&test);
    }
    ESP_ERROR_CHECK(esp_timer_delete(s_rf_test_timer));
}
#endif

#if CONFIG_CSI_TX_BLE_SETTINGS_RF_TEST
static void csi_tx_ble_rf_stage(csi_tx_config_t *config, uint8_t receive_channel, unsigned duration_ms)
{
    csi_tx_resolve_config(config);
    csi_tx_rf_prepare(config, receive_channel);
    ESP_ERROR_CHECK(csi_tx_activate_radio(config));
    ESP_LOGI(TAG, "RFTEST RUN");
    int64_t end = esp_timer_get_time() + duration_ms * 1000LL;
    while (esp_timer_get_time() < end) {
        ESP_ERROR_CHECK(tx_ble_poll());
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    ESP_LOGI(TAG, "RFTEST END");
}

static void csi_tx_ble_settings_rf_test(void)
{
    csi_tx_config_t test = csi_tx_get_active_config();
    test.ble = true;
    test.ble_config = (tx_ble_config_t){.phy=3, .channel=37, .interval_ms=100, .dwell_ms=1000, .power_level=9};
    /* Decode identified auxiliary advertisements, not just their primary pointers. */
    csi_tx_ble_rf_stage(&test, 17, 20000);
    test.ble_config.phy = 2; test.ble_config.sweep = true;
    csi_tx_ble_rf_stage(&test, 37, 60000);
    test.ble_config.phy = 1; test.ble_config.sweep = false;
    for (size_t i=0; i<sizeof(s_ble_interval_options_ms)/sizeof(s_ble_interval_options_ms[0]); ++i) {
        test.ble_config.interval_ms = s_ble_interval_options_ms[i];
        csi_tx_ble_rf_stage(&test, 37, test.ble_config.interval_ms * 3 + 2000);
    }
    test.ble_config.interval_ms = 100;
    for (unsigned power=TX_BLE_MIN_POWER_LEVEL; power<=TX_BLE_MAX_POWER_LEVEL; ++power) {
        test.ble_config.power_level=power;
        csi_tx_ble_rf_stage(&test, 37, 2000);
    }
    test.ble_config.power_level=9;
    for (unsigned index=1; index<=5; ++index) {
        test.tx_index=index; csi_tx_ble_rf_stage(&test, 37, 2000);
    }
    test.tx_index=1; test.ble_config.interval_ms=20; test.ble_config.sweep=true;
    for (size_t i=0; i<sizeof(s_dwell_options_ms)/sizeof(s_dwell_options_ms[0]); ++i) {
        test.ble_config.dwell_ms=s_dwell_options_ms[i];
        csi_tx_ble_rf_stage(&test, 38, test.ble_config.dwell_ms * 3 + 1000);
    }
}
#endif

static void csi_tx_self_test(void)
{
    const csi_tx_config_t original = csi_tx_get_active_config();
    csi_tx_config_t test = original;
    ESP_LOGI(TAG, "SELFTEST START (NVS unchanged)");
#if CONFIG_CSI_TX_BLE_SETTINGS_RF_TEST
    csi_tx_ble_settings_rf_test();
    ESP_ERROR_CHECK(csi_tx_activate_radio(&original));
    ESP_LOGI(TAG, "SELFTEST ALL PASS; original protocol restored");
    return;
#endif
#if CONFIG_CSI_TX_WIFI_RF_TEST
    csi_tx_wifi_rf_test();
    ESP_ERROR_CHECK(csi_tx_activate_radio(&original));
    csi_tx_update_frame_identity(original.tx_index);
    ESP_LOGI(TAG, "SELFTEST ALL PASS; original protocol restored");
    return;
#endif

    for (unsigned mode = 0; mode < 4; ++mode) {
        test.ble = mode >= 2;
        test.ble_config.sweep = mode == 3;
        test.modulation = mode == 1 ? CSI_TX_MOD_HT40 : CSI_TX_MOD_HT20;
        csi_tx_resolve_config(&test);
        csi_tx_menu_item_t item = CSI_TX_MENU_PROTOCOL;
        unsigned count = 0;
        bool saw_power = false;
        do {
            assert(csi_tx_menu_item_visible(item, &test));
            assert(csi_tx_get_menu_item_position(item, &test) == ++count);
            saw_power |= item == CSI_TX_MENU_TX_POWER;
            bool last = csi_tx_menu_item_is_last(item, &test);
            item = csi_tx_get_next_menu_item(item, &test);
            assert(last == (item == CSI_TX_MENU_PROTOCOL));
            assert(count <= CSI_TX_MENU_COUNT);
        } while (item != CSI_TX_MENU_PROTOCOL);
        assert(saw_power && count == csi_tx_get_menu_item_count(&test));
        assert(csi_tx_menu_item_visible(CSI_TX_MENU_CHANNEL, &test) == (mode != 3));
        assert(csi_tx_menu_item_visible(CSI_TX_MENU_DWELL, &test) == (mode == 3));
    }
    test.ble = true;
    test.ble_config.channel = 38;
    test.ble_config.sweep = false;
    csi_tx_cycle_menu_value(&test, CSI_TX_MENU_CHANNEL_MODE);
    assert(test.ble_config.sweep && test.ble_config.channel == 38);
    csi_tx_cycle_menu_value(&test, CSI_TX_MENU_CHANNEL_MODE);
    assert(!test.ble_config.sweep && test.ble_config.channel == 38);
    assert(csi_tx_menu_item_visible(CSI_TX_MENU_INTERVAL, &test));
    test.ble_config.interval_ms = 10000;
    csi_tx_cycle_menu_value(&test, CSI_TX_MENU_INTERVAL);
    assert(test.ble_config.interval_ms == 20);
    test.ble_config.interval_ms = 10000;
    test.ble_config.dwell_ms = 100;
    csi_tx_resolve_config(&test);
    assert(test.ble_config.dwell_ms == 20000);
    csi_tx_cycle_menu_value(&test, CSI_TX_MENU_INTERVAL);
    assert(test.ble_config.interval_ms == 20);
    assert(tx_ble_frequency(37) == 2402 && tx_ble_frequency(38) == 2426 && tx_ble_frequency(39) == 2480);
    char banner[192];
    csi_tx_format_status(banner, sizeof(banner), &test);
    assert(strchr(banner, '\n') == NULL && strstr(banner, "INT 20ms") != NULL);
    ESP_LOGI(TAG, "SELFTEST menu PASS");

    const uint8_t channels[] = {37, 38, 39};
    const uint8_t powers[] = {TX_BLE_MIN_POWER_LEVEL, 9, TX_BLE_MAX_POWER_LEVEL};
    for (uint8_t phy = 1; phy <= TX_BLE_PHY_COUNT; ++phy) {
        test.ble = true;
        test.ble_config.phy = phy;
        test.ble_config.interval_ms = 100;
        test.ble_config.sweep = false;
        for (unsigned i = 0; i < sizeof(channels); ++i) {
            test.ble_config.channel = channels[i];
            test.ble_config.power_level = powers[i];
#if CONFIG_CSI_TX_RF_TEST
            /* Use a consistent power for over-the-air PHY/channel comparisons. */
            test.ble_config.power_level = 9;
            csi_tx_rf_prepare(&test, channels[i]);
#endif
            ESP_ERROR_CHECK(csi_tx_activate_radio(&test));
            assert(tx_ble_running() && tx_ble_channel() == channels[i]);
#if CONFIG_CSI_TX_RF_TEST
            ESP_LOGI(TAG, "RFTEST RUN");
            vTaskDelay(pdMS_TO_TICKS(12000));
            ESP_LOGI(TAG, "RFTEST END");
#else
            vTaskDelay(pdMS_TO_TICKS(100));
#endif
        }
        test.ble_config.sweep = true;
        test.ble_config.dwell_ms = 500;
        test.ble_config.power_level = 9;
#if CONFIG_CSI_TX_RF_TEST
        csi_tx_rf_prepare(&test, 38);
#endif
        ESP_ERROR_CHECK(csi_tx_activate_radio(&test));
#if CONFIG_CSI_TX_RF_TEST
        ESP_LOGI(TAG, "RFTEST RUN");
        const unsigned sweep_steps = 30;
#else
        const unsigned sweep_steps = 3;
#endif
        for (unsigned i = 1; i <= sweep_steps; ++i) {
            int64_t deadline = esp_timer_get_time() + 2000000;
            uint8_t previous = tx_ble_channel();
            while (tx_ble_channel() == previous) {
                ESP_ERROR_CHECK(tx_ble_poll());
                assert(esp_timer_get_time() < deadline);
                vTaskDelay(pdMS_TO_TICKS(10));
            }
            assert(tx_ble_running() && tx_ble_channel() == 37 + i % 3);
        }
#if CONFIG_CSI_TX_RF_TEST
        ESP_LOGI(TAG, "RFTEST END");
#endif
        test.ble = false;
        ESP_ERROR_CHECK(csi_tx_activate_radio(&test));
        assert(!tx_ble_running());
        ESP_ERROR_CHECK(esp_wifi_80211_tx(WIFI_IF_STA, &s_frame, sizeof(s_frame), false));
        ESP_LOGI(TAG, "SELFTEST PHY %u fixed/sweep/power/WiFi PASS", phy);
    }
    ESP_ERROR_CHECK(csi_tx_activate_radio(&original));
    ESP_LOGI(TAG, "SELFTEST ALL PASS; original protocol restored");
}
