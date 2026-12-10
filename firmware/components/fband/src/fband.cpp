// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Dirk Tostmann

#include "fband.hpp"

#include "sdkconfig.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_rom_sys.h"

namespace culfw32::fband {

namespace {

constexpr const char* TAG = "fband";

bool read_marker() {
#if CONFIG_CULFW32_FBAND433_PIN >= 0
    const auto pin = static_cast<gpio_num_t>(CONFIG_CULFW32_FBAND433_PIN);
    gpio_config_t io = {};
    io.pin_bit_mask = 1ULL << CONFIG_CULFW32_FBAND433_PIN;
    io.mode         = GPIO_MODE_INPUT;
    io.pull_up_en   = GPIO_PULLUP_ENABLE;
    io.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io.intr_type    = GPIO_INTR_DISABLE;
    if (auto e = gpio_config(&io); e != ESP_OK) {
        ESP_LOGE(TAG, "GPIO%d config: %s -> 868 MHz", CONFIG_CULFW32_FBAND433_PIN,
                 esp_err_to_name(e));
        return false;
    }
    // Pull-up (45 kOhm typ.) gegen wenige pF: nach Mikrosekunden eingeschwungen.
    esp_rom_delay_us(100);
    int low = 0;
    for (int i = 0; i < 3; ++i) {
        if (gpio_get_level(pin) == 0) ++low;
        esp_rom_delay_us(10);
    }
    // Danach Pull-up und Eingang aus: mit R20 floesse sonst dauernd Strom
    // ueber Pull-up und R20 nach GND.
    gpio_set_pull_mode(pin, GPIO_FLOATING);
    gpio_set_direction(pin, GPIO_MODE_DISABLE);

    const bool is433 = (low == 3);
    if (low != 0 && low != 3) {
        ESP_LOGW(TAG, "GPIO%d unstable (%d/3 low) -> 868 MHz", CONFIG_CULFW32_FBAND433_PIN, low);
    } else {
        ESP_LOGI(TAG, "GPIO%d %s -> %s board", CONFIG_CULFW32_FBAND433_PIN,
                 is433 ? "low" : "high", is433 ? "433 MHz" : "868 MHz");
    }
    return is433;
#else
    return false;
#endif
}

} // namespace

bool board_is_433() {
    static const bool v = read_marker();
    return v;
}

bool freq_is_433(uint8_t freq2, uint8_t freq1, uint8_t freq0) {
    const uint32_t word = (uint32_t(freq2) << 16) | (uint32_t(freq1) << 8) | freq0;
    const uint32_t mhz  = 26u * word / 65536u;
    return mhz <= 500u;
}

} // namespace culfw32::fband
