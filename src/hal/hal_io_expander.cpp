/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#include <memory>
#include <M5Unified.hpp>
#include "../PY32IOExpander_Class/PY32IOExpander_Class.hpp"

static std::unique_ptr<m5::PY32IOExpander_Class> _io_expander;

void hal_setServoPowerEnabled(bool enabled);
void hal_setRgbColor(uint8_t index, uint8_t r, uint8_t g, uint8_t b);
void hal_refreshRgb();
void hal_showRgbColor(uint8_t r, uint8_t g, uint8_t b);

void hal_io_expander_init()
{
    printf("init\n");

    _io_expander        = std::make_unique<m5::PY32IOExpander_Class>();
    uint32_t start_tick = M5.millis();

    // PY32 IO Expander may boot slowly, wait for it
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(200));

        if (M5.millis() - start_tick > 5000) {
            printf("init timeout\n");
            _io_expander.reset();
            break;
        }

        if (_io_expander->begin()) {
            break;
        }
        printf("init failed, retrying...\n");
    }

    if (_io_expander) {
        // VM EN
        _io_expander->setDirection(0, true);  // Output
        _io_expander->setPullMode(0, true);   // Pull-up
        hal_setServoPowerEnabled(true);
        vTaskDelay(pdMS_TO_TICKS(200));

        // RGB
        _io_expander->setDirection(13, true);   // Output
        _io_expander->setPullMode(13, true);    // Pull-up
        _io_expander->setDriveMode(13, false);  // Push-pull
        _io_expander->setLedCount(12);
        vTaskDelay(pdMS_TO_TICKS(200));
        hal_showRgbColor(0, 0, 0);
        vTaskDelay(pdMS_TO_TICKS(50));
        hal_showRgbColor(0, 0, 0);

        printf("init done\n");
    }
}

void hal_setServoPowerEnabled(bool enabled)
{
    if (!_io_expander) {
        return;
    }
    _io_expander->digitalWrite(0, enabled ? true : false);
}

void hal_setRgbColor(uint8_t index, uint8_t r, uint8_t g, uint8_t b)
{
    if (!_io_expander) {
        return;
    }
    _io_expander->setLedColor(index, r, g, b);
}

void hal_refreshRgb()
{
    if (!_io_expander) {
        return;
    }
    _io_expander->refreshLeds();
}

void hal_showRgbColor(uint8_t r, uint8_t g, uint8_t b)
{
    for (int i = 0; i < 12; i++) {
        hal_setRgbColor(i, r, g, b);
    }
    hal_refreshRgb();
}
