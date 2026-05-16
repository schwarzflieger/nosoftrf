#pragma once

#include "driver/rmt.h"
#include "driver/gpio.h"
#include <cstring>
#include <cstdint>

/**
 * @file ws2812.h
 * @brief Lightweight WS2812 (NeoPixel) driver using ESP32 RMT.
 *
 * @details
 * This is a lightweight, integer-only, RMT-based WS2812 (NeoPixel) driver for ESP32/S3.
 * It uses no dynamic memory and is optimized for small flash footprint (~1–1.5 KB for 1 LED).
 * Timing is accurate using ESP32 RMT hardware, no floating-point math, and supports
 * non-blocking updates using show() / isBusy().
 *
 * @tparam NUM_LEDS Number of LEDs in the strip (compile-time constant).
 *
 * Features:
 * - Static memory only (no heap allocation)
 * - Integer-only HSV → RGB conversion
 * - Non-blocking LED updates using RMT
 * - Optional master brightness control
 * - Configurable color order (RGB or GRB)
 *
 * @note This class is intended for **fixed number of LEDs**. For runtime-configurable LED counts,
 * a dynamic memory version or fixed max-size buffer is needed.
 *
 * @example
 * #include "ws2812.h"
 *
 * #define NUM_LEDS 1
 * WS2812<NUM_LEDS> strip(21); // GPIO 21
 *
 * void setup() {
 *     strip.begin();
 *     strip.clear();
 *     strip.show();
 * }
 *
 * void loop() {
 *     static uint16_t hue = 0;
 *     static unsigned long lastUpdate = 0;
 *     const uint32_t COLOR_DELAY_MS = 10;
 *
 *     unsigned long now = millis();
 *     if (now - lastUpdate >= COLOR_DELAY_MS) {
 *         lastUpdate = now;
 *
 *         for (int i = 0; i < NUM_LEDS; ++i) {
 *             strip.setPixelHSV(i, hue, 255, 255);
 *         }
 *         strip.show();   // non-blocking start
 *         hue = (hue + 1) % 360;
 *     }
 *
 * }
 */
template <size_t NUM_LEDS>
class WS2812 {
public:
    /**
     * @brief LED color order
     */
    enum ColorOrder { RGB, GRB };

    /**
     * @brief Construct a WS2812 driver for a given pin
     * @param pin GPIO number connected to the LED data line
     * @param order Color order (RGB or GRB, default GRB)
     * @param rmt_channel Optional RMT channel (-1 = auto-select)
     */
    WS2812(int pin, ColorOrder order = GRB, int rmt_channel = -1)
        : _pin(GPIO_NUM_NC), _requested_channel(rmt_channel), _order(order), _brightness(255)
    {
        // Convert int to gpio_num_t safely
        if (pin < 0 || pin >= GPIO_NUM_MAX) {
            // handle invalid pin
            _pin = GPIO_NUM_NC; // Not connected
        } else {
            _pin = static_cast<gpio_num_t>(pin);
        }
        memset(_pixels, 0, sizeof(_pixels));
    }

    /**
     * @brief Initialize RMT channel and LED strip
     * @return ESP_OK if successful, ESP_FAIL if no free channel
     */
    esp_err_t begin() {
        // auto select RMT channel if -1
        int ch = (_requested_channel >= 0 && _requested_channel < 8) ? _requested_channel : 0;

        for (; ch < 8; ++ch) {
            _channel = static_cast<rmt_channel_t>(ch);
            rmt_config_t config = RMT_DEFAULT_CONFIG_TX(_pin, _channel);
            config.clk_div = 1; // highest resolution
            if (rmt_config(&config) == ESP_OK && rmt_driver_install(_channel, 0, 0) == ESP_OK) {
                _requested_channel = ch;
                return ESP_OK;
            }
        }
        return ESP_FAIL; // no free channel
    }

    /**
     * @brief Set master brightness (0–255)
     * @param brightness Brightness scaling factor
     */
    void setBrightness(uint8_t brightness) { _brightness = brightness; }

    /**
     * @brief Set a pixel by RGB values (0–255)
     * @param index LED index (0..NUM_LEDS-1)
     * @param r Red
     * @param g Green
     * @param b Blue
     */
    void setPixel(uint16_t index, uint8_t r, uint8_t g, uint8_t b) {
        if (index >= NUM_LEDS) return;

        r = (r * _brightness) >> 8;
        g = (g * _brightness) >> 8;
        b = (b * _brightness) >> 8;

        uint16_t i = index * 3;
        if (_order == GRB) {
            _pixels[i + 0] = g;
            _pixels[i + 1] = r;
            _pixels[i + 2] = b;
        } else {
            _pixels[i + 0] = r;
            _pixels[i + 1] = g;
            _pixels[i + 2] = b;
        }
    }

    /**
     * @brief Set a pixel using integer HSV values
     * @param index LED index
     * @param hue Hue angle (0..359)
     * @param sat Saturation (0..255)
     * @param val Value/brightness (0..255)
     */
    void setPixelHSV(uint16_t index, uint16_t hue, uint8_t sat, uint8_t val) {
        if (index >= NUM_LEDS) return;

        uint8_t r=0, g=0, b=0;
        uint8_t region = hue / 60;
        uint16_t remainder = (hue % 60) * 255 / 60;

        uint16_t p = (val * (255 - sat)) / 255;
        uint16_t q = (val * (255 - (sat * remainder)/255)) / 255;
        uint16_t t = (val * (255 - (sat * (255 - remainder)/255))) / 255;

        switch(region) {
            case 0: r = val; g = t;   b = p; break;
            case 1: r = q;   g = val; b = p; break;
            case 2: r = p;   g = val; b = t; break;
            case 3: r = p;   g = q;   b = val; break;
            case 4: r = t;   g = p;   b = val; break;
            case 5: r = val; g = p;   b = q; break;
        }

        setPixel(index, r, g, b);
    }

    /**
     * @brief Clear all pixels (set to black)
     */
    void clear() { memset(_pixels, 0, sizeof(_pixels)); }

    /**
     * @brief Start sending LED data via RMT (non-blocking)
     */
    esp_err_t show() {
        buildRMTData();
        return rmt_write_items(_channel, _items, NUM_LEDS * 24 + 1, false);
    }

    /**
     * @brief Check if RMT transmission has finished
     * @return true if all data sent, false otherwise
     */
    bool isBusy() {
        bool done = false;
        esp_err_t err = rmt_wait_tx_done(_channel, 0);
        if (err == ESP_OK) {
            done = true;
        }
        return done;
    }

private:
    gpio_num_t _pin;
    int _requested_channel;
    rmt_channel_t _channel;
    ColorOrder _order;
    uint8_t _brightness;
    uint8_t _pixels[NUM_LEDS * 3];
    rmt_item32_t _items[NUM_LEDS * 24 + 1]; // 24 bits per LED

    /**
     * @brief Convert pixel buffer to RMT items
     */
    void buildRMTData() {
        size_t idx = 0;

        for (size_t i = 0; i < NUM_LEDS * 3; ++i) {
            uint8_t byte = _pixels[i];

            for (int bit = 7; bit >= 0; --bit) {
                rmt_item32_t &item = _items[idx++];

                if (byte & (1 << bit)) {
                    // '1' bit
                    item.level0 = 1;
                    item.duration0 = 64;  // 800 ns
                    item.level1 = 0;
                    item.duration1 = 36;  // 450 ns
                } else {
                    // '0' bit
                    item.level0 = 1;
                    item.duration0 = 32;  // 400 ns
                    item.level1 = 0;
                    item.duration1 = 68;  // 850 ns
                }
            }
        }

        // RESET pulse (>50 µs low)
        rmt_item32_t &reset = _items[idx++];
        reset.level0 = 0;
        reset.duration0 = 4000; // 50 µs
        reset.level1 = 0;
        reset.duration1 = 0;
    }
};

