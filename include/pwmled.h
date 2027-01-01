#pragma once

#include <Arduino.h>

class PwmLed
{
public:
explicit PwmLed(uint8_t pin)
: _pin(pin)
{
}

bool isInitialized() const
{
  return _initialized;
}

bool begin(uint32_t frequency = 5000, uint8_t resolution = 8)
{
    if (resolution == 0 || resolution > 14)
        return false;

    _resolution = resolution;
    _maxBrightness = ((uint32_t)1U << resolution) - 1U;

#if ESP_ARDUINO_VERSION_MAJOR >= 3
    _initialized = ledcAttach(_pin, frequency, resolution);
#else
    _channel = 0;

    if (ledcSetup(_channel, frequency, resolution) == 0)
        return false;

    ledcAttachPin(_pin, _channel);
    _initialized = true;
#endif

    return setBrightness(0);
}

bool setBrightness(uint16_t brightness)
{
    if (!_initialized)
        return false;

    if ((uint32_t)brightness > _maxBrightness)
        brightness = (uint16_t)_maxBrightness;

    // Active-low LED
    uint32_t duty = _maxBrightness - (uint32_t)brightness;

#if ESP_ARDUINO_VERSION_MAJOR >= 3
    return ledcWrite(_pin, duty);
#else
    ledcWrite(_channel, duty);
    return true;
#endif
}

private:
uint8_t _pin;
uint8_t _resolution = 8;
uint8_t _channel = 0;
uint32_t _maxBrightness = 255;
bool _initialized = false;
};

