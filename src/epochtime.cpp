#include <Arduino.h>
#include "epochtime.h"


uint64_t EpochTime::_epoch_ms_at_set = 0;
uint32_t EpochTime::_epoch_us_fraction = 0;
uint32_t EpochTime::_millis_at_set = 0;

void EpochTime::setTimeMicros(uint64_t epoch_us)
{
    _epoch_ms_at_set = epoch_us / 1000ULL;
    _epoch_us_fraction = (uint32_t)(epoch_us % 1000ULL);
    _millis_at_set = millis();
}

uint64_t EpochTime::nowMillis()
{
    return _epoch_ms_at_set +
           (uint32_t)(millis() - _millis_at_set);
}

uint64_t EpochTime::nowMicros()
{
    return nowMillis() * 1000ULL +
           _epoch_us_fraction;
}

uint32_t EpochTime::now()
{
    return nowMillis() / 1000UL;
}