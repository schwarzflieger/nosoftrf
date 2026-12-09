#pragma once

#include <Arduino.h>
#include <RadioLib.h>
#include "baseradio.h"
#include "radiomode_enum.h"

class LR1121Radio : public BaseRadio {
public:
    LR1121Radio(int nss, int dio1, int rst, int busy);

    bool begin(RadioMode mode, uint32_t freqHz) override;
    bool send(uint8_t* data, size_t len) override;
    int16_t setFrequency(uint32_t freqHz) override;
    void setTxPower(int dbm) override;
    void printDeviceInfo();
    int32_t getInstantRssi() const override;
protected:
    bool readPacket(RadioPacket& pkt) override;
    void startReceive() override;
private:
    static void IRAM_ATTR isr();

private:
    Module module;
    mutable LR1121 radio;

    static LR1121Radio* instance;
};

