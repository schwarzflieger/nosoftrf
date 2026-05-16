#pragma once

#include <Arduino.h>
#include <RadioLib.h>
#include "baseradio.h"
#include "radiomode_enum.h"

class LR1121Radio : public BaseRadio {
public:
    LR1121Radio(int nss, int dio1, int rst, int busy);

    bool begin(RadioMode mode, float freqMHz);
    bool send(uint8_t* data, size_t len);
    void setFrequency(float mhz);
    void setTxPower(int dbm);
    void printDeviceInfo();
protected:
    bool readPacket(RadioPacket& pkt) override;
    void startReceive() override;
private:
    static void IRAM_ATTR isr();

private:
    Module module;
    LR1121 radio;

    static LR1121Radio* instance;
};

