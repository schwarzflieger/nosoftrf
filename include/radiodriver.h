#pragma once

#include <Arduino.h>
#include <RadioLib.h>
#include "baseradio.h"
#include "radiomode_enum.h"
#include "radioprotocol.h"

template<typename T>
class RadioDriver: public BaseRadio {
public:
    RadioDriver(const RadioModulePins& pins);

    bool begin(RadioMode mode) override;
    bool send(uint8_t* data, size_t len) override;
    int16_t setFrequency(uint32_t freqHz) override;
    int32_t getInstantRssi() const override;
    bool setReceiverGain(int gain) override;
protected:
    bool readPacket(RadioPacket& pkt) override;
    void startReceive() override;
    virtual bool configureGfsk(const rf_proto_desc_t* descriptor,  uint32_t freqHz);
    virtual bool configureLora(const rf_proto_desc_t* descriptor,  uint32_t freqHz);
    virtual bool configureOok (const rf_proto_desc_t* descriptor,  uint32_t freqHz);
    virtual bool configureRfSwitch();
private:
    static void IRAM_ATTR isr();
protected:
    mutable T radio;
private:
    Module module;
    RadioModulePins _pins;

    static RadioDriver<T>* instance;
};

#include "radiodriver.tpp"
