#pragma once

#include "baseradio.h"
#include "radiomode_enum.h"
//#include "radioqueue.h"
#include "radiocodec.h"
#include "freqplan.h"
#include "radioprotocol.h"

class RadioProtocolHandler
{
public:
    void begin(uint8_t freqPlan, BaseRadio* baseRadio);
    const FreqPlan* getFreqPlan() const;
public:
    virtual void init() = 0;
    virtual void loop() = 0;
    virtual RadioMode getRadioMode() const = 0;
    virtual RadioCodec* getRadioCodec() const = 0;
    virtual const rf_proto_desc_t* getRadioProtocolDescriptor() const = 0;
protected:
    int16_t setFrequency(uint32_t freqHz);
    void transmit();
    bool isCarrierDetected() const;
    bool isCarrierDetected(int32_t dbAvobeNoiseFloor) const;
protected:
    BaseRadio* _baseRadio = nullptr;
    FreqPlan _freqPlan;
};

