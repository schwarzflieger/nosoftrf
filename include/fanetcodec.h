#pragma once

#include "radioqueue.h"
#include "basicvehicle.h"
#include "radiocodec.h"


class FanetCodec : public RadioCodec
{
public:
    bool decode(const RadioPacket& rp, BasicVehicle& out) override;
    bool encode(const BasicVehicle& in, RadioPacket& rp) override;
    uint32_t getMinumimTxDelay() override;
    uint32_t getMaximumTxDelay() override;
private:
};

