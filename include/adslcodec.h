#pragma once

#include <stdint.h>
#include "radiocodec.h"
#include "radioqueue.h"
#include "basicvehicle.h"


// ----------------------------------------------------------
class AdslCodec : public RadioCodec
{
public:
    bool decode(const RadioPacket& rp, BasicVehicle& out) override;
    bool encode(const BasicVehicle& rp, RadioPacket& out) override;
    const char* getAddressPrefix() const override;
private:
};

