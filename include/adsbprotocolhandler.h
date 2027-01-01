#pragma once

#include <cstdint>
#include <climits>

#include "radioprotocolhandler.h"


class AdsbProtocolHandler : public RadioProtocolHandler
{
public:
    explicit AdsbProtocolHandler();
    void loop() override;
    virtual RadioMode getRadioMode() const override;
    virtual RadioCodec* getRadioCodec() const override;
    virtual void init() override;
    virtual const rf_proto_desc_t* getRadioProtocolDescriptor() const override;
private:
};

