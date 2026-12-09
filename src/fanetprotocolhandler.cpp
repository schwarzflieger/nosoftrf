#include <cstdint>
#include <climits>

#include "fanetprotocolhandler.h"
#include "fanetcodec.h"
#include "utils.h"

const rf_proto_desc_t fanet_proto_desc = {
  .name             = {'F','A','N','E','T', 0},
  .type             = RF_PROTOCOL_FANET,
  .modulation_type  = RF_MODULATION_TYPE_LORA,
  .syncword         = { 0xF1 },  // FANET+
  .syncword_size    = 1,

  .bandwidth        = RF_RX_BANDWIDTH_SS_125KHZ, /* RF_RX_BANDWIDTH_SS_250KHZ */

  .air_time         = 36,
};


FanetProtocolHandler::FanetProtocolHandler() : RadioProtocolHandler()
{
}

void FanetProtocolHandler::init()
{
    Serial.println("FANET handler is initialized");
}

RadioMode FanetProtocolHandler::getRadioMode() const
{
  return RadioMode::FANET;
}

RadioCodec* FanetProtocolHandler::getRadioCodec() const
{
  static FanetCodec codec;
  return &codec;
}

const rf_proto_desc_t* FanetProtocolHandler::getRadioProtocolDescriptor() const
{
    return &fanet_proto_desc;
}

void FanetProtocolHandler::loop()
{
    static uint64_t target_time = 0u;
    const uint64_t now = Utils::getCurrentTime_ms();
    const uint32_t utcSecond = static_cast<uint32_t>(now / 1000);
    const uint16_t ms = static_cast<uint16_t>(now % 1000);

    if (now >= target_time)
    {
        // Random TX start; upper bound is exclusive.
        target_time = now + Utils::getRandomNumber(2500, 3500);

        transmit();
    }
}

