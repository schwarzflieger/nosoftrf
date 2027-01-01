#include <cstdint>
#include <climits>

#include "adsbprotocolhandler.h"
#include "adsbcodec.h"
#include "utils.h"

const rf_proto_desc_t adsb_proto_desc = {
  .name            = {'A','D','S','-','B', 0},
  .type            = RF_PROTOCOL_ADSB_1090,
  .modulation_type = RF_MODULATION_TYPE_PPM,
  .syncword        = {0xA6},
  .syncword_size   = 1,
  .payload_size    = 26,
  .bitrate         = RF_BITRATE_2000KBPS,
  .whitening       = RF_WHITENING_MANCHESTER,
  .bandwidth       = RF_RX_BANDWIDTH_SS_3076KHZ,
};



AdsbProtocolHandler::AdsbProtocolHandler() : RadioProtocolHandler()
{
}

void AdsbProtocolHandler::init()
{
    Serial.println("ADS-B handler is initialized");
}

RadioMode AdsbProtocolHandler::getRadioMode() const
{
  return RadioMode::ADSB;
}

RadioCodec* AdsbProtocolHandler::getRadioCodec() const
{
  static AdsbCodec codec;
  return &codec;
}

const rf_proto_desc_t* AdsbProtocolHandler::getRadioProtocolDescriptor() const
{
    return &adsb_proto_desc;
}

void AdsbProtocolHandler::loop()
{
    // empty because no ads-b transmit is allowed
}

