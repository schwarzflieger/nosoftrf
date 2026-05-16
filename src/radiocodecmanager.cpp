#include "radiocodecmanager.h"
#include "radiocodec.h"
#include "radiomode_enum.h"


static RadioCodec* codecs[RadioMode::RADIO_MODES_NUMBER] = {};
static const char* prefixes[RadioMode::RADIO_MODES_NUMBER] = { "FA", "FL" }; // fanet, falarm

void RadioCodecManager::registerCodec(const RadioMode mode, RadioCodec* codec)
{
  if (codec != nullptr) {
    codecs[mode] = codec;
  }
}

RadioCodec* RadioCodecManager::getCodec(const RadioMode mode)
{
  return codecs[mode];
}

const char* RadioCodecManager::getAddressPrefix(const RadioMode mode)
{
  return prefixes[mode];
}

