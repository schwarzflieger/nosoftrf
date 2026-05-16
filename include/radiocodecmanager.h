#pragma once

#include "radiomode_enum.h"
#include "radiocodec.h"

class RadioCodecManager
{
public:
  static void registerCodec(const RadioMode mode, RadioCodec *codec);
  static RadioCodec* getCodec(const RadioMode mode);
  static const char* getAddressPrefix(const RadioMode mode);
};

