#pragma once

#include "radiomode_enum.h"
#include "radioprotocolhandler.h"

class RadioProtocolHandlerManager
{
public:
  static void registerHandler(const RadioMode mode, RadioProtocolHandler* handler);
  static RadioProtocolHandler* getHandler(const RadioMode mode);
};

