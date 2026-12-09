#include "radioprotocolhandlermanager.h"


static RadioProtocolHandler* handlers[RadioMode::RADIO_MODES_NUMBER] = {};

void RadioProtocolHandlerManager::registerHandler(const RadioMode mode, RadioProtocolHandler* handler)
{
  if (handler!= nullptr) {
    handlers[mode] = handler;
  }
}

RadioProtocolHandler* RadioProtocolHandlerManager::getHandler(const RadioMode mode)
{
  return handlers[mode];
}

