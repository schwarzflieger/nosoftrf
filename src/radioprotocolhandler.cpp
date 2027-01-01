#include "radioprotocolhandler.h"
#include "globals.h"

//    void setBaseRadio(BaseRadio* radio) { _baseRadio = radio; };
//    int16_t setFrequency(uint32_t freqHz) { if (_baseRadio) return _baseRadio->setFrequency(freqHz); return -1; /* Error unknown */ }

int16_t RadioProtocolHandler::setFrequency(uint32_t freqHz)
{
    if (_baseRadio)
        return _baseRadio->setFrequency(freqHz);

    return -1; /* Error unknown */
}

bool RadioProtocolHandler::isCarrierDetected(int32_t dbAvobeNoiseFloor) const
{
    if (_baseRadio)
        return _baseRadio->isCarrierDetected(dbAvobeNoiseFloor);

    return false;
}

void RadioProtocolHandler::begin(uint8_t freqPlan, BaseRadio* baseRadio)
{
    uint8_t radioProtocol = 0u;

    switch(getRadioMode())
    {
      case RadioMode::FALARM:
          radioProtocol = RF_PROTOCOL_LEGACY; // legacy is FALARM
          break;
      case RadioMode::FANET:
          radioProtocol = RF_PROTOCOL_FANET;
          break;
      case RadioMode::ADSL:
          radioProtocol = RF_PROTOCOL_ADSL_860;
          break;
      case RadioMode::ADSB:
          radioProtocol = RF_PROTOCOL_ADSB_1090;
          break;
      default:
          radioProtocol = RF_PROTOCOL_NONE;
          break;
    }
    _freqPlan.setPlan(freqPlan, radioProtocol);

   _baseRadio = baseRadio;
   if (_baseRadio != nullptr) {
       _baseRadio->begin(getRadioMode());
   }
   init();
}

void RadioProtocolHandler::transmit()
{
    if (g_txPower != TxPower::TX_POWER_OFF && g_thisVehicle.fix_type > 2 && g_thisVehicle.valid == true)
    {
        RadioPacket rp;
        if (_baseRadio != nullptr && g_thisVehicle.valid != false) {
            if (getRadioCodec()->encode(g_thisVehicle, rp))
            {
                _baseRadio->send(rp.data, rp.len);
                g_radioStatistics.packetsSent++;
            }
        }
    }
}

const FreqPlan* RadioProtocolHandler::getFreqPlan() const
{
    return &_freqPlan;
}

