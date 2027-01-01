#include "radiodriver.h"
#include "radioprotocolhandlermanager.h"


template<typename T>
RadioDriver<T>* RadioDriver<T>::instance = nullptr;

template<typename T>
RadioDriver<T>::RadioDriver(const RadioModulePins& pins)
        : module(pins.nss, pins.dio1, pins.reset, pins.busy),
          radio(&module),
          _pins(pins)
{
}

template<typename T>
bool RadioDriver<T>::begin(RadioMode mode)
{
    SPI.begin(_pins.sck, _pins.miso, _pins.mosi);

    int state;

    auto handler = RadioProtocolHandlerManager::getHandler(mode);
    if (nullptr == handler) {
        // Error state
        return false;
    }

    auto freqPlan = handler->getFreqPlan();
    if (nullptr == freqPlan) {
        // Error state
        return false;
    }

    uint32_t freqHz = freqPlan->BaseFreq;

    const rf_proto_desc_t* descriptor = handler->getRadioProtocolDescriptor();
    if (nullptr == descriptor) {
        // Error state
        return false;
    }

    _mode = mode; // mode could be used in configure functions to set mode-specific parameters, so set it before calling configure functions

    if (descriptor->modulation_type == RF_MODULATION_TYPE_LORA) {
        if (!configureLora(descriptor, freqHz)) {
            return false;
        }
    }
    else if (descriptor->modulation_type == RF_MODULATION_TYPE_2FSK) {
        if (!configureGfsk(descriptor, freqHz)) {
            return false;
        }
    }
    else if (descriptor->modulation_type == RF_MODULATION_TYPE_PPM) {
        if (!configureOok(descriptor, freqHz)) {
            return false;
        }
    }
    else {
        Serial.println("Error: Unknown radio protocol!");
        return false;
    }

    Serial.printf("%s is activated...\r\n", descriptor->name);

#if defined(RADIO_MODULE_LR1121)
    // Semtech specifies that boosted mode provides approximately:
    // - 2 dB better sensitivity
    // - 2 mA additional RX current consumption
    radio.setRxBoostedGainMode(true);
#elif defined(RADIO_MODULE_LR2021)
    // radio.setRxBoostedGainMode(7)
    // 4 is recommended for HF path in the datasheet
    // 0 (the default) is recommended for LF path
    if (_mode == RadioMode::ADSB) {
        radio.setRxBoostedGainMode(7); // TODO: evaluate if this is the best value for ADS-B reception, recommended is 0
        setReceiverGain(10); // 10 dB gain for ADS-B reception
    }
    else {
        //radio.setRxBoostedGainMode(0); // 0 id the default, no need for this call
        setReceiverGain(0); // 0 - means automatic gain control (AGC) is enabled,
    }
#endif

    configureRfSwitch();
    setTxPower(-10); // -10 dBm by default

    instance = this;

    attachInterrupt(digitalPinToInterrupt(module.getIrq()), isr, RISING);

    startReceive();

    return true;
}

template<typename T>
bool RadioDriver<T>::send(uint8_t* data, size_t len)
{
    int state = radio.transmit(data, len);
    radio.startReceive();
    return state == RADIOLIB_ERR_NONE;
}

template<typename T>
int16_t RadioDriver<T>::setFrequency(uint32_t freqHz)
{
    return radio.setFrequency( ((float)freqHz)/1000000.0f );
}

template<typename T>
bool RadioDriver<T>::readPacket(RadioPacket& pkt)
{
    size_t len = radio.getPacketLength();
    if(len > RADIO_MAX_PACKET_SIZE) {
        len = RADIO_MAX_PACKET_SIZE;
    }

    if (len == 0) {
        return false;
    }

    if(radio.readData(pkt.data, len) != RADIOLIB_ERR_NONE)
        return false;

    pkt.len = len;
    pkt.rssi = radio.getRSSI();
    pkt.snr  = radio.getSNR();

    return true;
}

template<typename T>
void RadioDriver<T>::startReceive()
{
    radio.startReceive();
}

template<typename T>
int32_t RadioDriver<T>::getInstantRssi() const
{
    return (int32_t)(radio.getRSSI(false, true)*256.0f);
}

template<typename T>
void IRAM_ATTR RadioDriver<T>::isr()
{
    if(instance) {
        instance->receivedFlag = true;  // direct, no wrapper
    }
}

template<typename T>
bool RadioDriver<T>::configureGfsk(const rf_proto_desc_t* descriptor,  uint32_t freqHz)
{
    int state = radio.beginGFSK((float)(freqHz/1e6));
    if(state != RADIOLIB_ERR_NONE) return false;

    bool high = (freqHz > 1000000000); /* above 1GHz */

    radio.setCRC(false, 0);
    radio.setWhitening(false, 0); // TODO: check if second param should be 0 or 1

    // setting the bitrate
    float br;
    switch (descriptor->bitrate)
    {
    case RF_BITRATE_38400:
      br = high ? 125.0 :  38.4;
      break;
    case RF_BITRATE_100KBPS:
    default:
      br = high ? 125.0 : 100.0;
      break;
    }
    state = radio.setBitRate(br); // TODO: evaluate return value

    // set frequency deviation
    float fdev;
    switch (descriptor->deviation)
    {
    case RF_FREQUENCY_DEVIATION_10KHZ:
      fdev = high ? 62.5 : 10.0; /* SX128x minimum is 62.5 kHz */
      break;
    case RF_FREQUENCY_DEVIATION_19_2KHZ:
      fdev = 19.2;
      break;
    case RF_FREQUENCY_DEVIATION_25KHZ:
      fdev = 25.0;
      break;
    case RF_FREQUENCY_DEVIATION_50KHZ:
    case RF_FREQUENCY_DEVIATION_NONE:
    default:
      fdev = high ? 62.5 : 50.0;
      break;
    }
    state = radio.setFrequencyDeviation(fdev); // TODO: evaluate return value

    // set bandwidth
    float bw;
    switch (descriptor->bandwidth)
    {
    case RF_RX_BANDWIDTH_SS_50KHZ:
      bw = 117.3;
      break;
    case RF_RX_BANDWIDTH_SS_62KHZ:
      bw = 156.2;
      break;
    case RF_RX_BANDWIDTH_SS_100KHZ:
      bw = 234.3;
      break;
    case RF_RX_BANDWIDTH_SS_166KHZ:
      bw = 312.0;
      break;
    case RF_RX_BANDWIDTH_SS_200KHZ:
    case RF_RX_BANDWIDTH_SS_250KHZ:  /* TBD */
    case RF_RX_BANDWIDTH_SS_1567KHZ: /* TBD */
      bw = 467.0;
      break;
    case RF_RX_BANDWIDTH_SS_125KHZ:
    default:
      bw = 234.3;
      break;
    }
    state = radio.setRxBandwidth(bw); // TODO: evaluate return value

    radio.setPreambleLength(descriptor->preamble_size * 8);
    radio.setDataShaping(RADIOLIB_SHAPING_0_5);
    radio.disableAddressFiltering();

    // set sync word
    radio.setSyncWord((uint8_t*)descriptor->syncword, descriptor->syncword_size);

    size_t pkt_size = descriptor->payload_size + descriptor->crc_size;
    if (descriptor->whitening == RF_WHITENING_MANCHESTER) {
        pkt_size+= pkt_size; // due to Manchester encoding, the actual packet size on the air is doubled
    }
    radio.fixedPacketLengthMode(pkt_size);

    return true;
}

template<typename T>
bool RadioDriver<T>::configureLora(const rf_proto_desc_t* descriptor,  uint32_t freqHz)
{
    int state = radio.begin((float)(freqHz/1e6));
    if(state != RADIOLIB_ERR_NONE) return false;

    bool high = (freqHz > 1000000000); /* above 1GHz */

    // setting the bandwidth
    float bw;
    switch (descriptor->bandwidth)
    {
    case RF_RX_BANDWIDTH_SS_62KHZ:
      bw = high ? 203.125 : 125.0; /* BW_125 */
      break;
    case RF_RX_BANDWIDTH_SS_250KHZ:
      bw = high ? 812.5   : 500.0; /* BW_500 */
      break;
    case RF_RX_BANDWIDTH_SS_125KHZ:
    default:
      bw = high ? 406.25  : 250.0; /* BW_250 */
      break;
    }
    radio.setBandwidth(bw);

    // spreading factor and coding rate needs to be set for FANET
    // protocol. For future LORA based protocols a conditional check
    // might be needed
    radio.setSpreadingFactor(7);
    radio.setCodingRate(5);

    radio.setCRC(true);

    radio.setPreambleLength(8);
    radio.explicitHeader();

    radio.setSyncWord(descriptor->syncword[0]);

    return true;
}

template<typename T>
bool RadioDriver<T>::configureOok (const rf_proto_desc_t* descriptor,  uint32_t freqHz)
{
    return false;
}

template<typename T>
bool RadioDriver<T>::configureRfSwitch()
{
    return false;
}


template<typename T>
bool RadioDriver<T>::setReceiverGain(int gain)
{
    return false;
}