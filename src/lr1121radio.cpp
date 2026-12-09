#include "lr1121radio.h"
#include "radioprotocolhandlermanager.h"

namespace {

static const uint32_t rfswitch_dio_pins_radiomaster[] = {
    RADIOLIB_LR11X0_DIO5, RADIOLIB_LR11X0_DIO6,
    RADIOLIB_LR11X0_DIO7, RADIOLIB_LR11X0_DIO8,
    RADIOLIB_NC
};

static const Module::RfSwitchMode_t rfswitch_table_radiomaster[] = {
    // mode                  DIO5  DIO6  DIO7  DIO8
    { LR11x0::MODE_STBY,   { LOW,  LOW,  LOW,  LOW  } },
    // SKY13373 ( V1-DIO7 V2-DIO8 )
    { LR11x0::MODE_RX,     { LOW,  LOW,  HIGH, HIGH } },
    { LR11x0::MODE_TX,     { LOW,  LOW,  LOW,  HIGH } },
    { LR11x0::MODE_TX_HP,  { LOW,  LOW,  LOW,  HIGH } },
    // AT2401C ( RXEN-DIO5 TXEN-DIO6 )
    { LR11x0::MODE_TX_HF,  { LOW,  HIGH, HIGH, LOW  } },
    { LR11x0::MODE_GNSS,   { LOW,  LOW,  LOW,  LOW  } },
    { LR11x0::MODE_WIFI,   { HIGH, LOW,  HIGH, LOW  } },
    END_OF_MODE_TABLE,
};

}

LR1121Radio* LR1121Radio::instance = nullptr;

LR1121Radio::LR1121Radio(int nss, int dio1, int rst, int busy)
        : module(nss, dio1, rst, busy),
          radio(&module)
{
}

bool LR1121Radio::begin(RadioMode mode, uint32_t freqHz)
{
    SPI.begin(SOC_GPIO_PIN_ELRS_SCK, SOC_GPIO_PIN_ELRS_MISO, SOC_GPIO_PIN_ELRS_MOSI);

    int state;

    auto handler = RadioProtocolHandlerManager::getHandler(mode);
    if (nullptr == handler) {
        // Error state
        return false;
    }
    const rf_proto_desc_t* descriptor = handler->getRadioProtocolDescriptor();
    bool high = (freqHz > 1000000000); /* above 1GHz */

    if (descriptor->modulation_type == RF_MODULATION_TYPE_LORA) {
        state = radio.begin((float)(freqHz/1e6));
        if(state != RADIOLIB_ERR_NONE) return false;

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
        Serial.printf("%s is activated...\r\n", descriptor->name);
    }
    else if(descriptor->modulation_type == RF_MODULATION_TYPE_2FSK) {
        state = radio.beginGFSK((float)(freqHz/1e6));
        if(state != RADIOLIB_ERR_NONE) return false;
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
        Serial.printf("%s is activated, packet length is %d\r\n", descriptor->name, pkt_size);
    }
    else {
        Serial.println("Error: Unknown radio protocol!");
        return false;
    }
    radio.setRxBoostedGainMode(true);

    radio.setRfSwitchTable(rfswitch_dio_pins_radiomaster, rfswitch_table_radiomaster);
    state = radio.setOutputPower(2, true, 48); // 2dBm by default (low power mode)

    instance = this;

    attachInterrupt(digitalPinToInterrupt(module.getIrq()), isr, RISING);

    radio.startReceive();
    return true;
}

bool LR1121Radio::send(uint8_t* data, size_t len)
{
    int state = radio.transmit(data, len);
    radio.startReceive();
    return state == RADIOLIB_ERR_NONE;
}

int16_t LR1121Radio::setFrequency(uint32_t freqHz)
{
    return radio.setFrequency( ((float)freqHz)/1000000.0f );
}

void LR1121Radio::setTxPower(int dbm)
{
    int16_t state = radio.setOutputPower(dbm, true, 48);
}

bool LR1121Radio::readPacket(RadioPacket& pkt)
{
    size_t len = radio.getPacketLength();
    if(len > RADIO_MAX_PACKET_SIZE) {
        len = RADIO_MAX_PACKET_SIZE;
    }

    if(radio.readData(pkt.data, len) != RADIOLIB_ERR_NONE)
        return false;

    pkt.len = len;
    pkt.rssi = radio.getRSSI();
    pkt.snr  = radio.getSNR();

    return true;
}

void LR1121Radio::startReceive()
{
    radio.startReceive();
}

int32_t LR1121Radio::getInstantRssi() const
{
    return (int32_t)(radio.getRSSI(false, true)*256.0f);
}

void IRAM_ATTR LR1121Radio::isr()
{
    if(instance) {
        instance->receivedFlag = true;  // direct, no wrapper
    }
}

void LR1121Radio::printDeviceInfo()
{
    LR11x0VersionInfo_t info;
    radio.getVersionInfo (&info);

    Serial.printf("Radio Hardware revision: %d\r\n", info.hardware);

    const char* deviceName = nullptr;
    switch(info.device) {
        case RADIOLIB_LR11X0_DEVICE_LR1110:
            deviceName = "LR1110";
            break;
        case RADIOLIB_LR11X0_DEVICE_LR1120:
            deviceName = "LR1120";
            break;
        case RADIOLIB_LR11X0_DEVICE_LR1121:
            deviceName = "LR1121";
            break;
        case RADIOLIB_LR11X0_DEVICE_BOOT:
            deviceName = "Bootloader mode";
            break;
        default:
            deviceName = "Unknown";
            break;
    }
    Serial.printf("Radio Device: %s\r\n", deviceName);

    Serial.printf("Radio Firmware: %d.%d\r\n", info.fwMajor, info.fwMinor);
}
