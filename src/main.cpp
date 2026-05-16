#include <Arduino.h>
#include <TimeLib.h>
#include "globals.h"
#include "portal.h"
#include "ws2812.h"
#include "lr1121radio.h"
#include "fanetcodec.h"
#include "falarmcodec.h"
#include "utils.h"
#include "vehiclecache.h"
#include "radiocodecmanager.h"
#include "txpower_enum.h"
#include "comprotocol_enum.h"
#include "msp_protocol.h"
#include "MAVLink/common/mavlink.h"


/* ===================== DEFINES ===================== */
#define COLOR_DELAY_US (10 * 1000)    // 10 ms


/* ===================== GLOBALS ===================== */
WS2812<1> led(SOC_GPIO_PIN_ELRS_PIXEL);

LR1121Radio radio(SOC_GPIO_PIN_ELRS_SS, SOC_GPIO_PIN_ELRS_DIO9,
                  SOC_GPIO_PIN_ELRS_RST, SOC_GPIO_PIN_ELRS_BUSY);

FanetCodec fanetCodec;
FalarmCodec falarmCodec;

BasicVehicle thisVehicle;

TxPower txPower = TxPower::TX_POWER_OFF;

CommunicationProtocol communicationProtocol = CommunicationProtocol::COM_MAVLINK;

/* ==================== LOCAL FUNCTIONS =================== */
static void sendMavlink(const BasicVehicle& pkt)
{
    if (!pkt.valid) return;

#if 0
typedef struct __mavlink_adsb_vehicle_t {
 uint32_t ICAO_address; /*<  ICAO address*/
 int32_t lat; /*< [degE7] Latitude*/
 int32_t lon; /*< [degE7] Longitude*/
 int32_t altitude; /*< [mm] Altitude(ASL)*/
 uint16_t heading; /*< [cdeg] Course over ground*/
 uint16_t hor_velocity; /*< [cm/s] The horizontal velocity*/
 int16_t ver_velocity; /*< [cm/s] The vertical velocity. Positive is up*/
 uint16_t flags; /*<  Bitmap to indicate various statuses including valid data fields*/
 uint16_t squawk; /*<  Squawk code*/
 uint8_t altitude_type; /*<  ADSB altitude type.*/
 char callsign[9]; /*<  The callsign, 8+null*/
 uint8_t emitter_type; /*<  ADSB emitter type.*/
 uint8_t tslc; /*< [s] Time since last communication in seconds*/
} mavlink_adsb_vehicle_t;
#endif

    mavlink_adsb_vehicle_t vehicle;
    vehicle.ICAO_address = pkt.address;
    snprintf(vehicle.callsign, sizeof(vehicle.callsign), "%s%06X", RadioCodecManager::getAddressPrefix(pkt.radioMode),  vehicle.ICAO_address);
    vehicle.lat          = pkt.lat;
    vehicle.lon          = pkt.lon;
    vehicle.altitude     = pkt.alt;
    vehicle.heading      = pkt.cog;
    vehicle.hor_velocity = pkt.vel;
    vehicle.squawk       = 7000;
    vehicle.emitter_type = pkt.aircraft_type;
    vehicle.altitude_type= 0; // TODO: 0=unknown, 1=pressure, 2=geometric. Should I set it to 2?
    vehicle.flags  = ADSB_FLAGS_VALID_ALTITUDE | ADSB_FLAGS_VALID_COORDS | ADSB_FLAGS_VALID_HEADING;
    vehicle.flags |= ADSB_FLAGS_VALID_VELOCITY | ADSB_FLAGS_VALID_CALLSIGN | ADSB_FLAGS_VALID_SQUAWK;
    vehicle.tslc = 0u;  // as we report it immediately, time since last communication is 0

    msp_adsb_vehicle_t vehicleMsp;
    vehicleMsp.ICAO_address = pkt.address;
    snprintf(vehicleMsp.callsign, sizeof(vehicleMsp.callsign), "%s%06X", RadioCodecManager::getAddressPrefix(pkt.radioMode),  vehicleMsp.ICAO_address);
    vehicleMsp.lat          = pkt.lat;
    vehicleMsp.lon          = pkt.lon;
    vehicleMsp.altitude     = pkt.alt;
    vehicleMsp.heading      = pkt.cog;
    vehicleMsp.hor_velocity = pkt.vel;
    vehicleMsp.squawk       = 7000;
    vehicleMsp.emitter_type = pkt.aircraft_type;
    vehicleMsp.altitude_type= 0; // TODO: 0=unknown, 1=pressure, 2=geometric. Should I set it to 2?
    vehicleMsp.flags  = ADSB_FLAGS_VALID_ALTITUDE | ADSB_FLAGS_VALID_COORDS | ADSB_FLAGS_VALID_HEADING;
    vehicleMsp.flags |= ADSB_FLAGS_VALID_VELOCITY | ADSB_FLAGS_VALID_CALLSIGN | ADSB_FLAGS_VALID_SQUAWK;
    vehicleMsp.tslc = 0u;  // as we report it immediately, time since last communication is 0

    VehicleCacheEntry cacheEntry = {
        .icao = pkt.address,
        .lat = pkt.lat,
        .lon = pkt.lon,
        .last_seen = pkt.time_usec,
        .altitude = pkt.alt,
        .vert_speed = 0
    };

    VehicleCacheEntry* cacheVehicle = VehicleCache::updateVehicleCache(cacheEntry);
    if (cacheVehicle) {
        vehicle.ver_velocity = cacheVehicle->vert_speed;
        vehicle.flags |=  ADSB_FLAGS_VERTICAL_VELOCITY_VALID;
        vehicleMsp.ver_velocity = cacheVehicle->vert_speed;
        vehicleMsp.flags |=  ADSB_FLAGS_VERTICAL_VELOCITY_VALID;
    }
#ifndef ENABLE_SPEED_FILTER
    cacheVehicle->wrong_speed_counter = 0u;
#endif
    if (cacheVehicle && cacheVehicle->wrong_speed_counter == 0u) {
        if (communicationProtocol == CommunicationProtocol::COM_MSP) {
            msp_message_t msg;
            uint8_t buf[MSP_MAX_PAYLOAD];
            msp_msg_adsb_vehicle_encode(&msg, &vehicleMsp);
            Serial.write(buf, msp_msg_to_send_buffer(buf, &msg));
        }
        else if (communicationProtocol == CommunicationProtocol::COM_MAVLINK) {
            mavlink_message_t msg;
            uint8_t buf[MAVLINK_MAX_PACKET_LEN];
            mavlink_msg_adsb_vehicle_encode(MAVLINK_SYS_ID, MAVLINK_COMP_ID, &msg, &vehicle);
            Serial.write(buf, mavlink_msg_to_send_buffer(buf, &msg));
        }
    }
}

static BasicVehicle processPacket(const RadioPacket &pkt, RadioMode mode)
{
  BasicVehicle fpkt;
  fpkt.valid = false;

  RadioCodec* codec = RadioCodecManager::getCodec(mode);
  if (codec != nullptr)
      codec->decode(pkt, fpkt);

  fpkt.rssi = pkt.rssi;
  fpkt.snr  = pkt.snr;
  fpkt.time_usec = Utils::getCurrentTime_us();
  return fpkt;
}

void adjustSystemTime(uint64_t time_unix_usec)
{
    uint32_t newTime = time_unix_usec/1e6;
    if (newTime != now()) {
        setTime(newTime);
    }
}

void sendHeartbeat()
{
    static uint32_t prevTime = 0u;

    uint32_t now = millis();
    if (now - prevTime > 1000) {

        if (communicationProtocol == CommunicationProtocol::COM_MAVLINK)
        {
            mavlink_message_t msg;
            uint8_t buf[MAVLINK_MAX_PACKET_LEN];

            mavlink_msg_heartbeat_pack(
                MAVLINK_SYS_ID, MAVLINK_COMP_ID, &msg,
                MAV_TYPE_ADSB,
                MAV_AUTOPILOT_GENERIC,
                MAV_MODE_MANUAL_ARMED,
                0,
                MAV_STATE_ACTIVE
            );

            Serial.write(buf, mavlink_msg_to_send_buffer(buf, &msg));
        }
        else if (communicationProtocol == CommunicationProtocol::COM_MSP) {
            msp_message_t msg;
            uint8_t buf[MSP_MAX_PAYLOAD];
            msp_msg_gps_raw_int_request_encode(&msg);
            Serial.write(buf, msp_msg_to_send_buffer(buf, &msg));
        }

        prevTime = now;
    }
}

void receiveMsp()
{
    uint8_t buf[MSP_MAX_PAYLOAD];
    msp_message_t msgin, msgout;

    while (Serial.available()) {
        uint8_t byte = Serial.read();
        if (msp_parse_char(byte, &msgin)) {
            // Serial.printf("Received MSP message: ID=%d\n", msgin.function);
            // first do passthrough Serial to Serial1
            Serial1.write(buf, msp_msg_to_send_buffer(buf, &msgin));

            switch(msgin.function) {
            case MSP2_INAV_GPS_RAW_INT:
                msp_gps_raw_int_t gps_raw_int;
                if (msp_msg_gps_raw_int_request_decode(&msgin, &gps_raw_int)) {
                    memcpy((void*)&thisVehicle, (const void*)&gps_raw_int, sizeof(msp_gps_raw_int_t));
                    adjustSystemTime(thisVehicle.time_usec);
                    if (thisVehicle.fix_type > 2) {
                        thisVehicle.valid = true;
                    }
                }
                break;
            default:
                break;
            }

        }
    }

    while (Serial1.available()) {
        uint8_t byte = Serial1.read();
        if (msp_parse_char(byte, &msgout)) {
            // Serial.printf("Received MSP message: ID=%d\n", msgin.function);
            switch(msgout.function) {
            case MSP2_INAV_GPS_RAW_INT:
                // block MSP2_INAV_GPS_RAW_INT requests because they are sent by the first device in the chain.
                continue;
            default:
                break;
            }
            // passthrough Serial1 to Serial
            Serial.write(buf, msp_msg_to_send_buffer(buf, &msgout));
        }
    }
}

void receiveMavLink()
{
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    mavlink_message_t msgin, msgout;
    mavlink_status_t status;

    while (Serial.available()) {
        uint8_t byte = Serial.read();
        if (mavlink_parse_char(MAVLINK_COMM_0, byte, &msgin, &status)) {
            // Serial.printf("Received MAVLink message: ID=%d\n", msgin.msgid);
            // first do passthrough Serial to Serial1
            Serial1.write(buf, mavlink_msg_to_send_buffer(buf, &msgin));

            switch(msgin.msgid) {
#if 0
            case MAVLINK_MSG_ID_SYSTEM_TIME:
                mavlink_system_time_t system_time;
                mavlink_msg_system_time_decode(&msgin, &system_time);
                adjustSystemTime(system_time.time_unix_usec);
                break;
#endif
            case MAVLINK_MSG_ID_GPS_RAW_INT:
                mavlink_gps_raw_int_t gps_raw_int;
                mavlink_msg_gps_raw_int_decode(&msgin, &gps_raw_int);
                memcpy((void*)&thisVehicle, (const void*)&gps_raw_int, sizeof(mavlink_gps_raw_int_t));
                adjustSystemTime(thisVehicle.time_usec);
                if (thisVehicle.fix_type > 2) {
                    thisVehicle.valid = true;
                }
                break;
            default:
                break;
            }
        }
    }

    while (Serial1.available()) {
        uint8_t byte = Serial1.read();
        if (mavlink_parse_char(MAVLINK_COMM_0, byte, &msgout, &status)) {
            switch(msgout.msgid) {
            case MAVLINK_MSG_ID_HEARTBEAT:
                // block heartbeat messages because they are sent by the first device in the chain.
                continue;
            default:
                break;
            }
            // passthrough Serial1 to Serial
            Serial.write(buf, mavlink_msg_to_send_buffer(buf, &msgout));
        }
    }
}

void transmit()
{
    // we are ignoring packet time in the air
    static uint32_t nextTxTime = 0u;
    if (txPower != TxPower::TX_POWER_OFF && thisVehicle.fix_type > 2 && thisVehicle.valid == true)
    {
        if (millis() >= nextTxTime) {
            uint32_t minDelay = RadioCodecManager::getCodec(thisVehicle.radioMode)->getMinumimTxDelay();
            uint32_t maxDelay = RadioCodecManager::getCodec(thisVehicle.radioMode)->getMaximumTxDelay();
            if (maxDelay > minDelay) {
                nextTxTime = millis() + Utils::getRandomNumber(minDelay, maxDelay);
            }
            RadioPacket rp;

            if (RadioCodecManager::getCodec(thisVehicle.radioMode)->encode(thisVehicle, rp)) {
                radio.send(rp.data, rp.len);
                radioStatistics.packetsSent++;
            }
        }
    }
}

void checkIfCoordsAreValid()
{
    // if there are no updates from the FC longer than 10 sec then we assume
    // that the coords from the last update aren't valid to transmit anymore
    if ( (now() - (thisVehicle.time_usec/1e6)) > 10) {
        thisVehicle.valid = false;
    }
}

void updateLed()
{
  static uint16_t hue = 0u;
  static unsigned long lastLedUpdate = 0u;

  uint32_t now = micros();
  if (now - lastLedUpdate >= COLOR_DELAY_US) {
      lastLedUpdate = now;

      led.setPixelHSV(0, hue, 255, 255);
      led.show();

      hue += 1;
      if (hue >= 360) hue = 0;
  }
}


/* ===================== SETUP / LOOP ===================== */
void setup()
{
  memset(&radioStatistics, 0, sizeof(radioStatistics));

  setTime(0); // reset the system time to 0, it will be updated when we receive the first GPS message with a valid timestamp from the FC

  prefs.begin("settings", true);
  int16_t radioProto = prefs.getChar("radioproto", -1);
  int16_t comProto = prefs.getChar("comproto", 0);
  int16_t txpower = prefs.getChar("txpower", -1);
  int32_t uartSpeed = prefs.getInt("uartspeed", SERIAL_SPEED);
  int16_t mavlinkVersion = prefs.getChar("mavlinkversion", 2);
  prefs.end();

  Serial.end();
  Serial.setTxBufferSize(512);
  Serial.setRxBufferSize(512);
  Serial.begin(uartSpeed, SERIAL_8N1, SOC_GPIO_PIN_ELRS_MAV_RX, SOC_GPIO_PIN_ELRS_MAV_TX);

  Serial1.end();
  Serial1.setTxBufferSize(512);
  Serial1.setRxBufferSize(512);
  Serial1.begin(uartSpeed, SERIAL_8N1, SOC_GPIO_PIN_ELRS_CONS_RX, SOC_GPIO_PIN_ELRS_CONS_TX);

  Utils::printSystemInfo();

  led.begin();
  led.setBrightness(128);

  if (comProto < 0 || comProto >= (int8_t)CommunicationProtocol::COM_PROTO_NUMBER)
  {
      communicationProtocol = CommunicationProtocol::COM_MAVLINK;
  } else {
      communicationProtocol = (CommunicationProtocol)comProto;
  }
  Serial.printf("Com protocol: %d\r\n", (int)communicationProtocol);

  RadioCodecManager::registerCodec(RadioMode::FANET, &fanetCodec);
  RadioCodecManager::registerCodec(RadioMode::FALARM, &falarmCodec);

  if (radioProto <  (int8_t)RadioMode::FANET ||
      radioProto >= (int8_t)RadioMode::RADIO_MODES_NUMBER)
  {
      radioProto = (int8_t)RadioMode::FANET;
  }
  thisVehicle.radioMode = (RadioMode)radioProto;

  float frequency = 868.2;
  if (thisVehicle.radioMode == RadioMode::FALARM) {
//      frequency = 868.4;
      frequency = 868.2;
  }
  if(!radio.begin(thisVehicle.radioMode , frequency)) {
      Serial.println("Radio init failed!\n");
  }
  radio.printDeviceInfo();

  if (txpower < (int8_t)TxPower::TX_POWER_OFF ||
      txpower >= (int8_t)TxPower::TX_POWER_NUMBER)
  {
      txpower = (int8_t)TxPower::TX_POWER_OFF;
  }
  txPower = (TxPower)txpower;
  switch(txPower) {
      case TxPower::TX_POWER_OFF:
          break;
      case TxPower::TX_POWER_LOW:
          radio.setTxPower(3); // 3dbm is 2mW and should be enough for testing range to not influence the rest of the system and wifi
          Serial.println("TX Power: 3 dBm");
          break;
      case TxPower::TX_POWER_FULL:
          radio.setTxPower(13); // 13dbm is 20mW (25mW is the maximum allowed in the EU)
          Serial.println("TX Power: 13 dBm");
          break;
      default:
          break;
  }

  // set icao address
  thisVehicle.address =  Utils::getChipId() & 0xFFFFFFu;

  // at the momemnt this aircraft can only be UAV
  thisVehicle.aircraft_type = ADSB_EMITTER_TYPE_UAV;

  // track online
  thisVehicle.track_online = TRACK_THIS_VEHICLE_ONLINE;

  // AI citation:
  // FLARM Stealth is a configuration setting in FLARM collision avoidance systems that hides specific,
  // tactically relevant flight data (like climb rate) from neighboring aircraft displays to prevent
  // competitors from tracking, or "stalking," each other during glider competitions. It is designed
  // to be used in centralized competitions to stop others from exploiting performance data
  thisVehicle.stealth = FALARM_DO_STEALTH_THIS_VEHICLE;

  // use mavlink version 1
  if (mavlinkVersion == 1) {
      mavlink_status_t *status = mavlink_get_channel_status(MAVLINK_COMM_0);
      status->flags |= MAVLINK_STATUS_FLAG_OUT_MAVLINK1;
  }
  portal_init();
}

void loop()
{
  portal_loop();
  radio.loop();

  updateLed();

  if (communicationProtocol == CommunicationProtocol::COM_MAVLINK) {
    receiveMavLink();
  }
  else if (communicationProtocol == CommunicationProtocol::COM_MSP) {
    receiveMsp();
  }

  sendHeartbeat();

  checkIfCoordsAreValid();

  transmit();

  VehicleCache::loop(); // clean up vehicle cache

  RadioPacket pkt;
  while(radio.getPacket(pkt))
  {
      if (pkt.len == 0) continue;
      yield();
      sendMavlink(processPacket(pkt,thisVehicle.radioMode));
      radioStatistics.packetsReceived++;
  }

}

