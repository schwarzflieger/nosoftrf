#include <Arduino.h>
#include "epochtime.h"
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include "falarmcodec.h"
#include "radioqueue.h"
#include "radiomode_enum.h"
#include "utils.h"
#include "globals.h"


namespace {
// v6 keys
#define LEGACY_KEY1 { 0xe43276df, 0xdca83759, 0x9802b8ac, 0x4675a56b, \
                      0xfc78ea65, 0x804b90ea, 0xb76542cd, 0x329dfa32 }
#define LEGACY_KEY2 0x045d9f3b
#define LEGACY_KEY3 0x87b562f4

// v7 keys
#define LEGACY_KEY4 0x956F6C77
#define LEGACY_KEY5 { 0xA5F9B21C, 0xAB3F9D12, 0xC6F34E34, 0xD72FA378 }


// ----------------------------------------------------------
// SoftRF lon table
// ----------------------------------------------------------
static const uint16_t lon_div_table[77] = {
   53,53,54,54,55,55,56,56,57,57,58,58,59,59,60,60,
   61,61,62,62,63,63,64,64,65,65,67,68,70,71,73,74,
   76,77,79,80,82,83,85,86,88,89,91,94,98,101,105,
   108,112,115,119,122,126,129,137,144,152,159,167,
   174,190,205,221,236,252,267,299,330,362,425,489,
   552,616,679,743,806,806
};


#if 0
typedef enum ADSB_EMITTER_TYPE
{
   ADSB_EMITTER_TYPE_NO_INFO=0,
   ADSB_EMITTER_TYPE_LIGHT=1,
   ADSB_EMITTER_TYPE_SMALL=2,
   ADSB_EMITTER_TYPE_LARGE=3,
   ADSB_EMITTER_TYPE_HIGH_VORTEX_LARGE=4,
   ADSB_EMITTER_TYPE_HEAVY=5,
   ADSB_EMITTER_TYPE_HIGHLY_MANUV=6,
   ADSB_EMITTER_TYPE_ROTOCRAFT=7,
   ADSB_EMITTER_TYPE_UNASSIGNED=8,
   ADSB_EMITTER_TYPE_GLIDER=9,
   ADSB_EMITTER_TYPE_LIGHTER_AIR=10,
   ADSB_EMITTER_TYPE_PARACHUTE=11,
   ADSB_EMITTER_TYPE_ULTRA_LIGHT=12,
   ADSB_EMITTER_TYPE_UNASSIGNED2=13,
   ADSB_EMITTER_TYPE_UAV=14,
   ADSB_EMITTER_TYPE_SPACE=15,
   ADSB_EMITTER_TYPE_UNASSGINED3=16,
   ADSB_EMITTER_TYPE_EMERGENCY_SURFACE=17,
   ADSB_EMITTER_TYPE_SERVICE_SURFACE=18,
   ADSB_EMITTER_TYPE_POINT_OBSTACLE=19,
   ADSB_EMITTER_TYPE_ENUM_END=20,
} ADSB_EMITTER_TYPE;

enum
{
  AIRCRAFT_TYPE_UNKNOWN,
  AIRCRAFT_TYPE_GLIDER,
  AIRCRAFT_TYPE_TOWPLANE,
  AIRCRAFT_TYPE_HELICOPTER,
  AIRCRAFT_TYPE_PARACHUTE,
  AIRCRAFT_TYPE_DROPPLANE,
  AIRCRAFT_TYPE_HANGGLIDER,
  AIRCRAFT_TYPE_PARAGLIDER,
  AIRCRAFT_TYPE_POWERED,
  AIRCRAFT_TYPE_JET,
  AIRCRAFT_TYPE_UFO,
  AIRCRAFT_TYPE_BALLOON,
  AIRCRAFT_TYPE_ZEPPELIN,
  AIRCRAFT_TYPE_UAV,
  AIRCRAFT_TYPE_RESERVED,
  AIRCRAFT_TYPE_STATIC
};
#endif

static inline uint8_t aircraftTypeToMavlink(uint8_t at)
{
  static const uint8_t map[16] = {0,9,1,7,11,2,12,12,1,3,0,10,10,14,0,19};
  return map[(at < 16) ? at : 0];
}

static inline uint8_t mavlinkToAircraftType(uint8_t at)
{
  static const uint8_t map[20] = {0,8,8,8,8,8,8,3,0,1,11,7,6,0,13,0,0,15,15,15};
  return map[(at <= 19) ? at : 0];
}

static int32_t atan2_cdeg(int32_t y, int32_t x)
{
    if (x == 0 && y == 0)
        return 0;

    int32_t ay = (y < 0) ? -y : y;
    int32_t ax = (x < 0) ? -x : x;

    int32_t angle; // in cdeg

    if (ax >= ay)
        angle = (ay * 4500) / ax;      // 0..4500
    else
        angle = 9000 - (ax * 4500) / ay; // 4500..9000

    if (x >= 0 && y >= 0) return angle;
    if (x <  0 && y >= 0) return 18000 - angle;
    if (x <  0 && y <  0) return 18000 + angle;
    return 36000 - angle;
}

uint8_t parity_v6(uint32_t x) {
    uint8_t parity=0;
    while (x > 0) {
      if (x & 0x1) {
          parity++;
      }
      x >>= 1;
    }
    return (parity % 2);
}

/* http://pastebin.com/YK2f8bfm */
long obscure_v6(uint32_t key, uint32_t seed) {
    uint32_t m1 = seed * (key ^ (key >> 16));
    uint32_t m2 = (seed * (m1 ^ (m1 >> 16)));
    return m2 ^ (m2 >> 16);
}

static int descale(unsigned int value, unsigned int mbits, unsigned int ebits)
{
    unsigned int offset   = (1 << mbits);
    unsigned int signbit  = (offset << ebits);
    unsigned int negative = (value & signbit);

    value &= (signbit - 1);

    if (value >= offset) {
        unsigned int exp = value >> mbits;
        value &= (offset - 1);
        value += offset;
        value <<= exp;
        value -= offset;
    }

    return (negative ? -(int)value : value);
}

static unsigned int enscale(int value, unsigned int mbits, unsigned int ebits)
{
    unsigned int offset  = (1U << mbits);
    unsigned int signbit = (offset << ebits);

    unsigned int sign = 0;
    unsigned int v;

    if (value < 0) {
        sign = signbit;
        v = (unsigned int)(-value);
    } else {
        v = (unsigned int)value;
    }

    unsigned int exp = 0;

    // Normalize value into mantissa range
    if (v >= offset) {
        while (v >= (offset << 1) && exp < ((1U << ebits) - 1)) {
            v >>= 1;
            exp++;
        }
        v -= offset;
        v |= (exp << mbits);
    }

    return sign | v;
}

static const uint32_t table[12] = LEGACY_KEY1;
void make_v6_key(uint32_t key[4], uint32_t timestamp, uint32_t address) {
    int8_t i, ndx;
    for (i = 0; i < 4; i++) {
        ndx = ((timestamp >> 23) & 1) ? i+4 : i ;
        key[i] = obscure_v6(table[ndx] ^ ((timestamp >> 6) ^ address), LEGACY_KEY2) ^ LEGACY_KEY3;
    }
}

void make_v7_key(uint32_t key[4]) {
  uint8_t *bkeys;
  int p, q, x, y, z, sum;

  bkeys = (uint8_t *) &key[0];
  x = bkeys[15];
  sum = 0;
  q = 2;

  do {
    sum += Utils::XXTEA_DELTA;
    for (p=0; p<16; p++) {
      z = x & 0xFF;
      y = bkeys[(p+1) % 16];
      x = bkeys[p];
      x += ((((z >> 5) ^ (y << 2)) + ((y >> 3) ^ (z << 4))) ^ (sum ^ y));
      bkeys[p] = (uint8_t)x;
    }
  } while (--q > 0);
}



// ----------------------------------------------------------
// DeWhitening linear
// ----------------------------------------------------------
#if 0
static bool falarm_dewhiten(const uint8_t* in, size_t in_len,
                            uint8_t* out, size_t& out_len)
{
    if (in_len % 2 != 0) return false;

    out_len = in_len / 2;

    uint16_t lfsr = 0x01FF;

    for (size_t i = 0; i < out_len; i++) {

        uint8_t hi = in[2*i];
        uint8_t lo = in[2*i + 1];

        uint8_t byte = 0;

        for (int b = 0; b < 8; b++) {

            uint8_t pair =
                (((hi >> (7 - b)) & 1) << 1) |
                ((lo >> (7 - b)) & 1);

            uint8_t bit;

            if (pair == 0b01) {
                bit = 1;
            } else if (pair == 0b10) {
                bit = 0;
            } else {
                return false; // invalid Manchester
            }

            // whitening LFSR
            uint8_t wbit = ((lfsr >> 0) ^ (lfsr >> 5)) & 1;
            lfsr = (lfsr >> 1) | (wbit << 8);

            bit ^= wbit;

            byte |= (bit << (7 - b));
        }

        out[i] = byte;
    }

    return true;
}
#endif


// ----------------------------------------------------------
// DeWhitening (with table)
// Error nibbles in the table are ignored
// ----------------------------------------------------------
static bool falarm_dewhiten(const uint8_t* in, size_t in_len, uint8_t* out, size_t& out_len)
{
    return Utils::manchesterDecode(in, in_len, out, out_len);
}

static bool falarm_whiten(const uint8_t* in, size_t in_len, uint8_t* out, size_t& out_len)
{
    return Utils::manchesterEncode(in, in_len, out, out_len);
}

// ----------------------------------------------------------
// CRC16 (SoftRF compatible)
// ----------------------------------------------------------
static uint16_t update_crc_ccitt(uint16_t crc, uint8_t data)
{
    crc ^= (uint16_t)data << 8;

    for (int i = 0; i < 8; i++) {
        if (crc & 0x8000)
            crc = (crc << 1) ^ 0x1021;
        else
            crc <<= 1;
    }

    return crc;
}

static uint16_t falarm_calc_crc(const uint8_t* data)
{
    uint16_t crc = 0xFFFF;

    // FALARM CRC pre-init sequence
    crc = update_crc_ccitt(crc, 0x31);
    crc = update_crc_ccitt(crc, 0xFA);
    crc = update_crc_ccitt(crc, 0xB6);

    for (int i = 0; i < 24; i++) {
        crc = update_crc_ccitt(crc, data[i]);
    }

    return crc;
}
static bool falarm_check_crc(const uint8_t* data)
{
    uint16_t crc = falarm_calc_crc(data);
    return crc == ((data[24] << 8) | data[25]);
}

// ----------------------------------------------------------
// Crypto (TEA-like, 6 rounds)
// ----------------------------------------------------------
static void falarm_make_key(uint32_t addr, uint32_t key[4])
{
    key[0] = addr;
    key[1] = addr ^ 0xA5A5A5A5;
    key[2] = ~addr;
    key[3] = addr ^ 0xFFFFFFFF;
}

} // namespace


bool FalarmCodec::decode(const RadioPacket& rp, BasicVehicle& out)
{
    bool ret_code = false;
    out.valid = false;
    out.radioMode = RadioMode::FALARM;

#if 0
  Serial.printf("Falarm, len: %d\r\n", rp.len);
  Serial.printf("org: ");
  for (int i = 0; i < rp.len; i++) {
      Serial.printf("%02X", rp.data[i]);
  }
  Serial.println();
#endif

    if (rp.len < 52) {
        g_radioStatistics.invalidLengthPackets++;
        return false; // 52 is the falarm packet len: (24 + 2)*2
    }

    // 1. Dewhitening
    uint8_t buf[RADIO_MAX_PACKET_SIZE]; // output buffer for dewhitened payload+crc
    size_t out_len;

    if (!falarm_dewhiten(rp.data, rp.len, buf, out_len))
        return false;

#if 0
Serial.printf("dew: ");
for (int i = 0; i < out_len; i++) {
    Serial.printf("%02X", buf[i]);
}
Serial.println();
#endif

//    if (out_len != 26)
//        return false;

    // 2. CRC check
    if (!falarm_check_crc(buf)) {
        //Serial.printf("Falarm wrong CRC!\r\n");
        g_radioStatistics.invalidCrcPackets++;
        return false;
    }

    uint8_t ptype = buf[3] & 0x0F;

    if (ptype == 0) {
        //Serial.println("v6 decoding");
        ret_code = decode_v6(buf, out);
        g_radioStatistics.flPacketsV6++;
    }
    else if (ptype == 2) {
        //Serial.println("v7 decoding");
        ret_code = decode_v7(buf, out);
        g_radioStatistics.flPacketsV7++;
    }
    else {
        Serial.println("no decoding");
        g_radioStatistics.invalidPacketTypes++;
        ret_code = false;
    }

    out.rssi = rp.rssi;
    out.snr  = rp.snr;
    out.aircraft_type = aircraftTypeToMavlink(out.aircraft_type);

    out.valid = ret_code;

    if (out.valid) {
        // out.alt is in mm relative to the WGS84 ellipsoid, but we want it relative to mean sea level (MSL)
        out.alt -= Utils::lookupGeoidSeparation_e7(out.lat, out.lon) * 1000; // convert from m to mm
    }

#if 0
Serial.printf("adr: %x\r\n", out.address);
Serial.printf("adr_t: %d\r\n", out.address_type);
Serial.printf("alt: %d\r\n", out.alt);
Serial.printf("lat: %d\r\n", out.lat);
Serial.printf("lon: %d\r\n", out.lon);
Serial.printf("speed: %d\r\n", out.vel);
Serial.printf("head: %d\r\n", out.cog);
Serial.printf("airpltype: %d\r\n", out.aircraft_type);
Serial.printf("stealth: %d\r\n", out.stealth);
Serial.printf("track: %d\r\n", out.track_online);
Serial.printf("climb: %d\r\n", out.climb);
Serial.printf("valid: %d\r\n", out.valid);
#endif

    return ret_code;
}


//static constexpr int32_t SCALE = 52;

bool FalarmCodec::decode_v6(uint8_t* buf, BasicVehicle& out)
{
    uint32_t key[4];
    int ndx;
    uint8_t pkt_parity=0;
    uint32_t timestamp = EpochTime::now();

    out.address_type = (buf[3] >> 4) & 0x07;
    out.address = ((uint32_t)buf[0]) | ((uint32_t)buf[1] << 8) | ((uint32_t)buf[2] << 16);
    make_v6_key(key, timestamp, (out.address << 8) & 0xffffff);
    Utils::xxtea((uint32_t *) buf + 1, -5, key);

#if 0
    // we don't do parity check because v7 doesn't have it and
    // packets are protected with CRC anyway
    for (ndx = 0; ndx < 24; ndx++) {
        pkt_parity += parity_v6(*(((unsigned char *) buf) + ndx));
    }
    // parity bit is not used - (buf[5] >> 7) & 0x01;
    if (pkt_parity % 2) {
        return false;
    }
#endif
    uint32_t lat_alt = ((uint32_t)buf[8]) | ((uint32_t)buf[9] << 8) | ((uint32_t)buf[10] << 16) | ((uint32_t)buf[11] << 24);
    uint32_t lon_grp = ((uint32_t)buf[12])| ((uint32_t)buf[13] << 8)| ((uint32_t)buf[14] << 16) | ((uint32_t)buf[15] << 24);

    uint32_t altitude = (lat_alt >> 19) & 0x1FFF;  // 13 bits
    out.alt = altitude * 1000;                // convert meters to mm

    uint32_t latitude = lat_alt & 0x7FFFF;   // 19 bits mask
    uint32_t longitude = lon_grp & 0xFFFFF;

    int32_t round_lat = (int32_t) (g_thisVehicle.lat >> 7);
    int32_t lat = (latitude - round_lat) % (uint32_t) 0x080000;
    if (lat >= 0x040000) lat -= 0x080000;
    out.lat = ((lat + round_lat) << 7) /* + 0x40 */;

    int32_t round_lon = (int32_t) (g_thisVehicle.lon >> 7);
    int32_t lon = (longitude - round_lon) % (uint32_t) 0x100000;
    if (lon >= 0x080000) lon -= 0x100000;
    out.lon = ((lon + round_lon) << 7) /* + 0x40 */;

    // speed calculation
    uint8_t smult = (buf[15] >> 6) & 0x03;

    int32_t ns = ((int8_t)buf[16] + (int8_t)buf[17] + (int8_t)buf[18] + (int8_t)buf[19]) / 4;
    int32_t ew = ((int8_t)buf[20] + (int8_t)buf[21] + (int8_t)buf[22] + (int8_t)buf[23]) / 4;

    uint32_t mag2 = (uint32_t)(ns * ns + ew * ew);
    uint32_t speed4 = Utils::isqrt64(mag2) << smult;

    // #define _GPS_MPS_PER_KNOT 0.51444444
    // speed in m/s = speed4/(4*0.51444444) = (speed4 * 900) / 1852
    out.vel = (speed4 * 900) / 1852;
    out.vel *= 100; // to cm/s

    // direction calculation
    if (speed4>0) {
        //Serial.printf("ns=%ld ew=%ld atan2_cdeg=%ld smult=%d\r\n", ns, ew, atan2_cdeg(ns, ew), smult);
#if 0
        // floating point calculation for comparison with the integers only version below
        float ref_deg = atan2f((float)ns, (float)ew) * 180.0f / 3.14159265f;
        float ref_course = (ref_deg <= 90.0f ? 90.0f - ref_deg
                                            : 450.0f - ref_deg);

        if (ref_course < 0) ref_course += 360.0f;
        uint16_t cdeg = (uint16_t)(ref_course * 100.0f);
#endif
        int32_t cdeg = 9000 - atan2_cdeg(ns, ew);

        if (cdeg < 0)
            cdeg += 36000;
        else if (cdeg >= 36000)
            cdeg -= 36000;

        out.cog = (uint16_t)cdeg;
    }
    else {
        out.cog = UINT16_MAX; // unknown course
    }

    uint32_t w =   (uint32_t)buf[4] |
                   (uint32_t)buf[5] << 8 |
                   (uint32_t)buf[6] << 16 |
                   (uint32_t)buf[7] << 24;

    out.aircraft_type = (w >> 27) & 0x0F;

    // flags
    out.stealth      = (w >> 12) & 0x01;
    out.track_online = (((w >> 13) & 0x01) == 0);

    // vertical speed (signed 10-bit)
    int16_t vs = (int16_t)(w & 0x03FF);
    if (vs & 0x0200) vs |= 0xFC00;
    out.climb = vs << smult;

    return true;
}

bool FalarmCodec::decode_v7(uint8_t* buf, BasicVehicle& out)
{
    const uint32_t xxtea_key[4] = LEGACY_KEY5;
    uint32_t key_v7[4];

    uint32_t *wpkt     = (uint32_t *)buf;
    uint32_t timestamp = (uint32_t) EpochTime::now();

    Utils::xxtea(&wpkt[2], -4, xxtea_key);

    key_v7[0]          = wpkt[0];
    key_v7[1]          = wpkt[1];
    key_v7[2]          = timestamp >> 4;
    key_v7[3]          = LEGACY_KEY4;

    make_v7_key(key_v7);

    wpkt[2] ^= key_v7[0];
    wpkt[3] ^= key_v7[1];
    wpkt[4] ^= key_v7[2];
    wpkt[5] ^= key_v7[3];

    out.address = ((uint32_t)buf[0]) | ((uint32_t)buf[1] << 8) | ((uint32_t)buf[2] << 16);
    out.address_type = (buf[3] >> 4) & 0x07;

    // --- stealth & no_track ---
    out.stealth  = (bool)((buf[6] >> 6) & 0x01);
    out.track_online = (((buf[6] >> 7) & 0x01) == 0);

    // --- aircraft_type ---
    uint8_t aircraft_type = 0;
    aircraft_type |= (buf[8] >> 6);
    aircraft_type |= ((buf[9] & 0x03) << 2);
    out.aircraft_type = aircraft_type;

    // altitude
    // starts at bit 75 and 13 bit long
    int32_t alt = (buf[9] >> 3) | (buf[10] << 5);
    alt = descale(alt, 12, 1) - 1000 ; /* relative to WGS84 ellipsoid */
    out.alt = alt * 1000; // in mm
    // fop->altitude      = (float) alt - geo_separ;

    // latitude and longitude
    uint32_t lat = 0;
    lat |= buf[11];                    // bits 0–7
    lat |= ((uint32_t)buf[12] << 8);   // bits 8–15
    lat |= ((uint32_t)(buf[13] & 0x0F) << 16); // bits 16–19

    // LON
    uint32_t lon = 0;
    lon |= (buf[13] >> 4);
    lon |= ((uint32_t)buf[14] << 4);
    lon |= ((uint32_t)buf[15] << 12);

    int32_t ref_lat      = g_thisVehicle.lat;
    int32_t ref_lon      = g_thisVehicle.lon;
    //    float geo_separ    = thisVehicle->geoid_separation;

    int32_t round_lat  = ref_lat / 52;
    int32_t lat_tmp    = (lat - round_lat) & 0xFFFFF;
    if (lat_tmp & 0x80000) lat_tmp -= 0x100000;
    out.lat            = ((lat_tmp + round_lat) * 52);

    int ilat = abs(out.lat) / 10000000;   // assuming 1e7 scaling
    if (ilat > 89) ilat = 89;

    int32_t lon_div = (ilat < 14) ? 52 : lon_div_table[ilat - 14];

    int32_t round_lon  = ref_lon / lon_div;
    int32_t lon_tmp    = (lon - round_lon) & 0xFFFFF;
    if (lon_tmp & 0x80000) lon_tmp -= 0x100000;
    out.lon            = ((lon_tmp + round_lon) * lon_div);


    // horizontal speed calculation
    uint32_t hs = 0;
    // bits 0–6 from buf[17] (after 1 bit of turn)
    hs |= (buf[17] >> 1);              // 7 bits
    // bits 7–9 from buf[18]
    hs |= ((uint32_t)(buf[18] & 0x07) << 7);

    uint32_t speed10   = (uint32_t) descale(hs, 8, 2); // m/s*10
    //out.vel            = speed10 / (10 * _GPS_MPS_PER_KNOT); // = speed10/(10*0.51444444) = (speed10 * 100) / 514.44444 = (speed10 * 19438) / 100000
    //out.vel            = (speed10 * 19438) / 1000; // in cm/s
    //out.vel = ((uint32_t)speed10 * 19438 + 500) / 1000;  // cm/s
    out.vel            = speed10 * 10;  // in cm/s

    // vertical speed calculation
    int32_t vs = 0;
    // bits 0–4 from buf[18]
    vs |= ((buf[18] >> 3) & 0x1F);
    // bits 5–8 from buf[19]
    vs |= ((int32_t)(buf[19] & 0x0F) << 5);
    // sign extend (9-bit signed)
    if (vs & 0x100) vs -= 0x200;

    int32_t vs10       = (int32_t) descale(vs, 6, 2);
    //out.climb          = ((float) vs10) * (_GPS_FEET_PER_METER * 6.0); // _GPS_FEET_PER_METER 3.2808399
    out.climb          = ((int32_t)vs10 * 196850 + (vs10 >= 0 ? 5000 : -5000)) / 10000;

    // course calculation
    uint32_t course = 0;
    // bits 0–3 from buf[19]
    course |= (buf[19] >> 4);
    // bits 4–9 from buf[20]
    course |= ((uint32_t)(buf[20] & 0x3F) << 4);
    out.cog            = course * 100 / 2; // in centidegree

    return true;
}

bool FalarmCodec::encode(const BasicVehicle& in, RadioPacket& out)
{
    // v7 encoding, as v6 is not used by any FALARM device
    // in the field and v7 is more compact and efficient
    uint8_t buf[RADIO_MAX_PACKET_SIZE] = {0u};

    // --- address ---
    buf[0] = in.address & 0xFF;
    buf[1] = (in.address >> 8) & 0xFF;
    buf[2] = (in.address >> 16) & 0xFF;

    // --- type + addr_type ---
    uint8_t type = 2; // v7 protocol
    buf[3] = ((type & 0x0F) << 0) | ((in.address_type & 0x07) << 4);

    // --- stealth & tracking ---
    buf[6] |= (in.stealth ? 1 : 0) << 6;
    buf[6] |= (in.track_online ? 0 : 1) << 7; // inverting the track_online flag to match the no_track bit in the packet

    // --- aircraft_type ---
    buf[8] |= (mavlinkToAircraftType(in.aircraft_type) & 0x03) << 6;
    buf[9] |= (mavlinkToAircraftType(in.aircraft_type) >> 2) & 0x03;

    // --- altitude ---
    // first convert MSL altitude to WGS84 ellipsoid altitude, then convert from mm to m and add 1000 m offset
    int32_t alt = in.alt + Utils::lookupGeoidSeparation_e7(in.lat, in.lon) * 1000; // convert from MSL to WGS84 ellipsoid altitude
    alt = (alt / 1000) + 1000;
    uint32_t enc_alt = enscale(alt, 12, 1);

    buf[9] |= (enc_alt & 0x1F) << 3;
    buf[10] = (enc_alt >> 5) & 0xFF;

    // --- latitude ---
    int32_t lat_tmp = (in.lat / 52) + ((in.lat & 0x40) ? (in.lat < 0 ? -1 : 1) : 0);
    lat_tmp = (lat_tmp + (1 << 20)) & 0xFFFFF;

    buf[11] = lat_tmp & 0xFF;
    buf[12] = (lat_tmp >> 8) & 0xFF;
    buf[13] |= (lat_tmp >> 16) & 0x0F;

    // --- longitude ---
    int ilat = (int)(llabs(in.lat) / 10000000);
    if (ilat > 89) ilat = 89;

    int32_t lon_div = (ilat < 14) ? 52 : lon_div_table[ilat - 14];

    int32_t lon_tmp = in.lon / lon_div;
    lon_tmp &= 0xFFFFF;

    buf[13] |= (lon_tmp & 0x0F) << 4;
    buf[14] = (lon_tmp >> 4) & 0xFF;
    buf[15] = (lon_tmp >> 12) & 0xFF;

    // --- horizontal speed ---
    uint32_t speed10 = in.vel / 10;
    uint32_t hs = enscale(speed10, 8, 2);

    buf[17] |= (hs & 0x7F) << 1;
    buf[18] |= (hs >> 7) & 0x07;

    // --- vertical speed ---
    int32_t vs10 = (in.climb * 10000) / 196850;
    uint32_t vs = enscale(vs10, 6, 2) & 0x1FF;

    buf[18] |= (vs & 0x1F) << 3;
    buf[19] |= (vs >> 5) & 0x0F;

    // --- course ---
    uint32_t course = (in.cog * 2) / 100;

    buf[19] |= (course & 0x0F) << 4;
    buf[20] |= (course >> 4) & 0x3F;

    // --- airborn ---
    uint8_t airborne = (in.vel > 100) ? 2 : 1; // if speed is greater then 1 m/s then it's moving, stationary otherwise
    buf[21] |= (airborne & 0x03);              // airborne (2 bits)

    buf[21] |= (0x1d & 0x3F) << 2;             // hp (6 bits = 2.9 m fixed?)
    buf[22] |= (0x11 & 0x1F);                  // vp (5 bits = 4.25 m fixed?)

    // encoding
    const uint32_t xxtea_key[4] = LEGACY_KEY5;
    uint32_t key_v7[4];
    uint32_t *wpkt     = (uint32_t *)buf;
    uint32_t timestamp = (uint32_t) EpochTime::now();

    key_v7[0]          = wpkt[0];
    key_v7[1]          = wpkt[1];
    key_v7[2]          = timestamp >> 4;
    key_v7[3]          = LEGACY_KEY4;

    make_v7_key(key_v7);

    wpkt[2] ^= key_v7[0];
    wpkt[3] ^= key_v7[1];
    wpkt[4] ^= key_v7[2];
    wpkt[5] ^= key_v7[3];

    Utils::xxtea(&wpkt[2], 4, xxtea_key);

    uint16_t crc = falarm_calc_crc(buf);
    buf[24] = (crc >> 8) & 0xFF;
    buf[25] = crc & 0xFF;

    return falarm_whiten(buf, 26, out.data, out.len);
}

const char* FalarmCodec::getAddressPrefix() const
{
    return "FL";
}


#if 0
typedef struct {
    /********************/
    unsigned int addr:24;
    unsigned int type:4;
    unsigned int addr_type:3;
    unsigned int _unk1:1;
    /********************/
    int vs:10;
    unsigned int _unk2:2;
    unsigned int airborne:1;
    unsigned int stealth:1;
    unsigned int no_track:1;
    unsigned int parity:1;
    unsigned int gps:12;
    unsigned int aircraft_type:4;
    /********************/
    unsigned int lat:19;
    unsigned int alt:13;
    /********************/
    unsigned int lon:20;
    unsigned int _unk3:10;
    unsigned int smult:2;
    /********************/
    int8_t ns[4];
    int8_t ew[4];
    /********************/
} __attribute__((packed)) legacy_v6_packet_t;

/*
 * Volunteer contributors are welcome:
 * https://pastebin.com/YB1ppAbt
 */

typedef struct {
    /********************/
    unsigned int addr:24;
    unsigned int type:4;     /* 2 new protocol, 0 old protocol, 1 other messages */
    unsigned int addr_type:3;
    unsigned int _unk1:1;
    /********************/
    unsigned int _unk2:22;   /* always 0 ? */
    unsigned int stealth:1;
    unsigned int no_track:1;
    unsigned int _unk3:2;    /* always 1 ? */
    unsigned int _unk4:2;    /* always 0 ? */
    unsigned int _unk5:2;    /* always 1 ? */
    unsigned int _unk6:2;    /* always 0 ? */
    /********************/
    unsigned int _unk7:2;    /* always 0 ? */
    unsigned int tstamp:4;   /* the LS 4 bits of timestamp (unix epoch) */
    unsigned int aircraft_type:4;
    unsigned int _unk8:1;    /* always 0 ? */
    unsigned int alt:13;     /* meters + 1000, enscaled(12,1) */

    unsigned int lat:20;     /* rounded and with MS bits removed */
    unsigned int lon:20;     /* rounded and with MS bits removed */
    int          turn:9;     /* degs/sec times 20, enscaled(6,2) */
    unsigned int hs:10;      /* m/s times 10, enscaled(8,2) */
    int          vs:9;       /* m/s times 10, enscaled(6,2) */
    unsigned int course:10;  /* degrees (0-360) times 2 */
    unsigned int airborne:2; /* 1 when stationary, 2 when moving, 3 when circling */

    unsigned int hp:6;       /* meters times 10, enscaled(3,3) */
    unsigned int vp:5;       /* meters times  4, enscaled(2,3) */
    unsigned int _unk9:5;
    unsigned int _unk10:8;   /* always 0 ? */
    /********************/
} __attribute__((packed)) legacy_v7_packet_t;
#endif

