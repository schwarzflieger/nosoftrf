#include "fanetcodec.h"
#include "utils.h"

namespace {

// =========================================================
// FIXED-POINT CONSTANTS (degE7)
// lat: raw / 93206 * 1e7
// =========================================================
static constexpr int64_t LAT_E7_NUM = 10000000LL;
static constexpr int64_t LAT_E7_DEN = 93206LL;

static constexpr int64_t LON_E7_NUM = 10000000LL;
static constexpr int64_t LON_E7_DEN = 46603LL;


static inline int32_t read24(const uint8_t* p)
{
    int32_t v =
        (int32_t)p[0] |
        ((int32_t)p[1] << 8) |
        ((int32_t)p[2] << 16);

    return (v << 8) >> 8;
}

static inline void write24(uint8_t* p, int32_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
    p[2] = (uint8_t)((v >> 16) & 0xFF);
}

static inline bool validate(const BasicVehicle& p) {
    // =========================================================
    // VALIDATION (INTEGER ONLY)
    // =========================================================
    if (p.lat < -900000000 || p.lat > 900000000) return false;
    if (p.lon < -1800000000 || p.lon > 1800000000) return false;
    if (p.alt > 20000000) return false;
    return true;
}

#if 0
typedef enum ADSB_EMITTER_TYPE
{
   ADSB_EMITTER_TYPE_NO_INFO=0, /*  | */
   ADSB_EMITTER_TYPE_LIGHT=1, /*  | */
   ADSB_EMITTER_TYPE_SMALL=2, /*  | */
   ADSB_EMITTER_TYPE_LARGE=3, /*  | */
   ADSB_EMITTER_TYPE_HIGH_VORTEX_LARGE=4, /*  | */
   ADSB_EMITTER_TYPE_HEAVY=5, /*  | */
   ADSB_EMITTER_TYPE_HIGHLY_MANUV=6, /*  | */
   ADSB_EMITTER_TYPE_ROTOCRAFT=7, /*  | */
   ADSB_EMITTER_TYPE_UNASSIGNED=8, /*  | */
   ADSB_EMITTER_TYPE_GLIDER=9, /*  | */
   ADSB_EMITTER_TYPE_LIGHTER_AIR=10, /*  | */
   ADSB_EMITTER_TYPE_PARACHUTE=11, /*  | */
   ADSB_EMITTER_TYPE_ULTRA_LIGHT=12, /*  | */
   ADSB_EMITTER_TYPE_UNASSIGNED2=13, /*  | */
   ADSB_EMITTER_TYPE_UAV=14, /*  | */
   ADSB_EMITTER_TYPE_SPACE=15, /*  | */
   ADSB_EMITTER_TYPE_UNASSGINED3=16, /*  | */
   ADSB_EMITTER_TYPE_EMERGENCY_SURFACE=17, /*  | */
   ADSB_EMITTER_TYPE_SERVICE_SURFACE=18, /*  | */
   ADSB_EMITTER_TYPE_POINT_OBSTACLE=19, /*  | */
   ADSB_EMITTER_TYPE_ENUM_END=20, /*  | */
} ADSB_EMITTER_TYPE;

FANET aircraft types:
0: Other
1: Paraglider
2: Hangglider
3: Balloon
4: Glider
5: Powered Aircraft
6: Helicopter
7: UAV
#endif

static inline uint8_t aircraftTypeToMavlink(uint8_t at)
{
  static const uint8_t map[8] = {0,11,12,10,9,2,7,14};
  return map[(at <= 7) ? at : 0];
}

static inline uint8_t mavlinkToAircraftType(uint8_t at)
{
  static const uint8_t map[20] = {0,5,5,5,5,5,5,6,0,4,3,1,2,0,7,0,0,0,0,0};
  return map[(at <= 19) ? at : 0];
}

} // namespace

bool FanetCodec::decode(const RadioPacket& rp, BasicVehicle& out)
{
    const uint8_t* d = rp.data;

#if 0
  Serial.printf("Fanet, len: %d\n\n", rp.len);
  Serial.printf("dec: ");
  for (int i = 0; i < rp.len; i++) {
      Serial.printf("%02X", rp.data[i]);
  }
  Serial.println();
#endif

    out.valid = false;

    // packet length is 15 minimum and 17 maximum if optional fields are used
    // provided that ext_header is not set
    if (!d || rp.len < 15 || rp.len > 17) {
        radioStatistics.invalidLengthPackets++;
        return false;
    }

    out.radioMode = RadioMode::FANET;

    // =========================================================
    // HEADER
    // =========================================================
    uint8_t h = d[0];

    out.header_type = h & 0x3F;
    out.forward     = (h >> 6) & 0x01;
    out.ext_header  = (h >> 7) & 0x01;

    if (out.ext_header != 0 || out.header_type != 1 )
    {  /* Only Tracking packets are interpreted */
      radioStatistics.invalidPacketTypes++;
      return false;
    }

    out.signature   = false;
    out.geoForward  = false;

    // vendor is in d[1];
    out.address = (uint16_t)d[2] | ((uint16_t)d[3] << 8);

    /* ignore this device own (relayed) packets */
    if (d[1]  == NO_SOFTRF_FANET_VENDOR_ID &&
        out.address == (Utils::getChipId() & 0xFFFF) ) {
      return false;
    }

    out.address |= ((uint16_t)d[1] << 16);

    // =========================================================
    // POSITION → degE7 (NO FLOATS)
    // =========================================================
    int32_t lat_raw = read24(d + 4);
    int32_t lon_raw = read24(d + 7);

    out.lat  = (int32_t)((int64_t)lat_raw * LAT_E7_NUM / LAT_E7_DEN);
    out.lon = (int32_t)((int64_t)lon_raw * LON_E7_NUM / LON_E7_DEN);

    // =========================================================
    // ALTITUDE → mm
    // =========================================================
    uint8_t alt_lsb = d[10];
    uint8_t alt_f   = d[11];

    uint16_t alt_raw = ((alt_f & 0x07) << 8) | alt_lsb;
    bool alt_scale   = alt_f & 0x08;

    uint32_t alt_m = alt_scale ? (alt_raw << 2) : alt_raw;
    out.alt = alt_m * 1000;

    // =========================================================
    // Aircraft type & track online
    // =========================================================
    uint8_t aircraft_type = (alt_f & 0x70) >> 4;
    out.aircraft_type = aircraftTypeToMavlink(aircraft_type);

    out.track_online = ((alt_f & 0x80) > 0u);

    // =========================================================
    // SPEED → cm/s
    // =========================================================
    uint8_t s = d[12];
    uint32_t speed_raw = s & 0x7F;  // 0..127
    uint32_t speed_factor = (s & 0x80) ? 5 : 1;

    // ----------------------------------------------------
    // COMBINED FORM:
    // speed = raw * 0.5 km/h * factor
    //        = raw * factor / 2 km/h
    //        then km/h → cm/s = *100000/3600
    //
    // so:
    // speed_cm_s = raw * factor * 100000 / (2 * 3600)
    //            = raw * factor * 100000 / 7200
    // ----------------------------------------------------
    out.vel = (speed_raw * speed_factor * 1000 + 36) / 72; // +36 for rounding

    // =========================================================
    // CLIMB → cm/s
    // =========================================================
    uint8_t c = d[13];

    int32_t climb_raw = (c & 0x7F);
    climb_raw = (climb_raw ^ 0x40) - 0x40;

    int32_t climb_ds = climb_raw; // deci m/s (0.1 m/s units)

    if (c & 0x80) climb_ds *= 5;

    out.climb = (int16_t)(climb_ds * 10); // cm/s

    // =========================================================
    // HEADING → cdeg
    // =========================================================
    out.cog = (uint16_t)((d[14] * 36000U + 128) >> 8); // +128 for rounding

    // =========================================================
    // TURN RATE → deg/s * 10
    // =========================================================
    if (rp.len == 16) {
      uint8_t t = d[15];

      int32_t turn_raw = (t & 0x7F);
      turn_raw = (turn_raw ^ 0x40) - 0x40;

      int32_t turn = turn_raw;

      if (t & 0x80) turn *= 4;

      out.turn_rate = (int16_t)(turn * 10);
    }
    out.valid = validate(out);

#if 0
Serial.printf("adr: %x\n", out.address);
Serial.printf("alt: %d\n", out.alt);
Serial.printf("lat: %d\n", out.lat);
Serial.printf("lon: %d\n", out.lon);
Serial.printf("speed: %d\n", out.vel);
Serial.printf("head: %d\n", out.cog);
Serial.printf("airpltype: %d\n", out.aircraft_type);
Serial.printf("track: %d\n", out.track_online);
Serial.printf("climb: %d\n", out.climb);
#endif

    return true;
}

bool FanetCodec::encode(const BasicVehicle& in, RadioPacket& rp)
{
    if (!in.valid)
        return false;

    uint8_t* d = rp.data;

    // minimum size
    rp.len = 15; // optional 2 bytes (turn rate, QNE offset) aren't sent

    // =========================================================
    // HEADER
    // =========================================================
    uint8_t header_type = 1; // tracking
    uint8_t ext_header = 0;
    uint8_t forward = FANET_ENABLE_PACKET_FORWARDING; // softrf has it on

    d[0] = (header_type & 0x3F) |
           ((forward & 0x01) << 6) |
           ((ext_header & 0x01) << 7);

//    d[1] = (uint8_t)(in.address >> 16);
//    if (d[1] == 0) d[1] = NO_SOFTRF_FANET_VENDOR_ID;
    d[1] = NO_SOFTRF_FANET_VENDOR_ID;

    uint32_t address_lower = in.address & 0xFFFF;
    if (address_lower==0u) {
      address_lower = Utils::getChipId() & 0xFFFF;
    }
    d[2] = (uint8_t)(address_lower & 0xFF);
    d[3] = (uint8_t)(address_lower >> 8);

    // =========================================================
    // POSITION → raw24
    // =========================================================
    int32_t lat_raw =
        (int32_t)(((int64_t)in.lat * LAT_E7_DEN + (LAT_E7_NUM >> 1))/ LAT_E7_NUM); // + (LAT_E7_NUM >> 2) for rounding

    int32_t lon_raw =
        (int32_t)(((int64_t)in.lon * LON_E7_DEN + (LON_E7_NUM >> 1)) / LON_E7_NUM); // + (LON_E7_NUM >> 2) for rounding

    write24(d + 4, lat_raw);
    write24(d + 7, lon_raw);

    // =========================================================
    // ALTITUDE → 11-bit + scale
    // =========================================================
    uint32_t alt_m = in.alt / 1000;

    uint16_t alt_raw;
    uint8_t scale = 0;

    if (alt_m > 2047) {
        alt_raw = (uint16_t)(alt_m >> 2);
        if (alt_raw > 2047) alt_raw = 2047; // clamp
        scale = 1;
    } else {
        alt_raw = (uint16_t)alt_m;
        scale = 0;
    }

    d[10] = alt_raw & 0xFF;
    d[11] = ((alt_raw >> 8) & 0x07) | (scale << 3);

    // aircraft type
    d[11] |= (mavlinkToAircraftType(in.aircraft_type) & 0x07) << 4;

    // track online
    d[11] |= (in.track_online & 0x01) << 7;

    // =========================================================
    // SPEED → 7-bit unsigned + factor
    // =========================================================
    uint8_t speed_scale = 0;
    uint32_t raw = (in.vel * 72) / 1000;

    if (raw > 127) {
        raw /= 5;
        speed_scale = 1u;
    }

    // clamp to valid range
    if (raw > 127) raw = 127;

    uint8_t s = (uint8_t)(raw & 0x7F);
    s |= (speed_scale << 7);
    d[12] = s;

    // =========================================================
    // CLIMB → 7-bit signed + scale
    // =========================================================
    int32_t climb_ds = (in.climb + 5)/ 10; // +5 for rounding

    uint8_t climb_scale = 0;

    if (climb_ds < -64 || climb_ds > 63) {
        climb_ds /= 5;
        if (climb_ds < -64) climb_ds = -64;
        if (climb_ds > 63) climb_ds = 63;
        climb_scale = 1;
    }

    uint8_t c = (uint8_t)(climb_ds & 0x7F);
    c |= (climb_scale << 7);
    d[13] = c;

    // =========================================================
    // HEADING
    // =========================================================
    uint16_t h = in.cog; // cdeg

    uint8_t heading_byte = (uint8_t)((h * 256 + 18000) / 36000); // +18000 for rounding
    d[14] = heading_byte;

    // =========================================================
    // TURN RATE (optional byte that isn't used by paragliders)
    // =========================================================
#if 0
    int32_t turn = in.turn_rate / 10;

    uint8_t turn_scale = 0;

    if (turn < -64 || turn > 63) {
        turn /= 4;
        if (turn < -64) turn = -64;
        if (turn > 63)  turn = 63;
        turn_scale = 1;
    }

    uint8_t t = (uint8_t)(turn & 0x7F);
    t |= (turn_scale << 7);
    d[15] = t;
    rp.len += 1;
#endif
    return true;
}

uint32_t FanetCodec::getMinumimTxDelay()
{
  return 2500;
}

uint32_t FanetCodec::getMaximumTxDelay()
{
  return 3500;
}

#if 0
typedef struct {
  unsigned int type           :6;
  unsigned int forward        :1;
  unsigned int ext_header     :1;

  unsigned int vendor         :8;
  unsigned int address        :16;

#if defined(FANET_DEPRECATED)
  unsigned int latitude       :16;
  unsigned int longitude      :16;
#else
  unsigned int latitude       :24;
  unsigned int longitude      :24;
#endif

  /* units are degrees, seconds, and meter */
  unsigned int altitude_lsb   :8; /* FANET+ reported alt. comes from ext. source */
  unsigned int altitude_msb   :3; /* I assume that it is geo (GNSS) altitude */
  unsigned int altitude_scale :1;
  unsigned int aircraft_type  :3;
  unsigned int track_online   :1;

  unsigned int speed          :7;
  unsigned int speed_scale    :1;

  unsigned int climb          :7;
  unsigned int climb_scale    :1;

  unsigned int heading        :8;

  unsigned int turn_rate      :7;
  unsigned int turn_scale     :1;

#if defined(FANET_NEXT)
  unsigned int qne_offset     :7;
  unsigned int qne_scale      :1;
#endif
} __attribute__((packed)) fanet_packet_t;
#endif
