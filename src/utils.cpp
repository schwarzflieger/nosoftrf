#include <Arduino.h>
#include <stdint.h>
#include "epochtime.h"
#include "utils.h"
#include "Geoid/egm96s.h"

namespace
{

#define DEG_TO_M_X1000 111319000LL  // mm per degree (approx scaled)

#define DEG_E7         10000000LL
#define HALF_CELL_E7   10000000LL
#define CELL_E7        20000000LL // (2 * DEG_E7)

// ----------------------------------------------------------
// Lookup table for quick Manchester decoding
// Lower nibble has the data bits and the upper nibble the error pattern
// ----------------------------------------------------------
const uint8_t ManchesterDecodeLut[0x100] = {
  0xF0, 0xE1, 0xE0, 0xF1, 0xD2, 0xC3, 0xC2, 0xD3, 0xD0, 0xC1, 0xC0, 0xD1, 0xF2, 0xE3, 0xE2, 0xF3,
  0xB4, 0xA5, 0xA4, 0xB5, 0x96, 0x87, 0x86, 0x97, 0x94, 0x85, 0x84, 0x95, 0xB6, 0xA7, 0xA6, 0xB7,
  0xB0, 0xA1, 0xA0, 0xB1, 0x92, 0x83, 0x82, 0x93, 0x90, 0x81, 0x80, 0x91, 0xB2, 0xA3, 0xA2, 0xB3,
  0xF4, 0xE5, 0xE4, 0xF5, 0xD6, 0xC7, 0xC6, 0xD7, 0xD4, 0xC5, 0xC4, 0xD5, 0xF6, 0xE7, 0xE6, 0xF7,
  0x78, 0x69, 0x68, 0x79, 0x5A, 0x4B, 0x4A, 0x5B, 0x58, 0x49, 0x48, 0x59, 0x7A, 0x6B, 0x6A, 0x7B,
  0x3C, 0x2D, 0x2C, 0x3D, 0x1E, 0x0F, 0x0E, 0x1F, 0x1C, 0x0D, 0x0C, 0x1D, 0x3E, 0x2F, 0x2E, 0x3F,
  0x38, 0x29, 0x28, 0x39, 0x1A, 0x0B, 0x0A, 0x1B, 0x18, 0x09, 0x08, 0x19, 0x3A, 0x2B, 0x2A, 0x3B,
  0x7C, 0x6D, 0x6C, 0x7D, 0x5E, 0x4F, 0x4E, 0x5F, 0x5C, 0x4D, 0x4C, 0x5D, 0x7E, 0x6F, 0x6E, 0x7F,
  0x70, 0x61, 0x60, 0x71, 0x52, 0x43, 0x42, 0x53, 0x50, 0x41, 0x40, 0x51, 0x72, 0x63, 0x62, 0x73,
  0x34, 0x25, 0x24, 0x35, 0x16, 0x07, 0x06, 0x17, 0x14, 0x05, 0x04, 0x15, 0x36, 0x27, 0x26, 0x37,
  0x30, 0x21, 0x20, 0x31, 0x12, 0x03, 0x02, 0x13, 0x10, 0x01, 0x00, 0x11, 0x32, 0x23, 0x22, 0x33,
  0x74, 0x65, 0x64, 0x75, 0x56, 0x47, 0x46, 0x57, 0x54, 0x45, 0x44, 0x55, 0x76, 0x67, 0x66, 0x77,
  0xF8, 0xE9, 0xE8, 0xF9, 0xDA, 0xCB, 0xCA, 0xDB, 0xD8, 0xC9, 0xC8, 0xD9, 0xFA, 0xEB, 0xEA, 0xFB,
  0xBC, 0xAD, 0xAC, 0xBD, 0x9E, 0x8F, 0x8E, 0x9F, 0x9C, 0x8D, 0x8C, 0x9D, 0xBE, 0xAF, 0xAE, 0xBF,
  0xB8, 0xA9, 0xA8, 0xB9, 0x9A, 0x8B, 0x8A, 0x9B, 0x98, 0x89, 0x88, 0x99, 0xBA, 0xAB, 0xAA, 0xBB,
  0xFC, 0xED, 0xEC, 0xFD, 0xDE, 0xCF, 0xCE, 0xDF, 0xDC, 0xCD, 0xCC, 0xDD, 0xFE, 0xEF, 0xEE, 0xFF
} ;

const uint8_t ManchesterEncodeLut[0x10] =  // lookup table for 4-bit nibbles for quick Manchester encoding
{
   0xAA, // hex: 0, bin: 0000, manch: 10101010
   0xA9, // hex: 1, bin: 0001, manch: 10101001
   0xA6, // hex: 2, bin: 0010, manch: 10100110
   0xA5, // hex: 3, bin: 0011, manch: 10100101
   0x9A, // hex: 4, bin: 0100, manch: 10011010
   0x99, // hex: 5, bin: 0101, manch: 10011001
   0x96, // hex: 6, bin: 0110, manch: 10010110
   0x95, // hex: 7, bin: 0111, manch: 10010101
   0x6A, // hex: 8, bin: 1000, manch: 01101010
   0x69, // hex: 9, bin: 1001, manch: 01101001
   0x66, // hex: A, bin: 1010, manch: 01100110
   0x65, // hex: B, bin: 1011, manch: 01100101
   0x5A, // hex: C, bin: 1100, manch: 01011010
   0x59, // hex: D, bin: 1101, manch: 01011001
   0x56, // hex: E, bin: 1110, manch: 01010110
   0x55  // hex: F, bin: 1111, manch: 01010101
};

static const uint16_t atan_table[101] = {
       0,   57,  115,  172,  229,  286,  343,  400,  457,  514,
     571,  628,  684,  741,  797,  853,  909,  965, 1020, 1076,
    1131, 1186, 1241, 1295, 1350, 1404, 1457, 1511, 1564, 1617,
    1670, 1722, 1774, 1826, 1878, 1929, 1980, 2030, 2081, 2131,
    2180, 2229, 2278, 2327, 2375, 2423, 2470, 2517, 2564, 2610,
    2657, 2702, 2747, 2792, 2837, 2881, 2925, 2968, 3011, 3054,
    3096, 3138, 3180, 3221, 3262, 3302, 3342, 3382, 3422, 3461,
    3499, 3537, 3575, 3613, 3650, 3687, 3723, 3760, 3795, 3831,
    3866, 3901, 3935, 3969, 4003, 4036, 4070, 4102, 4135, 4167,
    4199, 4230, 4261, 4292, 4323, 4353, 4383, 4413, 4442, 4471,
    4500
};

static uint16_t atan2_cdeg(int64_t y, int64_t x)
{
    if (x == 0 && y == 0)
        return UINT16_MAX;

    uint64_t ax = (x < 0) ? -x : x;
    uint64_t ay = (y < 0) ? -y : y;

    uint16_t angle;

    if (ax >= ay)
    {
        uint32_t index = (uint32_t)(ay * 100u / ax);
        angle = atan_table[index];
    }
    else
    {
        uint32_t index = (uint32_t)(ax * 100u / ay);
        angle = 9000u - atan_table[index];
    }

    if (x < 0)
        angle = 18000u - angle;

    if (y < 0)
        angle = 36000u - angle;

    return (angle == 36000u) ? 0u : angle;
}


static const int16_t cos_table[91] = {
    10000, 9998, 9994, 9986, 9976, 9962, 9945, 9925, 9903, 9877,
    9848, 9816, 9781, 9743, 9702, 9659, 9612, 9563, 9511, 9455,
    9397, 9336, 9272, 9205, 9135, 9063, 8988, 8910, 8829, 8746,
    8660, 8571, 8480, 8386, 8290, 8191, 8090, 7986, 7880, 7771,
    7660, 7547, 7431, 7314, 7193, 7071, 6947, 6820, 6691, 6561,
    6428, 6293, 6157, 6018, 5878, 5736, 5592, 5446, 5299, 5150,
    5000, 4848, 4695, 4540, 4384, 4226, 4067, 3907, 3746, 3583,
    3420, 3255, 3090, 2923, 2756, 2588, 2419, 2250, 2080, 1908,
    1736, 1564, 1391, 1218, 1045,  871,  697,  523,  349,  174, 0
};

static int16_t cos_deg(int32_t lat_deg)
{
    if (lat_deg < 0) lat_deg = -lat_deg;
    if (lat_deg > 90) lat_deg = 90;
    return cos_table[lat_deg];
}

static int32_t normalize_lon_e7(int32_t lon_e7)
{
    while (lon_e7 < 0)
        lon_e7 += 360 * DEG_E7;

    while (lon_e7 >= 360 * DEG_E7)
        lon_e7 -= 360 * DEG_E7;

    return lon_e7;
}

} // namespace

/***************************************************
 * This is kept for "compatibility" with softrf.
 * No idea if this shit is really needed, so not used
 **************************************************/
static uint32_t DevID_Mapper(uint32_t id)
{
  uint8_t id_mask = (id & 0x00FF0000UL) >> 16;

  switch (id_mask)
  {
  /* remap address to avoid overlapping with congested FALARM range */
  case 0xD0:
  case 0xDD:
  case 0xDE:
  case 0xDF:
    id += 0x100000;
    break;
  /* remap 11xxxx addresses to avoid overlapping with congested Skytraxx range */
  case 0x11:
  /*
   * OGN 0.2.8+ does not decode 'Air V6' traffic when leading byte of 24-bit Id is 0x5B
   */
  case 0x5B:
    id += 0x010000;
    break;

  default:
    break;
  }

  return id;
}

uint32_t Utils::getChipId()
{
  uint8_t efuse_mac[6];
  esp_efuse_mac_get_default(efuse_mac);

  uint32_t id = (uint32_t)  efuse_mac[5]        | ((uint32_t) efuse_mac[4] << 8) | \
                ((uint32_t) efuse_mac[3] << 16) | ((uint32_t) efuse_mac[2] << 24);

//  return DevID_Mapper(id);
  return id;
}

void Utils::printSystemInfo()
{
  Serial.println();
  Serial.printf("NoSoftRF FW version: %s\r\n", FW_VERSION);
  Serial.printf("CPU freq: %u MHz\r\n", ESP.getCpuFreqMHz());
  Serial.printf("APB Frequency: %u MHz\r\n", getApbFrequency() / 1000000);
  Serial.printf("Chip model: %s\r\n", ESP.getChipModel());
  Serial.printf("Chip revision: %d\r\n", ESP.getChipRevision());
  Serial.printf("Cores: %d\r\n", ESP.getChipCores());
  uint32_t flashSize = ESP.getFlashChipSize();
  Serial.printf("Flash size: %u bytes (%.2f MB)\r\n", flashSize, flashSize / (1024.0 * 1024));
  Serial.printf("Flash Chip Speed: %u Hz\r\n", ESP.getFlashChipSpeed());
  Serial.printf("Flash Chip Mode: %u\r\n", ESP.getFlashChipMode());

  uint32_t chipId = Utils::getChipId();
  Serial.printf("Chip ID: %08X\r\n", chipId);

  Serial.printf("ESP-IDF SDK version: %s\r\n", ESP.getSdkVersion());
  Serial.printf("Arduino core version: %d\r\n", ARDUINO);

  esp_reset_reason_t reason = esp_reset_reason();
  Serial.printf("Reset reason: %d\r\n", reason);
}

uint32_t Utils::getRandomNumber(uint32_t min, uint32_t max)
{
    if (min > max) return min;

    uint32_t range = max - min + 1;
    uint32_t r = esp_random();

    return min + (((uint64_t)r * range) >> 32);
}

uint32_t Utils::isqrt64(uint64_t n)
{
    uint64_t res = 0;
    uint64_t bit = 1ULL << 62; // highest power of 4 <= 2^64

    while (bit > n)
        bit >>= 2;

    while (bit != 0)
    {
        if (n >= res + bit)
        {
            n -= res + bit;
            res = (res >> 1) + bit;
        }
        else
        {
            res >>= 1;
        }
        bit >>= 2;
    }

    return (uint32_t)res;

}

/*
 * @brief Returns 3D distance in millimeters
 * @param lat1 Latitude of point 1 in degrees * 1e7
 * @param lon1 Longitude of point 1 in degrees * 1e7
 * @param alt1 Altitude of point 1 in millimeters
 * @param lat2 Latitude of point 2 in degrees * 1e7
 * @param lon2 Longitude of point 2 in degrees * 1e7
 * @param alt2 Altitude of point 2 in millimeters
 * @return Distance in millimeters
 */
uint32_t Utils::gpsDistance_mm(int32_t lat1, int32_t lon1, int32_t alt1,
                               int32_t lat2, int32_t lon2, int32_t alt2)
{
    int32_t dlat = lat2 - lat1;
    int32_t dlon = lon2 - lon1;

    int32_t lat_mid_deg =
        (int32_t)(((int64_t)lat1 + lat2) / 20000000);

    int16_t cos_lat = cos_deg(lat_mid_deg);

    int64_t dy =
        (int64_t)dlat * DEG_TO_M_X1000 / 10000000;

    int64_t dx =
        (int64_t)dlon * DEG_TO_M_X1000 / 10000000;

    dx = (dx * cos_lat) / 10000;

    int64_t dz = (int64_t)(alt2 - alt1);

    uint64_t dist2 =
        (uint64_t)(dx * dx) +
        (uint64_t)(dy * dy) +
        (uint64_t)(dz * dz);

    return isqrt64(dist2);
}

/*
 * @brief Calculate bearing in centidegrees (0..35999) from point 1 to point 2.
 * @param lat1 Latitude of point 1 in degrees * 1e7
 * @param lon1 Longitude of point 1 in degrees * 1e7
 * @param lat2 Latitude of point 2 in degrees * 1e7
 * @param lon2 Longitude of point 2 in degrees * 1e7
 * @return Bearing in centidegrees (0..35999), or UINT16_MAX if points are identical.
 */
uint16_t Utils::bearing_cdeg(int32_t lat1, int32_t lon1, int32_t lat2, int32_t lon2)
{
    const int32_t dlat = lat2 - lat1;
    const int32_t dlon = lon2 - lon1;

    if (dlat == 0 && dlon == 0)
        return UINT16_MAX;

    const int32_t latMid =
        (int32_t)(((int64_t)lat1 + lat2) / 20000000LL);

    const int16_t cosLat = cos_deg(latMid);

    const int64_t north = dlat;
    const int64_t east = (int64_t)dlon * cosLat / 10000;

    return atan2_cdeg(east, north);
}

uint64_t Utils::getCurrentTime_us()
{
  return EpochTime::nowMicros();
}

uint64_t Utils::getCurrentTime_ms()
{
  return Utils::getCurrentTime_us()/1000u;
}


int Utils::lookupGeoidSeparation_e7(int32_t lat_e7, int32_t lon_e7)
{
    // Clamp latitude
    if (lat_e7 >  90 * DEG_E7)
        lat_e7 =  90 * DEG_E7;

    if (lat_e7 < -90 * DEG_E7)
        lat_e7 = -90 * DEG_E7;

    lon_e7 = normalize_lon_e7(lon_e7);

    // Nearest-neighbor lookup
    // ilat = round((90 - lat) / 2)
    // ilon = round(lon / 2)

    uint32_t ulat = (900000000LL - lat_e7 + HALF_CELL_E7) / CELL_E7;
    uint32_t ulon = (lon_e7 + HALF_CELL_E7) / CELL_E7;

    // Clamp safely into table
    if (ulat > 89)
        ulat = 89;

    if (ulon > 179)
        ulon = 179;

    uint32_t offset = ulat * 180 + ulon;

    return ((int)(egm96s_dem[offset])) - 127;
}

// ----------------------------------------------------------
// DeWhitening (with table)
// Error nibbles in the table are ignored
// ----------------------------------------------------------
bool Utils::manchesterDecode(const uint8_t* in, size_t in_len, uint8_t* out, size_t& out_len, bool invert)
{
    if (in_len < 2 || (in_len % 2) != 0) return false;

    size_t n = in_len / 2;
    out_len = n;

    size_t j = 0;

    for (size_t i = 0; i < n; i++)
    {
        uint8_t hi = in[2 * i];
        uint8_t lo = in[2 * i + 1];

        uint8_t val1 = ManchesterDecodeLut[hi] & 0x0F;
        uint8_t val2 = ManchesterDecodeLut[lo] & 0x0F;

        if (invert) {
            val1 ^= 0x0F;
            val2 ^= 0x0F;
        }
        out[j++] = (val1 << 4) | val2;
    }

    return true;
}

bool Utils::manchesterEncode(const uint8_t* in, size_t in_len, uint8_t* out, size_t& out_len, bool invert)
{
    if (!in || !out || in_len == 0) return false;

    // Each byte becomes 2 bytes after Manchester encoding
    out_len = in_len * 2;

    size_t j = 0;

    for (size_t i = 0; i < in_len; i++)
    {
        uint8_t byte = in[i];

        uint8_t hi_nibble = (byte >> 4) & 0x0F;
        uint8_t lo_nibble = byte & 0x0F;

        uint8_t enc_hi = ManchesterEncodeLut[hi_nibble];
        uint8_t enc_lo = ManchesterEncodeLut[lo_nibble];

        if (invert) {
            enc_hi ^= 0xFF;
            enc_lo ^= 0xFF;
        }
        out[j++] = enc_hi;
        out[j++] = enc_lo;
    }

    return true;
}

/* http://en.wikipedia.org/wiki/XXTEA */
// this isnt a standard xxtea implementation because
// the OGN and flarm implementations uses 6 rounds
void Utils::xxtea(uint32_t *v, int8_t n, const uint32_t key[4])
{
    uint32_t y, z, sum;
    uint32_t p, rounds, e;

    // #define DELTA 0x9e3779b9
    // #define ROUNDS (6 + 52 / n)
    #define ROUNDS 6
    #define MX (((z >> 5 ^ y << 2) + (y >> 3 ^ z << 4)) ^ ((sum ^ y) + (key[(p & 3) ^ e] ^ z)))

    if (n > 1) {
        /* Coding Part */
        rounds = ROUNDS;
        sum = 0;
        z = v[n - 1];
        do {
            sum += Utils::XXTEA_DELTA;
            e = (sum >> 2) & 3;
            for (p = 0; p < n - 1; p++) {
                y = v[p + 1];
                z = v[p] += MX;
            }
            y = v[0];
            z = v[n - 1] += MX;
        } while (--rounds);
    } else if (n < -1) {
        /* Decoding Part */
        n = -n;
        rounds = ROUNDS;
        sum = rounds * Utils::XXTEA_DELTA;
        y = v[0];
        do {
            e = (sum >> 2) & 3;
            for (p = n - 1; p > 0; p--) {
                z = v[p - 1];
                y = v[p] -= MX;
            }
            z = v[n - 1];
            y = v[0] -= MX;
            sum -= Utils::XXTEA_DELTA;
        } while (--rounds);
    }
}

// ============================================================
// ADS-L and ADS-B CRC-24
// Polynomial: 0xFFFA0480
// Initial value: 0
// CRC bytes are stored MSB first (big-endian).
// ============================================================
uint32_t Utils::ads_crc24(const uint8_t* data, uint8_t len)
{
    const uint32_t poly = 0xFFFA0480UL;
    uint32_t crc = 0;

    for (uint8_t i = 0; i < len; ++i)
    {
        crc |= data[i];

        for (uint8_t bit = 0; bit < 8; ++bit)
        {
            if (crc & 0x80000000UL)
                crc ^= poly;

            crc <<= 1;
        }
    }

    // Append three zero padding bytes.
    for (uint8_t i = 0; i < 3; ++i)
    {
        for (uint8_t bit = 0; bit < 8; ++bit)
        {
            if (crc & 0x80000000UL)
                crc ^= poly;

            crc <<= 1;
        }
    }

    return crc >> 8;
}


// test code for gpsDistance_mm
#if 0
//
// Reference floating-point implementation
//
double gpsDistanceReference_mm(
    double lat1_deg,
    double lon1_deg,
    double alt1_mm,
    double lat2_deg,
    double lon2_deg,
    double alt2_mm)
{
    constexpr double meters_per_deg = 111319.0;

    double lat_mid_rad =
        ((lat1_deg + lat2_deg) * 0.5) * M_PI / 180.0;

    double dy =
        (lat2_deg - lat1_deg) * meters_per_deg * 1000.0;

    double dx =
        (lon2_deg - lon1_deg) *
        meters_per_deg *
        std::cos(lat_mid_rad) *
        1000.0;

    double dz = alt2_mm - alt1_mm;

    return std::sqrt(dx*dx + dy*dy + dz*dz);
}


void runTest(
    const char* name,
    double lat1,
    double lon1,
    double alt1,
    double lat2,
    double lon2,
    double alt2)
{
    int32_t ilat1 = (int32_t)std::round(lat1 * 1e7);
    int32_t ilon1 = (int32_t)std::round(lon1 * 1e7);

    int32_t ilat2 = (int32_t)std::round(lat2 * 1e7);
    int32_t ilon2 = (int32_t)std::round(lon2 * 1e7);

    uint32_t d_int =
        Utils::gpsDistance_mm(
            ilat1, ilon1, (int32_t)alt1,
            ilat2, ilon2, (int32_t)alt2);

    double d_ref =
        gpsDistanceReference_mm(
            lat1, lon1, alt1,
            lat2, lon2, alt2);

    double error_mm = std::abs((double)d_int - d_ref);

    std::cout << "--------------------------------------------------\n";
    std::cout << name << "\n";

    std::cout << "Integer distance : "
              << d_int << " mm\n";

    std::cout << "Reference distance: "
              << std::fixed << std::setprecision(2)
              << d_ref << " mm\n";

    std::cout << "Error: "
              << error_mm << " mm\n";
}


int main()
{
    //
    // ~11.13 meters north
    //
    runTest(
        "11m north",
        48.0000000,
        11.0000000,
        0,
        48.0001000,
        11.0000000,
        0);

    //
    // ~7.44 meters east at latitude 48°
    //
    runTest(
        "7m east",
        48.0000000,
        11.0000000,
        0,
        48.0000000,
        11.0001000,
        0);

    //
    // Pure altitude change
    //
    runTest(
        "Altitude only",
        48.0,
        11.0,
        1000,
        48.0,
        11.0,
        6000);

    //
    // Combined XYZ movement
    //
    runTest(
        "3D movement",
        48.0000000,
        11.0000000,
        1000,
        48.0001000,
        11.0001000,
        4000);

    //
    // Longer distance (~1.3 km)
    //
    runTest(
        "Longer distance",
        48.0000000,
        11.0000000,
        0,
        48.0100000,
        11.0100000,
        0);

    //
    // Even Longer distance (~1.3 km)
    //
    runTest(
        "Even Longer distance",
        48.0000000,
        11.0000000,
        0,
        48.0900000,
        11.0900000,
        0);


    return 0;
}
#endif
