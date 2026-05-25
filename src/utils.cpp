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
 * Returns 3D distance in millimeters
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

uint64_t Utils::getCurrentTime_us()
{
  return EpochTime::nowMicros();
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