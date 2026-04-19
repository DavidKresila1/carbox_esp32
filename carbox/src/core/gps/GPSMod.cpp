#include "../src/core/gps/GPSMod.h"
#include <time.h>

void gpsBegin(HardwareSerial& ser) {
  ser.begin(GPS_BAUD, SERIAL_8N1, GPS_RX, GPS_TX);
}

void gpsFeed(TinyGPSPlus& gps, HardwareSerial& ser) {
  uint32_t start = millis();
  while (ser.available()) {
    gps.encode(ser.read());
    if (millis() - start > 10) break;
  }
}

bool gpsFixOk(TinyGPSPlus& gps) {
  return gps.location.isValid() && gps.location.age() < 5000;
}

bool gpsSpeedOk(TinyGPSPlus& gps) {
  return gps.speed.isValid() && gps.speed.age() < 5000;
}

bool gpsSatsOk(TinyGPSPlus& gps) {
  return gps.satellites.isValid() && gps.satellites.age() < 5000;
}

bool gpsBuildUtc(TinyGPSPlus& gps, char* out, size_t n) {
  if (gps.date.isValid() && gps.time.isValid()) {
    snprintf(out, n, "%04d-%02d-%02dT%02d:%02d:%02dZ",
             gps.date.year(), gps.date.month(), gps.date.day(),
             gps.time.hour(), gps.time.minute(), gps.time.second());
    return true;
  }
  time_t t = time(nullptr);
  if (t > 1700000000) {
    struct tm tmv;
    gmtime_r(&t, &tmv);
    strftime(out, n, "%Y-%m-%dT%H:%M:%SZ", &tmv);
    return true;
  }
  out[0] = 0;
  return false;
}