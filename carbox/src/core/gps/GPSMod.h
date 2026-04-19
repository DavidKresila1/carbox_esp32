#include <Arduino.h>
#include <TinyGPS++.h>
#include "../Config.h"

void gpsBegin(HardwareSerial& ser);
void gpsFeed(TinyGPSPlus& gps, HardwareSerial& ser);
bool gpsFixOk(TinyGPSPlus& gps);
bool gpsSpeedOk(TinyGPSPlus& gps);
bool gpsSatsOk(TinyGPSPlus& gps);
bool gpsBuildUtc(TinyGPSPlus& gps, char* out, size_t n);