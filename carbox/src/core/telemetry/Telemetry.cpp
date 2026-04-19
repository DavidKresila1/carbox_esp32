#include "Telemetry.h"
#include <ArduinoJson.h>
#include "../src/core/gps/GPSMod.h"

void tlmInit(TelemetryState& st) {
  st.seq = 0;
}

static uint32_t ageOrZero(uint32_t ts) {
  if (!ts) return 0;
  uint32_t now = millis();
  return now >= ts ? (now - ts) : 0;
}

void tlmPublish(TelemetryState& st, NetState& net, PubSubClient& mqtt, TinyGPSPlus& gps, OBDState& obd) {
  if (!mqtt.connected()) return;

  StaticJsonDocument<1100> doc;

  doc["device_mac"] = net.deviceMac;
  doc["uptime_ms"] = (uint32_t)millis();
  doc["seq"] = ++st.seq;

  char ts[32];
  if (gpsBuildUtc(gps, ts, sizeof(ts))) doc["utc"] = ts;

  JsonObject gpsObj = doc["gps"].to<JsonObject>();
  gpsObj["fix"] = gpsFixOk(gps);
  gpsObj["sats"] = gpsSatsOk(gps) ? gps.satellites.value() : 0;
  gpsObj["speed_kmh"] = gpsSpeedOk(gps) ? gps.speed.kmph() : 0.0;
  gpsObj["lat"] = gpsFixOk(gps) ? gps.location.lat() : 0.0;
  gpsObj["lng"] = gpsFixOk(gps) ? gps.location.lng() : 0.0;
  gpsObj["loc_age_ms"] = gps.location.isValid() ? gps.location.age() : 0;

  JsonObject obdObj = doc["obd"].to<JsonObject>();
  if (isnan(obd.data.speed)) obdObj["speed_kmh"] = nullptr; else obdObj["speed_kmh"] = obd.data.speed;
  if (isnan(obd.data.rpm)) obdObj["rpm"] = nullptr; else obdObj["rpm"] = obd.data.rpm;
  if (isnan(obd.data.coolant)) obdObj["coolant_c"] = nullptr; else obdObj["coolant_c"] = obd.data.coolant;
  if (isnan(obd.data.engineLoad)) obdObj["engine_load_pct"] = nullptr; else obdObj["engine_load_pct"] = obd.data.engineLoad;
  if (isnan(obd.data.map)) obdObj["map_kpa"] = nullptr; else obdObj["map_kpa"] = obd.data.map;
  if (isnan(obd.data.intakeTemp)) obdObj["intake_c"] = nullptr; else obdObj["intake_c"] = obd.data.intakeTemp;
  if (isnan(obd.data.throttle)) obdObj["throttle_pct"] = nullptr; else obdObj["throttle_pct"] = obd.data.throttle;
  if (isnan(obd.data.fuelLevel)) obdObj["fuel_level_pct"] = nullptr; else obdObj["fuel_level_pct"] = obd.data.fuelLevel;
  if (isnan(obd.data.voltage)) obdObj["battery_v"] = nullptr; else obdObj["battery_v"] = obd.data.voltage;
  if (isnan(obd.data.fuelPressure)) obdObj["fuel_pressure_kpa"] = nullptr; else obdObj["fuel_pressure_kpa"] = obd.data.fuelPressure;
  if (isnan(obd.data.timing)) obdObj["timing_deg"] = nullptr; else obdObj["timing_deg"] = obd.data.timing;

  JsonObject ageObj = doc["obd_age_ms"].to<JsonObject>();
  ageObj["speed"] = ageOrZero(obd.data.ts_speed);
  ageObj["rpm"] = ageOrZero(obd.data.ts_rpm);
  ageObj["coolant"] = ageOrZero(obd.data.ts_coolant);
  ageObj["engineLoad"] = ageOrZero(obd.data.ts_engineLoad);
  ageObj["map"] = ageOrZero(obd.data.ts_map);
  ageObj["intakeTemp"] = ageOrZero(obd.data.ts_intakeTemp);
  ageObj["throttle"] = ageOrZero(obd.data.ts_throttle);
  ageObj["fuelLevel"] = ageOrZero(obd.data.ts_fuelLevel);
  ageObj["voltage"] = ageOrZero(obd.data.ts_voltage);
  ageObj["fuelPressure"] = ageOrZero(obd.data.ts_fuelPressure);
  ageObj["timing"] = ageOrZero(obd.data.ts_timing);

  JsonObject sup = doc["obd_supported"].to<JsonObject>();
  sup["done"] = obd.discoveryDone;
  sup["m00"] = obd.have_support_00 ? obd.support_00 : 0;
  sup["m20"] = obd.have_support_20 ? obd.support_20 : 0;
  sup["m40"] = obd.have_support_40 ? obd.support_40 : 0;

  char payload[1100];
  serializeJson(doc, payload, sizeof(payload));
  mqtt.publish(net.topicTelemetry.c_str(), payload, false);
}