#pragma once
#include <Arduino.h>
#include <PubSubClient.h>
#include <TinyGPS++.h>
#include "../src/core/networking/Net.h"
#include "../src/core/obd/ODB.h"

struct TelemetryState {
  uint32_t seq = 0;
};

void tlmInit(TelemetryState& st);
void tlmPublish(TelemetryState& st, NetState& net, PubSubClient& mqtt, TinyGPSPlus& gps, OBDState& obd);