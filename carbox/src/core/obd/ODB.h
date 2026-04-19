#ifndef OBD_H
#define OBD_H

#include <Arduino.h>
#include <mcp2515.h>
#include <math.h>
#include "../Config.h"

struct OBDData {
  float speed = NAN;
  float rpm = NAN;
  float coolant = NAN;
  float engineLoad = NAN;
  float map = NAN;
  float intakeTemp = NAN;
  float throttle = NAN;
  float fuelLevel = NAN;
  float voltage = NAN;
  float fuelPressure = NAN;
  float timing = NAN;

  uint32_t ts_speed = 0;
  uint32_t ts_rpm = 0;
  uint32_t ts_coolant = 0;
  uint32_t ts_engineLoad = 0;
  uint32_t ts_map = 0;
  uint32_t ts_intakeTemp = 0;
  uint32_t ts_throttle = 0;
  uint32_t ts_fuelLevel = 0;
  uint32_t ts_voltage = 0;
  uint32_t ts_fuelPressure = 0;
  uint32_t ts_timing = 0;
};

struct IsoTpRx {
  bool active = false;
  uint16_t totalLen = 0;
  uint16_t filled = 0;
  uint8_t nextSeq = 1;
  uint32_t startedAt = 0;
  uint16_t canId = 0;
  uint8_t buf[96];
};

struct OBDState {
  OBDData data;
  IsoTpRx isotp;

  uint8_t currentPid = 0;
  bool awaitingPid = false;
  uint32_t pidSentAt = 0;

  uint32_t support_00 = 0;
  uint32_t support_20 = 0;
  uint32_t support_40 = 0;
  bool have_support_00 = false;
  bool have_support_20 = false;
  bool have_support_40 = false;

  bool discoveryDone = false;
  uint8_t discoveryStep = 0;
  uint32_t lastDiscovery = 0;

  uint32_t lastFast = 0;
  uint32_t lastSlow = 0;
  uint8_t fastIndex = 0;
  uint8_t slowIndex = 0;
};

void canBegin(MCP2515& canBus);

void obdInit(OBDState& st);
void obdResetDiscovery(OBDState& st);

void obdDrainCanRx(OBDState& st, MCP2515& canBus);
void obdMarkStale(OBDState& st);

void obdDiscoveryTickMaybe(OBDState& st, MCP2515& canBus);
void obdAdaptiveTick(OBDState& st, MCP2515& canBus);

uint32_t obdAgeOrZero(uint32_t ts);

#endif