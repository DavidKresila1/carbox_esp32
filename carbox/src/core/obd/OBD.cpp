#include "../src/core/obd/ODB.h"
#include <SPI.h>

static const uint8_t FAST_PIDS[] = {0x0D,0x0C,0x11,0x04,0x0B};
static const uint8_t SLOW_PIDS[] = {0x05,0x0F,0x2F,0x42,0x0A,0x0E};
static const uint8_t FAST_COUNT = sizeof(FAST_PIDS) / sizeof(FAST_PIDS[0]);
static const uint8_t SLOW_COUNT = sizeof(SLOW_PIDS) / sizeof(SLOW_PIDS[0]);

static bool canSetBitrate(MCP2515& canBus) {
  return (canBus.setBitrate(CAN_500KBPS) == MCP2515::ERROR_OK);
}

static bool isResponderId(uint16_t id) {
  return (id >= 0x7E8 && id <= 0x7EF);
}

static void canSendOBDRequest(MCP2515& canBus, uint8_t pid) {
  struct can_frame frame;
  frame.can_id = 0x7DF;
  frame.can_dlc = 8;
  frame.data[0] = 0x02;
  frame.data[1] = 0x01;
  frame.data[2] = pid;
  frame.data[3] = 0x00;
  frame.data[4] = 0x00;
  frame.data[5] = 0x00;
  frame.data[6] = 0x00;
  frame.data[7] = 0x00;
  canBus.sendMessage(&frame);
}

static void canSendIsoTpFlowControl(MCP2515& canBus, uint16_t responderId) {
  struct can_frame frame;
  frame.can_id = responderId;
  frame.can_dlc = 8;
  frame.data[0] = 0x30;
  frame.data[1] = 0x00;
  frame.data[2] = 0x00;
  frame.data[3] = 0x00;
  frame.data[4] = 0x00;
  frame.data[5] = 0x00;
  frame.data[6] = 0x00;
  frame.data[7] = 0x00;
  canBus.sendMessage(&frame);
}

static void updateSupportMask(OBDState& st, uint8_t basePid, const uint8_t* data, uint16_t len) {
  if (len < 7) return;
  if (data[1] != 0x41) return;
  if (data[2] != basePid) return;
  uint32_t v = ((uint32_t)data[3] << 24) | ((uint32_t)data[4] << 16) | ((uint32_t)data[5] << 8) | ((uint32_t)data[6]);
  if (basePid == 0x00) { st.support_00 = v; st.have_support_00 = true; }
  if (basePid == 0x20) { st.support_20 = v; st.have_support_20 = true; }
  if (basePid == 0x40) { st.support_40 = v; st.have_support_40 = true; }
}

static void obdUpdateValue(OBDState& st, uint8_t pid, const uint8_t* data, uint16_t len) {
  uint32_t now = millis();
  if (len < 4) return;
  if (data[1] != 0x41) return;
  if (data[2] != pid) return;

  if (pid == 0x00 || pid == 0x20 || pid == 0x40) {
    updateSupportMask(st, pid, data, len);
    return;
  }

  switch (pid) {
    case 0x0D: st.data.speed = data[3]; st.data.ts_speed = now; break;
    case 0x0C:
      if (len >= 5) { st.data.rpm = ((data[3] * 256U) + data[4]) / 4.0f; st.data.ts_rpm = now; }
      break;
    case 0x05: st.data.coolant = (float)((int)data[3] - 40); st.data.ts_coolant = now; break;
    case 0x04: st.data.engineLoad = data[3] * 100.0f / 255.0f; st.data.ts_engineLoad = now; break;
    case 0x0B: st.data.map = data[3]; st.data.ts_map = now; break;
    case 0x0F: st.data.intakeTemp = (float)((int)data[3] - 40); st.data.ts_intakeTemp = now; break;
    case 0x11: st.data.throttle = data[3] * 100.0f / 255.0f; st.data.ts_throttle = now; break;
    case 0x2F: st.data.fuelLevel = data[3] * 100.0f / 255.0f; st.data.ts_fuelLevel = now; break;
    case 0x42:
      if (len >= 5) { st.data.voltage = ((data[3] * 256U) + data[4]) / 1000.0f; st.data.ts_voltage = now; }
      break;
    case 0x0A: st.data.fuelPressure = data[3] * 3.0f; st.data.ts_fuelPressure = now; break;
    case 0x0E: st.data.timing = (data[3] / 2.0f) - 64.0f; st.data.ts_timing = now; break;
  }
}

static void handleIsoTpFrame(OBDState& st, MCP2515& canBus, const can_frame& frame) {
  uint8_t pci = frame.data[0];
  uint8_t type = (pci >> 4) & 0x0F;

  if (type == 0x0) {
    uint8_t len = pci & 0x0F;
    if (len > 7) return;
    uint8_t payload[16];
    payload[0] = 0x00;
    for (uint8_t i = 0; i < len; i++) payload[1 + i] = frame.data[1 + i];
    obdUpdateValue(st, st.currentPid, payload, (uint16_t)(1 + len));
    st.awaitingPid = false;
    st.isotp.active = false;
    return;
  }

  if (type == 0x1) {
    uint16_t total = ((uint16_t)(pci & 0x0F) << 8) | frame.data[1];
    st.isotp.active = true;
    st.isotp.totalLen = total;
    st.isotp.filled = 0;
    st.isotp.nextSeq = 1;
    st.isotp.startedAt = millis();
    st.isotp.canId = frame.can_id;

    uint8_t copyLen = min<uint8_t>(6, total);
    for (uint8_t i = 0; i < copyLen; i++) st.isotp.buf[i] = frame.data[2 + i];
    st.isotp.filled = copyLen;

    canSendIsoTpFlowControl(canBus, frame.can_id);
    return;
  }

  if (type == 0x2) {
    if (!st.isotp.active) return;
    if (frame.can_id != st.isotp.canId) return;

    uint8_t seq = pci & 0x0F;
    if (seq != (st.isotp.nextSeq & 0x0F)) {
      st.isotp.active = false;
      st.awaitingPid = false;
      return;
    }
    st.isotp.nextSeq++;

    uint16_t remaining = (st.isotp.totalLen > st.isotp.filled) ? (st.isotp.totalLen - st.isotp.filled) : 0;
    uint8_t copyLen = min<uint8_t>(7, remaining);
    for (uint8_t i = 0; i < copyLen; i++) {
      if (st.isotp.filled < sizeof(st.isotp.buf)) st.isotp.buf[st.isotp.filled++] = frame.data[1 + i];
    }

    if (st.isotp.filled >= st.isotp.totalLen) {
      uint8_t payload[128];
      payload[0] = 0x00;
      uint16_t n = min<uint16_t>(st.isotp.totalLen, (uint16_t)sizeof(st.isotp.buf));
      for (uint16_t i = 0; i < n; i++) payload[1 + i] = st.isotp.buf[i];
      obdUpdateValue(st, st.currentPid, payload, (uint16_t)(1 + n));
      st.isotp.active = false;
      st.awaitingPid = false;
    }
    return;
  }
}

static bool pidSupported(const OBDState& st, uint8_t pid) {
  if (!st.discoveryDone) return true;

  uint8_t base;
  uint32_t bits = 0;
  bool have = false;

  if (pid >= 0x01 && pid <= 0x20) { base = 0x00; bits = st.support_00; have = st.have_support_00; }
  else if (pid >= 0x21 && pid <= 0x40) { base = 0x20; bits = st.support_20; have = st.have_support_20; }
  else if (pid >= 0x41 && pid <= 0x60) { base = 0x40; bits = st.support_40; have = st.have_support_40; }
  else return false;

  if (!have) return true;

  uint8_t idx = pid - (base + 1);
  uint8_t bitpos = 31 - idx;
  return (bits >> bitpos) & 0x01;
}

static bool obdTrySendPid(OBDState& st, MCP2515& canBus, uint8_t pid) {
  if (!pidSupported(st, pid)) return false;
  st.currentPid = pid;
  canSendOBDRequest(canBus, pid);
  st.awaitingPid = true;
  st.pidSentAt = millis();
  return true;
}

void canBegin(MCP2515& canBus) {
  SPI.begin(18, 19, 23, CAN_CS);

  canBus.reset();
  canSetBitrate(canBus);
  canBus.setNormalMode();

  canBus.setFilterMask(MCP2515::MASK0, false, 0x7F8);
  canBus.setFilterMask(MCP2515::MASK1, false, 0x7F8);

  canBus.setFilter(MCP2515::RXF0, false, 0x7E8);
  canBus.setFilter(MCP2515::RXF1, false, 0x7E8);
  canBus.setFilter(MCP2515::RXF2, false, 0x7E8);
  canBus.setFilter(MCP2515::RXF3, false, 0x7E8);
  canBus.setFilter(MCP2515::RXF4, false, 0x7E8);
  canBus.setFilter(MCP2515::RXF5, false, 0x7E8);
}
void obdInit(OBDState& st) {
  st.lastDiscovery = millis();
  st.lastFast = millis();
  st.lastSlow = millis();
  st.discoveryDone = false;
  st.discoveryStep = 0;
}

void obdResetDiscovery(OBDState& st) {
  st.support_00 = 0;
  st.support_20 = 0;
  st.support_40 = 0;
  st.have_support_00 = false;
  st.have_support_20 = false;
  st.have_support_40 = false;
  st.discoveryDone = false;
  st.discoveryStep = 0;
  st.lastDiscovery = millis();
}

void obdDrainCanRx(OBDState& st, MCP2515& canBus) {
  struct can_frame frame;
  while (canBus.readMessage(&frame) == MCP2515::ERROR_OK) {
    if (!isResponderId(frame.can_id)) continue;

    if (st.awaitingPid && (millis() - st.pidSentAt > OBD_RESPONSE_TIMEOUT)) {
      st.awaitingPid = false;
      st.isotp.active = false;
    }

    if (!st.awaitingPid && !st.isotp.active) continue;
    handleIsoTpFrame(st, canBus, frame);
  }
}

void obdMarkStale(OBDState& st) {
  uint32_t now = millis();
  if (st.data.ts_speed && now - st.data.ts_speed > STALE_MS) st.data.speed = NAN;
  if (st.data.ts_rpm && now - st.data.ts_rpm > STALE_MS) st.data.rpm = NAN;
  if (st.data.ts_coolant && now - st.data.ts_coolant > STALE_MS) st.data.coolant = NAN;
  if (st.data.ts_engineLoad && now - st.data.ts_engineLoad > STALE_MS) st.data.engineLoad = NAN;
  if (st.data.ts_map && now - st.data.ts_map > STALE_MS) st.data.map = NAN;
  if (st.data.ts_intakeTemp && now - st.data.ts_intakeTemp > STALE_MS) st.data.intakeTemp = NAN;
  if (st.data.ts_throttle && now - st.data.ts_throttle > STALE_MS) st.data.throttle = NAN;
  if (st.data.ts_fuelLevel && now - st.data.ts_fuelLevel > STALE_MS) st.data.fuelLevel = NAN;
  if (st.data.ts_voltage && now - st.data.ts_voltage > STALE_MS) st.data.voltage = NAN;
  if (st.data.ts_fuelPressure && now - st.data.ts_fuelPressure > STALE_MS) st.data.fuelPressure = NAN;
  if (st.data.ts_timing && now - st.data.ts_timing > STALE_MS) st.data.timing = NAN;
}

void obdDiscoveryTickMaybe(OBDState& st, MCP2515& canBus) {
  uint32_t now = millis();
  if (now - st.lastDiscovery < DISCOVERY_TICK_MS) return;
  st.lastDiscovery = now;

  if (st.awaitingPid) {
    if (millis() - st.pidSentAt > OBD_RESPONSE_TIMEOUT) {
      st.awaitingPid = false;
      st.isotp.active = false;
    }
    return;
  }

  uint8_t pid = 0x00;
  if (st.discoveryStep == 0) pid = 0x00;
  if (st.discoveryStep == 1) pid = 0x20;
  if (st.discoveryStep == 2) pid = 0x40;

  st.currentPid = pid;
  canSendOBDRequest(canBus, pid);
  st.awaitingPid = true;
  st.pidSentAt = millis();

  st.discoveryStep++;
  if (st.discoveryStep >= 3) st.discoveryDone = true;
}

void obdAdaptiveTick(OBDState& st, MCP2515& canBus) {
  if (st.awaitingPid) {
    if (millis() - st.pidSentAt > OBD_RESPONSE_TIMEOUT) {
      st.awaitingPid = false;
      st.isotp.active = false;
    }
    return;
  }

  uint32_t now = millis();

  if (now - st.lastFast >= FAST_TICK_MS) {
    st.lastFast = now;
    for (uint8_t k = 0; k < FAST_COUNT; k++) {
      uint8_t pid = FAST_PIDS[st.fastIndex];
      st.fastIndex = (st.fastIndex + 1) % FAST_COUNT;
      if (obdTrySendPid(st, canBus, pid)) return;
    }
  }

  if (now - st.lastSlow >= SLOW_TICK_MS) {
    st.lastSlow = now;
    for (uint8_t k = 0; k < SLOW_COUNT; k++) {
      uint8_t pid = SLOW_PIDS[st.slowIndex];
      st.slowIndex = (st.slowIndex + 1) % SLOW_COUNT;
      if (obdTrySendPid(st, canBus, pid)) return;
    }
  }
}

uint32_t obdAgeOrZero(uint32_t ts) {
  if (!ts) return 0;
  uint32_t now = millis();
  return now >= ts ? (now - ts) : 0;
}