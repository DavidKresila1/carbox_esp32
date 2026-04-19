#pragma once
#include "App.h"
#include <TinyGPS++.h>
#include <SPI.h>
#include <mcp2515.h>
#include <WiFi.h>
#include <WiFiManager.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <time.h>
#include <math.h>
#include "Config.h"
#include "../src/core/obd/ODB.h"
#include "../src/core/gps/GPSMod.h"
#include "../src/core/networking/Net.h"
#include "../src/core/telemetry/Telemetry.h"

// =========================
// GLOBALS
// =========================
// Only globals defined here that are NOT in Net.cpp
TinyGPSPlus gps;
HardwareSerial gpsSerial(2);
MCP2515 canBus(CAN_CS);

OBDState obdState;
TelemetryState tlmState;

// Loop timers
static uint32_t lastPrint = 0;
static uint32_t lastMqtt = 0;
static uint32_t wifiOutageSince = 0;

// =========================
// STATUS PRINT
// =========================
static void printStatus() {
    Serial.println(F("============================================"));
    Serial.print(F("WiFi           : "));
    Serial.print(WiFi.isConnected() ? F("CONNECTED") : F("DISCONNECTED"));
    Serial.print(F(" RSSI "));
    Serial.println(WiFi.isConnected() ? String(WiFi.RSSI()) : String("N/A"));

    Serial.print(F("MQTT           : "));
    Serial.println(mqtt.connected() ? F("CONNECTED") : F("DISCONNECTED"));

    Serial.print(F("GPS FIX        : "));
    Serial.println(gpsFixOk(gps) ? F("LOCKED") : F("NO FIX"));
    Serial.print(F("Satellites     : "));
    Serial.println(gpsSatsOk(gps) ? gps.satellites.value() : 0);

    Serial.print(F("OBD discovery  : "));
    Serial.println(obdState.discoveryDone ? F("DONE") : F("RUNNING"));

    Serial.print(F("OBD Speed      : "));
    Serial.println(isnan(obdState.data.speed) ? String("N/A") : String(obdState.data.speed, 1));
    Serial.print(F("RPM            : "));
    Serial.println(isnan(obdState.data.rpm) ? String("N/A") : String(obdState.data.rpm, 0));
    Serial.print(F("Coolant Temp   : "));
    Serial.println(isnan(obdState.data.coolant) ? String("N/A") : String(obdState.data.coolant, 1));
    Serial.print(F("Battery Voltage: "));
    Serial.println(isnan(obdState.data.voltage) ? String("N/A") : String(obdState.data.voltage, 2));
}

// =========================
// SETUP
// =========================
void appSetup() {
    Serial.begin(115200);
    delay(250);

    // Load network config from preferences
    configLoad(prefs, netState);

    // Initialize GPS and CAN
    gpsBegin(gpsSerial);
    canBegin(canBus);

    // Initialize WiFi, portal, and MQTT
    netBegin(netState);
    netBuildTopics(netState);
    netEnsureMqtt(netState, mqtt);

    // Setup web portal
    webSetup(netState, prefs);

    // Initialize telemetry and OBD
    tlmInit(tlmState);
    obdInit(obdState);
}

// =========================
// MAIN LOOP
// =========================
void appLoop() {
    uint32_t now = millis();

    // Handle web requests
    netLoop();

    // WiFi reconnection logic
    if (!WiFi.isConnected()) {
        if (wifiOutageSince == 0) wifiOutageSince = now;
        WiFi.reconnect();
        if (wifiOutageSince && (now - wifiOutageSince > WIFI_OUTAGE_PORTAL_MS)) {
            netBeginWithPortal(netState, true);
            netBuildTopics(netState);
            netEnsureMqtt(netState, mqtt);
            obdResetDiscovery(obdState);
            wifiOutageSince = 0;
        }
    } else {
        wifiOutageSince = 0;
    }

    // Ensure MQTT connection
    netEnsureMqtt(netState, mqtt);
    mqtt.loop();

    // GPS feed
    gpsFeed(gps, gpsSerial);

    // OBD processing
    obdDrainCanRx(obdState, canBus);
    obdMarkStale(obdState);
    if (!obdState.discoveryDone) {
        obdDiscoveryTickMaybe(obdState, canBus);
    } else {
        obdAdaptiveTick(obdState, canBus);
    }

    // Telemetry publishing
    if (now - lastMqtt >= MQTT_INTERVAL) {
        lastMqtt = now;
        tlmPublish(tlmState, netState, mqtt, gps, obdState);
    }

    // Status printing
    if (now - lastPrint >= PRINT_INTERVAL) {
        lastPrint = now;
        printStatus();
    }
}