#pragma once

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiManager.h>
#include <PubSubClient.h>
#include <Preferences.h>
#include <WebServer.h>
#include "../Config.h"

// --------------------
// Structs
// --------------------
struct NetState {
    String deviceMac;
    String mqttClientId;
    String topicRoot;
    String topicTelemetry;
    String topicStatus;
    String topicCmd;

    char mqtt_host[64] = "80.240.127.232";
    char mqtt_port[8] = "1883";
    char mqtt_user[48] = "";
    char mqtt_pass[48] = "";
    char base_topic[48] = "telemetry";
};

// --------------------
// Global declarations
// --------------------
// These will be defined once in a .cpp file
extern NetState netState;
extern WiFiClient espClient;
extern PubSubClient mqtt;
extern Preferences prefs;
extern WebServer server;

// --------------------
// Function declarations
// --------------------
void configLoad(Preferences& prefs, NetState& st);
void configSave(Preferences& prefs, NetState& st);

void netBegin(NetState& st);
void netBeginWithPortal(NetState& st, bool forcePortal);
void netBuildTopics(NetState& st);

uint16_t netMqttPort(NetState& st);
bool netHasAuth(NetState& st);
void netEnsureMqtt(NetState& st, PubSubClient& mqtt);

void webSetup(NetState& st, Preferences& prefs);
void netLoop();