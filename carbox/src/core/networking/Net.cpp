#include "Net.h"

// =========================
// Global definitions
// =========================
NetState netState;
WiFiClient espClient;
PubSubClient mqtt(espClient);
Preferences prefs;
WebServer server(80);   // Web server on port 80

static void debugPrint(const String& s) {
    if (DEBUG) Serial.println(s);
}

// =========================
// CONFIG STORAGE
// =========================
void configLoad(Preferences& prefs, NetState& st) {
    prefs.begin("telemetry", true);

    String h  = prefs.getString("host", st.mqtt_host);
    String p  = prefs.getString("port", st.mqtt_port);
    String u  = prefs.getString("user", st.mqtt_user);
    String pw = prefs.getString("pass", st.mqtt_pass);
    String bt = prefs.getString("base", st.base_topic);

    prefs.end();

    strlcpy(st.mqtt_host, h.c_str(), sizeof(st.mqtt_host));
    strlcpy(st.mqtt_port, p.c_str(), sizeof(st.mqtt_port));
    strlcpy(st.mqtt_user, u.c_str(), sizeof(st.mqtt_user));
    strlcpy(st.mqtt_pass, pw.c_str(), sizeof(st.mqtt_pass));
    strlcpy(st.base_topic, bt.c_str(), sizeof(st.base_topic));
}

void configSave(Preferences& prefs, NetState& st) {
    prefs.begin("telemetry", false);

    prefs.putString("host", st.mqtt_host);
    prefs.putString("port", st.mqtt_port);
    prefs.putString("user", st.mqtt_user);
    prefs.putString("pass", st.mqtt_pass);
    prefs.putString("base", st.base_topic);

    prefs.end();
}

// =========================
// WEB UI
// =========================
String htmlPage(NetState& st) {
    String page = "<!DOCTYPE html><html><head>";
    page += "<meta name='viewport' content='width=device-width, initial-scale=1'>";
    page += "<style>";
    page += "body{font-family:sans-serif;margin:20px;background:#f5f5f5;}";
    page += "input{width:100%;padding:10px;margin:6px 0;border-radius:6px;border:1px solid #ccc;}";
    page += "button{padding:12px;width:100%;background:#1976d2;color:white;border:none;border-radius:6px;font-size:16px;}";
    page += "</style></head><body>";
    page += "<h2>ESP32 Telemetry Config</h2>";
    page += "<form action='/save' method='POST'>";
    page += "MQTT Host:<input name='host' value='" + String(st.mqtt_host) + "'>";
    page += "Port:<input name='port' value='" + String(st.mqtt_port) + "'>";
    page += "User:<input name='user' value='" + String(st.mqtt_user) + "'>";
    page += "Password:<input name='pass' value='" + String(st.mqtt_pass) + "'>";
    page += "Base Topic:<input name='base' value='" + String(st.base_topic) + "'>";
    page += "<button type='submit'>Save</button>";
    page += "</form>";
    page += "</body></html>";
    return page;
}

void webSetup(NetState& st, Preferences& prefs) {
    server.on("/", HTTP_GET, [&]() {
        server.send(200, "text/html", htmlPage(st));
    });

    server.on("/save", HTTP_POST, [&]() {
        if (server.hasArg("host"))
            strlcpy(st.mqtt_host, server.arg("host").c_str(), sizeof(st.mqtt_host));
        if (server.hasArg("port"))
            strlcpy(st.mqtt_port, server.arg("port").c_str(), sizeof(st.mqtt_port));
        if (server.hasArg("user"))
            strlcpy(st.mqtt_user, server.arg("user").c_str(), sizeof(st.mqtt_user));
        if (server.hasArg("pass"))
            strlcpy(st.mqtt_pass, server.arg("pass").c_str(), sizeof(st.mqtt_pass));
        if (server.hasArg("base"))
            strlcpy(st.base_topic, server.arg("base").c_str(), sizeof(st.base_topic));

        configSave(prefs, st);

        server.send(200, "text/html", "<h3>Saved! Rebooting...</h3>");
        delay(1000);
        ESP.restart();
    });

    server.begin();
}

// =========================
// WIFI + PORTAL
// =========================
void netBeginWithPortal(NetState& st, bool forcePortal) {
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.persistent(false);

    st.deviceMac = WiFi.macAddress();
    st.deviceMac.toUpperCase();

    String apName = "ESP32-TLM-" + st.deviceMac.substring(st.deviceMac.length() - 5);

    WiFiManager wm;
    wm.setConfigPortalTimeout(CFG_PORTAL_TIMEOUT_S);

    WiFiManagerParameter p_host("host", "MQTT host", st.mqtt_host, sizeof(st.mqtt_host));
    WiFiManagerParameter p_port("port", "MQTT port", st.mqtt_port, sizeof(st.mqtt_port));
    WiFiManagerParameter p_user("user", "MQTT user", st.mqtt_user, sizeof(st.mqtt_user));
    WiFiManagerParameter p_pass("pass", "MQTT pass", st.mqtt_pass, sizeof(st.mqtt_pass));
    WiFiManagerParameter p_base("base", "Base topic", st.base_topic, sizeof(st.base_topic));

    wm.addParameter(&p_host);
    wm.addParameter(&p_port);
    wm.addParameter(&p_user);
    wm.addParameter(&p_pass);
    wm.addParameter(&p_base);

    bool ok = forcePortal
        ? wm.startConfigPortal(apName.c_str())
        : wm.autoConnect(apName.c_str());

    if (!ok) ESP.restart();

    strlcpy(st.mqtt_host, p_host.getValue(), sizeof(st.mqtt_host));
    strlcpy(st.mqtt_port, p_port.getValue(), sizeof(st.mqtt_port));
    strlcpy(st.mqtt_user, p_user.getValue(), sizeof(st.mqtt_user));
    strlcpy(st.mqtt_pass, p_pass.getValue(), sizeof(st.mqtt_pass));
    strlcpy(st.base_topic, p_base.getValue(), sizeof(st.base_topic));
}

void netBegin(NetState& st) {
    netBeginWithPortal(st, false);
    configTime(0, 0, "pool.ntp.org", "time.google.com", "time.cloudflare.com");
}

// =========================
// TOPICS
// =========================
void netBuildTopics(NetState& st) {
    st.mqttClientId = "esp32-" + st.deviceMac;
    st.topicRoot = String(st.base_topic) + "/" + st.deviceMac;
    st.topicTelemetry = st.topicRoot + "/telemetry";
    st.topicStatus    = st.topicRoot + "/status";
    st.topicCmd       = st.topicRoot + "/cmd";
}

// =========================
// MQTT
// =========================
uint16_t netMqttPort(NetState& st) {
    long p = strtol(st.mqtt_port, nullptr, 10);
    if (p <= 0 || p > 65535) return 1883;
    return (uint16_t)p;
}

bool netHasAuth(NetState& st) {
    return strlen(st.mqtt_user) > 0;
}

void netEnsureMqtt(NetState& st, PubSubClient& mqtt) {
    if (mqtt.connected()) return;

    mqtt.setServer(st.mqtt_host, netMqttPort(st));
    mqtt.setKeepAlive(30);
    mqtt.setSocketTimeout(5);

    uint32_t start = millis();
    uint32_t backoff = 500;

    while (!mqtt.connected() && (millis() - start) < 6000) {
        bool ok = netHasAuth(st)
            ? mqtt.connect(st.mqttClientId.c_str(), st.mqtt_user, st.mqtt_pass, st.topicStatus.c_str(), 1, true, "offline")
            : mqtt.connect(st.mqttClientId.c_str(), st.topicStatus.c_str(), 1, true, "offline");

        if (ok) {
            mqtt.publish(st.topicStatus.c_str(), "online", true);
            return;
        }

        delay(backoff);
        backoff = min<uint32_t>(backoff * 2, 4000);
    }

    debugPrint(String("MQTT failed state=") + mqtt.state());
}

// =========================
// LOOP HANDLER
// =========================
void netLoop() {
    server.handleClient();
}