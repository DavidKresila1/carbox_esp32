#include <Arduino.h>
#include <WiFi.h>

#include "core/App.h"

void factoryReset() {
    Serial.println("Factory reset: clearing all config...");
    
    WiFi.disconnect(true, true);

    delay(1000);
    ESP.restart(); // reboot into clean state
}

void setup() {
  appSetup();
}

void loop() {
  appLoop();
}