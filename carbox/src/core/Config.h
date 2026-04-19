#pragma once
#include <Arduino.h>

#define GPS_RX 16
#define GPS_TX 17
#define GPS_BAUD 9600

#define CAN_CS 5
#define CAN_BAUD 500000
#define MCP_OSC MCP_8MHZ

#define PRINT_INTERVAL 1000
#define MQTT_INTERVAL 1000

#define OBD_RESPONSE_TIMEOUT 300
#define FAST_TICK_MS 140
#define SLOW_TICK_MS 1000
#define DISCOVERY_TICK_MS 250

#define STALE_MS 6000

#define CFG_PORTAL_TIMEOUT_S 180
#define WIFI_OUTAGE_PORTAL_MS 60000

#define DEBUG true