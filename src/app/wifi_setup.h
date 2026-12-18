// Brings Wi-Fi up: the robot's own access point, or a home network (WIFI_JOIN_HOME_NETWORK in config.h).

#pragma once

#include <Arduino.h>

struct WifiInfo {
    bool started;           // the network is up
    bool accessPoint;       // the robot's own network, not a home network it has joined
    char network[33];       // its name
    char password[24];      // of the robot's own network; empty in a home network
    char address[16];       // the robot's IP address
};

void wifiStart();

// Asks for the home network again if it has been lost for a while. Call it regularly. With the robot's own access point
// it does nothing.
void wifiKeepJoined(uint32_t nowMs);

// For the screen. Any task may call it.
void wifiGetInfo(WifiInfo &info);
