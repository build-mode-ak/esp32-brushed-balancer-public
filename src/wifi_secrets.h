// Your home Wi-Fi network, used with WIFI_JOIN_HOME_NETWORK 1 in config.h. Before you switch that on, replace
// "your-network" and the stars with your network's name and password. The ESP32 joins 2.4 GHz networks only.
//
// With the robot's own access point (WIFI_JOIN_HOME_NETWORK 0, the default) this file is not used.
//
// Once your real password is here, keep it out of your commits:
//   git update-index --skip-worktree src/wifi_secrets.h

#pragma once

#define WIFI_HOME_NAME     "your-network"
#define WIFI_HOME_PASSWORD "********"
