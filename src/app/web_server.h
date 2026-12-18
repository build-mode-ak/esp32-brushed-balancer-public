// The web page of the robot: drive it, switch its controllers, tune it and watch it live from a phone or a PC.
//
// The robot serves the page itself (web/index.html). By default it opens its own access point:
//     1. connect to the network "balancer-XXXX", the password is on the robot's screen
//     2. open http://192.168.4.1
//
// The page keeps one WebSocket open. Live data goes to the page 20 times a second and commands come back. Wi-Fi and the
// server run on CPU core 0, away from the control loop on core 1.
//
// Do not rely on the page to stop the robot in an emergency: a radio link can drop at any moment. Use the button on the
// board or the power switch.

#pragma once

#include <Arduino.h>

// Starts Wi-Fi and the server in a task of their own. Call it while the motors are off: starting the radio holds the
// CPU for a few milliseconds.
void webBegin();

// How many pages are connected.
int webClients();
