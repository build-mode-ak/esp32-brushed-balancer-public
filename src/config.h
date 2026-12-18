// Everything that describes this particular robot: pins, mechanics, safety limits and the gains it starts with.
// If you build your own, this is the file to edit. The rest of the code takes its numbers from here.
//
// Units and signs, the same in the whole firmware:
//   angle      degrees      theta > 0: the body leans forward
//   rate       deg/s        omega_pitch > 0 while theta grows, omega_yaw > 0 in a left turn (seen from above)
//   distance   metres       x > 0: the robot has rolled forward
//   speed      m/s
//   command    percent      -100..100, the share of the battery voltage put on the motors; u > 0 drives forward
//
// If a sign comes out wrong on your robot, fix it where the signal is read or written: the `reversed` flags in
// drivers/motors.cpp and drivers/encoders.cpp, or the axes in estimation/attitude.cpp. Do not make a gain negative.

#pragma once

#include <Arduino.h>

// --- Pins (LilyGO / TTGO T-Display), see the wiring in README.md ---

// I2C bus of the MPU-6500. 4.7 kOhm pull-ups to 3.3 V on both lines.
constexpr int PIN_I2C_SDA = 21;
constexpr int PIN_I2C_SCL = 22;

// Two BTS7960 (IBT_2) motor drivers with two PWM inputs each, one per direction. They share the enable pin.
constexpr int PIN_MOTOR_EN         = 17;    // R_EN + L_EN of both modules, 10 kOhm to GND keeps it off at reset
constexpr int PIN_LEFT_MOTOR_RPWM  = 27;
constexpr int PIN_LEFT_MOTOR_LPWM  = 13;
constexpr int PIN_RIGHT_MOTOR_RPWM = 25;
constexpr int PIN_RIGHT_MOTOR_LPWM = 26;

// Hall encoders on the motor shafts. GPIO36-39 can only be inputs and have no internal pull resistors.
constexpr int PIN_LEFT_ENCODER_A  = 37;
constexpr int PIN_LEFT_ENCODER_B  = 38;
constexpr int PIN_RIGHT_ENCODER_A = 36;
constexpr int PIN_RIGHT_ENCODER_B = 39;

constexpr int PIN_BATTERY_SENSE = 32;       // the 3S pack through a 100 kOhm / 20 kOhm divider
constexpr int PIN_BUZZER        = 2;        // active buzzer, HIGH sounds it; this pin must be LOW at reset
constexpr int PIN_BUTTON_START  = 35;       // on the board, pressed = LOW: start and stop
constexpr int PIN_BUTTON_SELECT = 0;        // on the board, pressed = LOW: pick a setting, or ask for a test push

// --- Mechanics ---

constexpr float   WHEEL_RADIUS_M  = 0.0335f;    // 67 mm wheels
constexpr int32_t COUNTS_PER_TURN = 1320;       // encoder counts per turn of the wheel, every edge counted (x4)

// How far the robot rolls per encoder count: the wheel's circumference over the counts per turn, 0.16 mm.
constexpr float METERS_PER_COUNT = 2.0f * PI * WHEEL_RADIUS_M / COUNTS_PER_TURN;

// The back-EMF constant of the motor, measured at the wheel: volts per rad/s. A motor that turns at w rad/s works as a
// generator and puts MOTOR_KE * w volts against the battery. Only the rest of the voltage makes torque.
// To measure it, let a wheel run free at a few voltages and divide volts by rad/s.
constexpr float MOTOR_KE_V_S_RAD = 0.334f;

// (100 + 20) / 20 = 6 by the resistors' marking, 5.86 measured with a multimeter.
constexpr float BATTERY_DIVIDER = 5.86f;

// Below this the pack is switched off, not just low. When the board runs from USB, the pin still shows a few volts.
constexpr float NO_POWER_V = 6.0f;

// --- The control loop ---

// The IMU makes 500 samples a second and the loop runs once per sample.
constexpr int   IMU_RATE_HZ = 500;
constexpr float IMU_DT      = 1.0f / IMU_RATE_HZ;       // seconds per step

// The outer loops of the PID cascade run once in this many steps.
constexpr int SPEED_LOOP_EVERY    = 5;                  // 100 Hz
constexpr int POSITION_LOOP_EVERY = 25;                 // 20 Hz

// The LQR takes its speed from the last 40 ms of encoder travel. (The PID cascade's window is a parameter, v_win.)
constexpr float LQR_SPEED_WINDOW_MS = 40.0f;

// At 8 kHz the wheels start to turn at about half the command they need at 20 kHz. The BTS7960 takes up to 25 kHz.
constexpr uint32_t MOTOR_PWM_HZ   = 8000;
constexpr uint8_t  MOTOR_PWM_BITS = 11;                 // 2048 steps

// --- Safety ---

// After START the robot waits until it has been held this close to upright for 0.2 s. Only then do the motors come on,
// so a robot that lies on the floor never starts.
constexpr float START_WINDOW_DEG    = 5.0f;
constexpr int   START_DWELL_SAMPLES = IMU_RATE_HZ / 5;

// If no IMU sample has been read for this long, a hardware timer switches the motors off from its interrupt. It works
// even if the control task is stuck.
constexpr uint64_t EN_WATCHDOG_US = 5 * 1000000 / IMU_RATE_HZ;      // 5 samples, 10 ms

// Wi-Fi sometimes holds the CPU for a millisecond or two and a sample is missed. Cutting the motors for that would make
// the robot fall, so short gaps are ridden out while it balances. Longer ones, or many in a row, still cut.
constexpr uint32_t MISSED_SAMPLES_GAP_MAX   = 2;        // missed in one gap
constexpr uint32_t MISSED_SAMPLES_RUN_MAX   = 4;        // missed in a run of gaps
constexpr uint32_t MISSED_SAMPLES_RUN_STEPS = 50;       // gaps closer together than this (100 ms) make one run

// --- Wi-Fi and the web page ---

// 0: the robot opens its own access point, "balancer-XXXX". Connect to it and open http://192.168.4.1
// 1: the robot joins your home network; put the name and the password into src/wifi_secrets.h
#ifndef WIFI_JOIN_HOME_NETWORK
#define WIFI_JOIN_HOME_NETWORK 0
#endif

// The password of the access point, 8 characters or more. If it is empty, the board makes up its own at the first
// start, keeps it in flash and shows it on the screen.
constexpr char WIFI_AP_PASSWORD[] = "";

// Whether the page may start the robot (it asks for a confirmation first). With false only the button on the board
// starts it. Stopping and driving always work from the page.
constexpr bool WEB_START_ALLOWED = true;

// --- Default settings ---
//
// These fit one robot: 1.03 kg, centre of mass 68 mm above the axle, 67 mm wheels, JGB37-520 motors, a 3S pack. Another
// build needs its own values, see "Tuning your own robot" in README.md.
//
// All of them can be changed while the robot runs, and a changed value is kept in flash. The value in flash wins over
// this file: after editing a default here, press "Restore the built-in settings" on the web page.

// PID cascade, angle loop (500 Hz)
constexpr float DEFAULT_KP        = 30.0f;      // % per degree of tilt error
constexpr float DEFAULT_KI        = 30.0f;      // % per degree-second
constexpr float DEFAULT_KD        = 0.3f;       // % per deg/s of tilt rate
constexpr float DEFAULT_THETA_REF = 0.3f;       // deg: what theta reads when this robot is in balance

// PID cascade, speed loop (100 Hz)
constexpr float DEFAULT_KV        = 7.0f;       // degrees of lean per m/s of speed error
constexpr float DEFAULT_KVI       = 1.0f;       // degrees of lean per metre
constexpr float DEFAULT_THETA_MAX = 6.0f;       // deg: the most this loop may lean the body
constexpr float DEFAULT_V_WIN     = 200.0f;     // ms: the speed is averaged over this window

// PID cascade, position loop (20 Hz)
constexpr float DEFAULT_KX        = 1.5f;       // m/s per metre of position error
constexpr float DEFAULT_V_MAX     = 0.1f;       // m/s: the fastest way back to the point

// Limits
constexpr float DEFAULT_U_MAX     = 100.0f;     // %: the largest command
constexpr float DEFAULT_FALL      = 25.0f;      // deg: beyond this tilt the robot has fallen

// The test push: a short pulse on top of the command, the same for every controller
constexpr float DEFAULT_KICK_U    = 60.0f;      // %
constexpr float DEFAULT_KICK_MS   = 100.0f;     // ms

// Driving and turning
constexpr float DEFAULT_DRIVE_V_MAX = 0.49f;    // m/s: top speed
constexpr float DEFAULT_DRIVE_ACC   = 0.4f;     // m/s^2
constexpr float DEFAULT_W_MAX       = 90.0f;    // deg/s: top turn rate
constexpr float DEFAULT_W_ACC       = 120.0f;   // deg/s^2
constexpr float DEFAULT_DRIVE_HOLD  = 500.0f;   // ms without a command before the robot stops by itself
constexpr float DEFAULT_K_YAW       = 0.05f;    // heading: % per encoder count of error
constexpr float DEFAULT_K_WFF       = 0.4f;     // heading: % per deg/s of turn rate asked for (feedforward)
constexpr float DEFAULT_TURN_LIMIT  = 30.0f;    // %: the most that turning may take off one wheel and add to the other
constexpr float DEFAULT_B_EFF       = 0.171f;   // m: the distance between the tyres' contact points
constexpr float DEFAULT_IMU_ROLL    = 1.4f;     // deg: how far the IMU is rolled about the robot's forward axis

// LQR, computed by tools/lqr_design.py and explained in controllers/lqr.h and lqr.cpp
constexpr float DEFAULT_K_TH      = 22.598f;    // % per degree of tilt
constexpr float DEFAULT_K_OM      = 1.792f;     // % per deg/s of tilt rate, while the motors pull
constexpr float DEFAULT_K_OM_LO   = 1.324f;     // the same while they pull nothing
constexpr float DEFAULT_K_X       = 464.825f;   // % per metre of position error
constexpr float DEFAULT_K_V       = 508.596f;   // % per m/s of speed error
constexpr float DEFAULT_K_I       = 89.715f;    // % per metre-second
constexpr float DEFAULT_X_LIM     = 0.1f;       // m: a larger position error counts as this much
constexpr float DEFAULT_LQR_V_TC  = 150.0f;     // ms: slower motion is measured by the encoders, quicker by the IMU
constexpr float DEFAULT_MOM_A     = 17.755f;    // ms: the two constants of the robot's angular momentum
constexpr float DEFAULT_MOM_B     = 8.819f;     // degree-seconds per m/s
constexpr float DEFAULT_LQR_LOAD  = 16.0f;      // %: from this pull of the motors on, k_om counts in full
constexpr float DEFAULT_LQR_HOLD  = 150.0f;     // ms: how long it stays up after the motors let go
constexpr float DEFAULT_LQR_VFF   = 1.0f;       // the share of the back-EMF added to the command while driving
constexpr float DEFAULT_LQR_FB    = 18.0f;      // deg from theta_ref: beyond this the PID cascade takes over

// Neural network: the PID cascade takes over when one of these is exceeded
constexpr float DEFAULT_NN_FB     = 12.0f;      // deg from theta_ref
constexpr float DEFAULT_NN_DU     = 2.0f;       // %: how far its command may be from the LQR's...
constexpr float DEFAULT_NN_DU_MS  = 50.0f;      // ms: ...and for how long
