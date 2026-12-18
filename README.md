# Self-balancing robot on brushed DC motors

A two-wheel robot on an ESP32. It can balance in three ways: with three PID loops, with an LQR, and with a small neural
network. All three are computed all the time, and you can switch between them while the robot stands. If the LQR or the
network gets into trouble, the PID takes over.

The robot has its own Wi-Fi network and web page. From a phone or a PC you can start it, drive it, change the settings
and watch live charts.

![The robot](docs/images/robot.jpg)

- [Parts](#parts)
- [Wiring](#wiring)
- [Build and upload](#build-and-upload)
- [Check the signs](#check-the-signs)
- [Using the robot](#using-the-robot)
- [Reading the code](#reading-the-code)
- [Tuning your own robot](#tuning-your-own-robot)
- [If it does not start](#if-it-does-not-start)

## Parts

| Part | Notes |
|---|---|
| LilyGO / TTGO T-Display | the one with the original ESP32, not the T-Display-S3: the pins differ |
| MPU-6500 module | accelerometer and gyroscope, I2C address 0x68 |
| 2 x BTS7960 motor driver | sold as IBT_2, one per motor |
| 2 x JGB37-520 gear motor with encoder | 12 V, 333 rpm, with 67 mm wheels |
| LM2596 step-down module | makes 5 V for the board |
| 3S 18650 pack with a BMS | 12.6 V when full |
| Toggle switch | between the pack and everything else |
| Active buzzer | the kind that sounds on a steady voltage |
| Resistors | 2 x 4.7 kOhm, 10 kOhm, 20 kOhm, 100 kOhm |

My robot weighs 1.03 kg, and its centre of mass is 68 mm above the wheel axle.

## Wiring

![Wiring diagram](docs/images/wiring.png)

There is also a [PDF](docs/wiring.pdf) for zooming in. The T-Display is drawn from the side of its display, with the USB
connector at the bottom.

| Signal | GPIO | Notes |
|---|---|---|
| I2C SDA / SCL | 21 / 22 | 4.7 kOhm from each to 3.3 V |
| EN of both motor drivers | 17 | R_EN and L_EN of both modules, 10 kOhm to GND |
| Left driver RPWM / LPWM | 27 / 13 | |
| Right driver RPWM / LPWM | 25 / 26 | |
| Left encoder A / B | 37 / 38 | |
| Right encoder A / B | 36 / 39 | |
| Battery voltage | 32 | 100 kOhm from the pack (after the switch), 20 kOhm to GND |
| Buzzer | 2 | the other leg to GND |
| START button | 35 | on the board |
| SELECT button | 0 | on the board |
| Not used | 12, 15, 33 | |

The pins are set at the top of `src/config.h`.

The pack goes through the switch to B+ of both drivers and to the input of the LM2596. The LM2596 feeds the 5V pin of
the board. The IMU, the encoders and the logic side of the drivers (VCC) run from the board's 3.3 V. All grounds are
connected.

Things that can break the board:

- Set the LM2596 to 5.0 V with a multimeter *before* you connect the board. New modules can give any voltage.
- The encoder and the motor share one cable with six wires, and the colours differ between sellers. Find the two motor
  wires with a multimeter first. If 12 V gets to an encoder pin, the ESP32 is dead.
- Power the encoders from 3.3 V, not 5 V. Their outputs go straight to the ESP32.
- Do not connect the 3S pack to the battery connector of the T-Display. That one is for a single cell.
- Use thick wires between the pack, the drivers and the motors. There is no fuse in my robot, only the BMS of the pack.
  A fuse is a good idea.

Things that are easy to miss:

- The 10 kOhm resistor on EN keeps the motors off while the ESP32 starts and its pins float. Do not leave it out.
- GPIO12 must be low at reset, otherwise the board does not boot. GPIO2 must be low or free at reset, otherwise you
  cannot upload. A buzzer to GND is fine there, a pull-up is not.
- GPIO36 to 39 have no pull-up resistors inside. My encoder boards work without extra ones. If an output of yours does
  not hold a steady level, add 10 kOhm from it to 3.3 V.
- The IMU needs only VCC, GND, SDA and SCL. It stands on its edge: X points up, Y forward and Z to the left. The axes
  are printed on the module.

## Build and upload

You need [PlatformIO](https://platformio.org/).

```
pio run                  build
pio run -t upload        upload over USB
pio device monitor       serial log, 115200 baud
```

The version of the platform is fixed in `platformio.ini`. The code uses the timer, PWM and pulse counter functions of
Arduino core 2.0.17, and they were changed in 3.x.

## Check the signs

If one motor or encoder is reversed, the robot does not balance a little worse: it throws itself over at once. So check
this on a new build before you put it on the floor. It takes a few minutes.

With the motors off (the screen says `IDLE`):

1. Lean the robot forward. The tilt at the top right of the screen must grow, and fall when you lean it back.
2. Roll the robot forward by half a metre. `x` on the screen must grow by about as much. The middle line of the screen
   changes every two seconds, wait for `wheels L ... R ...`: both numbers must have grown.
3. Turn the left wheel alone by one full turn. Only `L` must change, by about 1320. If you get another number, put it
   into `COUNTS_PER_TURN` in `src/config.h`.

Do not press SELECT here, or the wheels will change a setting.

Now the motors, *with the wheels off the floor*:

1. Set `u_max` to 20 on the web page. It is in the group "Limits".
2. Hold the robot by its body, press START and lean it forward by two or three degrees.
3. After a moment the motors start. Both wheels must turn forward. They speed up and do not stop, which is normal in the
   air. Press START again to switch them off.
4. Set `u_max` back to 100.

Use PID for this. The LQR and the network give up in the air after a moment and hand over to the PID.

| If | Then |
|---|---|
| the tilt has the wrong sign | turn the IMU module, or change the axes in `src/estimation/attitude.cpp` |
| a wheel count falls when the robot rolls forward | swap A and B of that encoder, or change its `reversed` flag in `src/drivers/encoders.cpp` |
| the left wheel changes `R` | the two encoders are swapped |
| a wheel turns backward | swap the two wires of that motor, or change its `reversed` flag in `src/drivers/motors.cpp` |

Never fix a sign by making a gain negative.

## Using the robot

Switch it on and leave it still for a second, so that the gyroscope can find its zero. Press START and let go of the
button. Hold the robot upright: after three beeps the motors come on, and you can let go. Keep a hand near it the first
few times, and keep it away from stairs and table edges.

| Button | Robot is idle | Robot is balancing |
|---|---|---|
| START | starts it | stops it at once |
| SELECT | picks a setting, then turn a wheel by hand to change it | gives a test push after two seconds |

| Sound | Meaning |
|---|---|
| three short beeps | the robot is about to start |
| two short beeps | a test push is coming |
| two long beeps | PID balances the robot now |
| five very short beeps | LQR |
| three medium beeps | neural network |
| three long beeps | the IMU has failed, restart the robot |

### The web page

Join the Wi-Fi network `balancer-XXXX` and open `http://192.168.4.1`. The password is on the robot's screen. The network
has no internet, so a phone may ask whether to stay connected.

You can drive with the arrow keys or W A S D, with the round pad on the page, or with a gamepad. If the connection is
lost, the robot stops driving and stays where it is. It does not switch the motors off, because then it would fall.

Wi-Fi can always drop out, so do not rely on the STOP button of the page. The button on the board always works.

Browsers allow a gamepad only on local pages. To use one, connect the PC to the robot's network, run `python
tools/page_preview.py` and open `http://localhost:8080/?robot=192.168.4.1`.

### Joining your home network

Out of the box the robot opens its own network, as above. It can join your home Wi-Fi instead, but first it needs the
name and the password of your network. `src/wifi_secrets.h` holds `your-network` and a password of stars, and the robot
cannot join anything with those.

1. In `src/wifi_secrets.h`, put your network's name into `WIFI_HOME_NAME` and its password into `WIFI_HOME_PASSWORD`.
   The ESP32 joins 2.4 GHz networks only.
2. In `src/config.h`, set `WIFI_JOIN_HOME_NETWORK` to 1.
3. Build and upload.

The screen shows your network's name, then `joined`, then the address of the page, such as `http://192.168.1.57`. Open
it from a PC or a phone on the same network.

If you keep the code in git, do not commit your password. This makes git leave your copy of the file alone:

```
git update-index --skip-worktree src/wifi_secrets.h
```

## Reading the code

Start with `balancerStep()` in `src/control/balancer.cpp`. It runs 500 times a second and goes from the sensor to the
motors:

```
IMU sample -> tilt -> safety checks -> speed and position -> PID, LQR, network -> the chosen one drives the motors
```

| Folder | What is in it |
|---|---|
| `src/config.h` | pins, sizes and gains of this robot |
| `src/wifi_secrets.h` | the name and the password of your home Wi-Fi, see [above](#joining-your-home-network) |
| `src/drivers/` | IMU, motors, encoders, battery, buzzer, display |
| `src/estimation/` | tilt and speed from the sensors |
| `src/controllers/` | PID, LQR and neural network |
| `src/control/` | the control loop, driving, safety, switching between the controllers |
| `src/app/` | settings, screen, buttons, Wi-Fi, web server |
| `web/index.html` | the web page |
| `tools/` | Python scripts for the PC |

The header of each controller explains its formula:

- `pid_cascade.h`: the position loop asks for a speed, the speed loop asks for a lean, the angle loop drives the motors.
- `lqr.h`: one weighted sum of tilt, tilt rate, position and speed. The gains come from a model of the robot
  (`tools/lqr_design.py`).
- `neural_net.h`: 5 inputs, two layers of 16, one output. It was trained to copy the LQR (`tools/nn_train.py`).

## Tuning your own robot

The gains in `src/config.h` are for my robot. If yours is built the same way, try them as they are. Otherwise start with
the PID and tune one loop at a time. You can change all the settings on the web page while the robot stands.

First the sizes: wheel radius, encoder counts per turn and `BATTERY_DIVIDER` in `src/config.h`, and the distance between
the wheels, `b_eff`. For `BATTERY_DIVIDER`, compare the voltage on the screen with a multimeter. Set `imu_roll` to 0: my
IMU sits slightly crooked and yours may not. If the tilt jumps when the robot spins on the spot, change it until it does
not.

Then `theta_ref`, the angle where the robot is in balance. Hold it where it does not want to fall to either side and
read the tilt.

### PID

Set `k_th` to 0. This switches off the LQR and the network, which are made for my robot.

1. Set `ki`, `kv`, `kvi` and `kx` to 0. Raise `kp` until the robot holds itself up and starts to swing. It will roll
   away, so walk along with it.
2. Raise `kd` until the swinging stops. If the motors buzz, it is too much.
3. Raise both a little more while the robot stays calm, then add `ki`.
4. Raise `kv` until the robot does not roll away any more after a push, then add a little `kvi`. If it begins to swing
   slowly, lower `kv` or make `v_win` longer.
5. Raise `kx` until the robot comes back to its place. Too much makes it run past the place and back.

The PUSH button gives the same push every time. It is the best way to compare two settings: look at the chart to see how
far the robot leans and how quickly it comes back.

### LQR

Measure your robot as described at the top of `tools/robot_model.py`: its mass, its centre of mass, how it swings on a
rod and a few things about the motors. Put the numbers there and run:

```
python tools/lqr_design.py check           does the model behave like your robot?
python tools/lqr_design.py gains           the gains for the web page or src/config.h
python tools/lqr_design.py simulate        a test push, PID and LQR side by side
```

Type the gains in on the web page, start with PID and switch to LQR while the robot stands, with a hand near it. If it
is too soft or too nervous, change `--rho`: a smaller number makes it stiffer. If the gears rattle while it stands
still, lower `k_om_lo`.

### Neural network

The network copies one set of LQR gains. After you change them it has to be trained again, and until then its button
stays grey. You need numpy, and it takes a few minutes:

```
python tools/nn_train.py train --k K_TH,K_OM,K_X,K_V,K_I --k-om-lo X --mom-a X --mom-b X
python tools/nn_train.py check tools/weights/balancer_nn.json
```

Then build and upload again, because the weights are a part of the firmware.

### Settings in flash

Changed settings are kept in flash and win over `src/config.h`. If you edit a gain in the file and nothing changes,
press "Restore the built-in settings" on the web page.

To record a run for your own analysis, use `python tools/record.py`. It writes the same data that the charts show to a
CSV file, 100 rows a second.

## If it does not start

| The robot says | What to do |
|---|---|
| `keep still: gyro bias` or `keep still 1 s` | leave it alone for a second |
| `battery off` | switch the pack on, USB alone does not feed the motors |
| `ARMED`, and nothing happens | hold it upright, within 5 degrees |
| `IMU`, `IMU silent` or `IMU lost` | check the four wires of the IMU |
| `IMU fault` and three long beeps | restart it. If it comes back, look for a loose wire or a weak 3.3 V |
| `samples missed` | the control loop was held up. Restart it, and see the numbers at the bottom of the web page |
| LQR or NN is grey | the gains are 0, or the network was trained for other gains |

## License

[BSD Zero Clause](LICENSE): do what you like with it, no need to mention me. There is no warranty.
