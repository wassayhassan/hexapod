# Hexapod V2

A six-legged robot controlled from a browser. Move the joystick to steer, push farther to increase cadence, and adjust stride and walking height while the robot moves. An ESP32 relays commands to a dual-core RP2040 that calculates angles for 18 servos.

[Watch the original robot walk](https://www.youtube.com/watch?v=NxHVkKnebJw&t=55s) · [Try the controller](#try-the-controller) · [Build the firmware](#build-the-firmware) · [Run the tests](#run-the-tests) · [V1 controller backup](https://github.com/wassayhassan/hexapod/tree/backup/v1)

> [!IMPORTANT]
> Both V2 firmwares compile and the host tests pass. **V2 has not been tested on the physical robot.** The video shows the earlier version. Use the V2 browser controller and both V2 firmwares together. V1 sends different commands.

## Try the controller

You can preview the joystick without a robot. From a terminal, run

```sh
git clone https://github.com/wassayhassan/hexapod.git
cd hexapod
python3 -m http.server 8000 --bind 127.0.0.1 --directory controller
```

Open [localhost:8000](http://localhost:8000/) and leave Bluetooth disconnected. Drag up, then up and right, then release. Look for **F → H → S**. Moving farther from center increases the displayed speed. Live power readings require hardware.

## How it walks

```text
Browser joystick  ── BLE ──▶  ESP32  ── UART ──▶  Servo2040  ──▶  18 servos
                  ◀──────── state and power ──────────┘
```

The front-right, middle-left and rear-right legs form one tripod. The other three legs follow half a cycle later. Each frame, the controller computes a foot position for every leg and solves for the three joint angles. A turn changes the sweep on each side.

| Component | What it does |
| --- | --- |
| [Browser controller](controller/index.html) | Maps pointer input to eight directions and sends a motion heartbeat every 100 ms. |
| [ESP32 bridge](esp32_bridge/esp32_bridge.ino) | Validates packets, forwards them at 115200 baud and requests a stop on BLE disconnect. |
| [Servo2040 firmware](hexapod-pico/hexapod.cpp) | Core 1 reads UART. Core 0 samples the servo rail and updates the servos every 15 ms nominally. |
| [Motion model](hexapod-pico/motion.h) | Implements the tripod gait, inverse kinematics, joint limits, startup sequence and motion timeout. |

## Controls and protocol

| Control | Behavior |
| --- | --- |
| Stand / Arm | Enables motion. The first rise from rest moves one tripod at a time over 60 frames. |
| Joystick | The inner 35% is neutral. Beyond it, cadence scales from 20% to 100%. Release to return from walking to standing. |
| Stride | 20–50 mm base sweep. The outside legs can sweep twice that distance in a blended turn. |
| Height | 35–43 mm downward foot offset during walking. Actual ground clearance depends on the chassis. |
| Stop & Disarm | Cancels walking and requires a new Stand / Arm command. Servos can remain energized. |
| Rest / Compact | Selects one of two stationary poses. |

Each BLE write carries one ASCII packet. The bridge appends a newline for UART. In `MF0753850`, `M` signals motion, `F` selects forward, `075` sets cadence to 75%, `38` sets height and `50` sets stride in millimeters.

| Direction | Left | Center | Right |
| --- | :---: | :---: | :---: |
| Forward | G | F | H |
| Neutral | L | T | R |
| Reverse | J | B | K |

`S` arms or stands, `T` ends a walk without arming, `X` disarms, `Z` selects rest and `C` selects compact. The Pico expires motion after 350 ms without a fresh motion packet. It sends state and power readings every 250 ms. The browser requests disarm after 900 ms without state updates.

## Build the firmware

Built using Pico SDK a1438dff, Pimoroni Pico 12b15d0b and Arduino ESP32 core 3.3.8. The Pico SDK and Pimoroni library are external dependencies. Adjust the paths if needed.

```sh
export PICO_SDK_PATH="$HOME/pico/pico-sdk"
export PIMORONI_PICO_PATH="$HOME/pico/pimoroni-pico"
cmake -S hexapod-pico -B build -DPICO_BOARD=pico -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 6
arduino-cli compile --fqbn esp32:esp32:esp32doit-devkit-v1 esp32_bridge
```

The Pico build generates `build/hexapod.uf2`. For the ESP32, open [the sketch](esp32_bridge/esp32_bridge.ino) with the DOIT ESP32 DEVKIT V1 board profile. Keep each board’s copy of `protocol.h` beside its source.

## Before operating

- Support the chassis so all six legs can swing freely. Have an independent power disconnect within reach. Verify the original servo calibration and rest position before enabling outputs. Software stop is not a physical emergency power cut.
- **Rail voltage only.** The board reads the regulated servo supply downstream of the buck converter. No individual cell or pack voltage is available. Use independent protection for the 2S pack. The software cannot detect a depleted pack while the regulator maintains output.
- The controller warns below 6.6 V. A continuous reading below 6.0 V for 300 ms latches the firmware off until reboot. These are provisional servo-rail values inherited from the old display, uncalibrated on hardware. Check the readings against a meter before relying on them. A lock disables servo pulses, which can let the chassis drop. It does not disconnect battery power. Correct the fault before restarting.
- Stop & Disarm cancels walking and returns to standing. A resting or compact robot holds that pose. Servos can stay energized. Escape, page hiding and focus loss also request disarm. Link loss triggers a stop from the bridge. If packets cease, the Pico independently expires motion after 350 ms. Select Stand / Arm to resume after disarm.
- The bridge retains the original BLE service and has no added user authentication. Use in a controlled area.

UART2 on the ESP32 uses GPIO17 TX and GPIO16 RX. UART1 on the Servo2040 uses GP20 TX and GP21 RX. The original setup crosses TX to RX and shares ground. The controller requires Web Bluetooth on localhost or HTTPS.

## Bench checks

1. Preview joystick directions and speed while offline. The inner 35% is neutral. Beyond that, speed scales from 20% to 100% of the original gait frequency. This is commanded cadence, not measured ground speed.
2. After both matching firmwares are installed, connect to Hexapod-ESP32. Confirm IDLE and compare the rail reading to a meter. Stand / Arm starts a staggered rise from the assumed rest position over 60 frames. Wait for READY.
3. Begin with 20 mm stride and 38 mm height. Check each direction briefly and release. The requested walking height is the downward foot offset (35–43 mm), not measured clearance. Stride is the base foot sweep (20–50 mm). On blended turns the outer side can sweep twice this distance. Changes apply during walking.
4. Verify Stop & Disarm, loss of focus and BLE disconnection while supported. Check that walking cannot resume without arming. The firmware switches targets on a frame boundary and limits joint changes to 3 degrees per frame. Physical stopping distance and latency are unmeasured.
5. Check rest, compact and return to stand. Validate the rail lockout separately using a controlled bench supply with the robot supported. Do not discharge the pack to test this.

## Run the tests

With a C++17 compiler and Node.js installed, run the following from the repository root.

```sh
sh tests/run.sh
```

The [test suite](tests/) checks 1,607,040 sampled leg targets across all eight directions and all selectable stride and height combinations. It also exercises timeouts, malformed packets, voltage lockout and controller behavior with simulated Bluetooth and serial connections. [Recorded results](tests/results.txt) cover software behavior only. Mechanical clearance, balance, current draw and physical stopping distance still need bench testing.

The root [index.html](index.html) mirrors [controller/index.html](controller/index.html) for existing links. After editing the controller, run `cp controller/index.html index.html` before testing.
