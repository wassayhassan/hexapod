# Hexapod · Web Bluetooth controller

[Watch the robot walk](https://www.youtube.com/watch?v=NxHVkKnebJw&t=55s) · [Read the controller source](./index.html)

A browser joystick steers a six-legged robot in eight directions and displays live voltage, current and power. The entire interface lives in one HTML file, with no build step.

## Try the joystick without a robot

```sh
git clone https://github.com/wassayhassan/hexapod.git
cd hexapod
python3 -m http.server 8000 --bind 127.0.0.1
```

Open [the controller](http://127.0.0.1:8000/) and leave Bluetooth disconnected. Drag straight up, then diagonally right, then release. The command display should change from `F` to `H` to `S`. Power readings stay blank until a device sends telemetry.

## How a drag becomes a step

```text
Browser joystick  ── BLE ──▶  ESP32  ── UART ──▶  RP2040  ──▶  18 servos
```

The browser chooses a direction and the robot handles the leg motion. On the robot, the RP2040 splits command handling and motion control across its two cores. Inverse kinematics converts foot positions into joint angles for each leg.

This repository contains the **browser controller**. The ESP32 and RP2040 firmware are separate.

## Connect compatible hardware

Use a Web Bluetooth browser such as Chrome or Edge on localhost or HTTPS. Select **Connect** and choose the ESP32 advertising the Nordic UART Service. The browser writes newline-terminated commands to RX and listens for notifications on TX.

| Joystick | Left | Center | Right |
| --- | :---: | :---: | :---: |
| Forward | `G` | `F` | `H` |
| Neutral | `L` | `S` | `R` |
| Backward | `J` | `B` | `K` |

- `vectorToCommand` divides the circle into eight 45° sectors. The inner 35% of travel is a stop zone.
- `maybeSend` skips repeated directions. Releasing the joystick requests `S`. The pose buttons send Stand (`S`), Rest (`Z`) and Compact (`C`).
- `handleTelemetry` parses messages such as `PWR:7.40,1.50,11.10` as volts, amps and watts. After three seconds without a fresh reading, the display dims the old values.

A disconnected browser cannot deliver a stop command. Test with the legs clear of the ground before operating the robot.
