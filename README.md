# Grafito CANStepper

![Grafito CANStepper](https://raw.githubusercontent.com/Grafito-Innovations/grafito-canstepper/main/CANStepper.png)

Closed-loop stepper motor control over CAN. Each board carries an ESP32-C3,
a TMC2209 driver, an MT6701 14-bit magnetic encoder and a CAN transceiver;
up to 31 boards daisy-chain on one 1 Mbps bus and are driven from Python
through the USB port of any board on the chain.

```
├── canstepper/                              # Python package (grafito-canstepper)
├── firmware/GrafitoCANStepper_C3/           # node firmware (GCSP v1, fw 1.17)
├── firmware/GrafitoCANStepper_C3_CANopen/   # optional CiA 301/402 SKU (fw 2.1)
├── examples/                                # runnable examples + machine.toml
├── tests/                                   # pytest suite (runs on a software sim)
├── model_assets/                            # assembly render, PCB drawing, STEP CAD
└── docs/                                    # flashing, protocol, quickstart, CAD
```

> **Security warning: Wi-Fi OTA in GCSP 1.17.** Every board running GCSP
> 1.17 starts a Wi-Fi access point by itself at power-on, on every boot,
> whether or not you ever use Wi-Fi OTA:
>
> - SSID `Grafito-XXXX` (last four hex digits of the board's MAC address),
>   visible, 2.4 GHz channel 1.
> - Password `grafito123`. It is hard-coded, the same on every board, and
>   published in this repository.
> - `http://192.168.4.1/` serves an upload page, and `POST /ota` accepts a
>   new firmware image **without any authentication**. The only check is
>   that the file starts with the ESP image byte `0xE9`. Nothing checks that
>   the image is genuine Grafito firmware.
>
> Anyone within Wi-Fi range can join the access point and replace the
> firmware. Not using Wi-Fi OTA does **not** remove this exposure, because
> the access point starts at boot anyway, and 1.17 has no setting to turn it
> off. Deploy GCSP 1.17 only in controlled environments where this risk is
> understood and accepted. While any device is connected to the access point,
> the board also stops printing CAN frames on its USB port, so a host on that
> port gets no replies or telemetry until the Wi-Fi client disconnects.
> Planned fixes are listed under
> [Future improvements](#future-improvements-not-part-of-gcsp-117); none of
> them is part of 1.17.

## Product links

- **Shop / brochure:** [CANStepper Adapter Board](https://grafito.in/shop/products/canstepper-adapter-board/)
- **Amazon (India):** https://www.amazon.in/dp/B0H8XZ6V99
- **Docs:** https://docs.grafito.in
- **Board test station:** https://docs.grafito.in/dashboard
- **Mechanical CAD & drawings:** https://docs.grafito.in/docs/mechanical-cad
- **PyPI:** [grafito-canstepper](https://pypi.org/project/grafito-canstepper/)

CAD and brochure files in this repo (`model_assets/`):

| File | Description |
| --- | --- |
| `CANStepper.png` | Product photo (also at repo root) |
| `CANStepper_pinout.png` | Connector / pinout diagram |
| `CANStepper_multiaxis_can.png` | Multi-axis CAN bus demonstration |
| `CANStepper_V1_assembly.mp4` | V1 board assembly video (historical) |
| `CANStepper_V1_assembly_preview.jpg` | Preview frame for the V1 video |
| `CANStepper_test_station.png` | Board Test Station (after USB connect) |
| `CANStepper_block_diagram.png` | System block diagram |
| `CANStepper_V2_Assembly.webp` | V2 assembly render |
| `Drawing_CANStepper_V2.pdf` | V2 PCB mechanical drawing |
| `CANStepperV2_3D_PCB.step` | V2 PCB STEP |
| `CASING_MOUNT.step` | Casing / mount STEP |
| `Heat_Spreader.step` | Heat spreader STEP |
| `TMC2209 UART Stepper Driver - Heat_Sink.step` | TMC2209 heatsink STEP |
| `canstepper-brochure-v2.pdf` | Product brochure |

<img src="https://raw.githubusercontent.com/Grafito-Innovations/grafito-canstepper/main/model_assets/CANStepper_pinout.png" alt="CANStepper pinout" width="720" />

<img src="https://raw.githubusercontent.com/Grafito-Innovations/grafito-canstepper/main/model_assets/CANStepper_multiaxis_can.png" alt="CAN bus multi-axis demonstration" width="900" />

**V1 board assembly** (click the preview to play the video):

[![V1 board assembly](https://raw.githubusercontent.com/Grafito-Innovations/grafito-canstepper/main/model_assets/CANStepper_V1_assembly_preview.jpg)](https://github.com/Grafito-Innovations/grafito-canstepper/blob/main/model_assets/CANStepper_V1_assembly.mp4)

This clip is **version 1** of the same board. V1 used **three different
connector types**, which made cabling and crimping difficult. The current
production board is **V2**, with **JST 2.0** connectors throughout for easy
crimping.

> **Important — encoder magnet:** Fit a **diametrical** magnet on the motor
> shaft. The magnet polarity must be **radial**, not axial. An axial magnet
> will not produce a valid MT6701 angle and closed-loop control will fail.

After USB and Vin are connected, test the board in the
**[CANStepper Test Station](https://docs.grafito.in/dashboard)** — set the
node ID, enable the driver, jog, and check encoder / TMC / CAN telemetry.

<a href="https://docs.grafito.in/dashboard">
  <img src="https://raw.githubusercontent.com/Grafito-Innovations/grafito-canstepper/main/model_assets/CANStepper_test_station.png" alt="CANStepper Test Station" width="900" />
</a>

## Highlights

- **Layered Python API** — raw frames → `StepperNode` → `NodeGroup` →
  `Axis` (mm units via `rotation_distance`) → `DualMotorAxis` /
  `IndependentDualAxis` / `Cartesian` / `CoreXY` / `MotionGroup` →
  declarative `machine.toml`.
- **Safety scopes** — `node.estop()`, `group.estop()`, `bus.estop_all()`
  (single broadcast frame); e-stop is latched until re-enabled.
- **Homing** — physical endstop on IO8, sensorless (StallGuard), or
  set-zero; configurable current, backoff and timeout.
- **Closed loop** — firmware ≥1.12 plans a rest-to-rest **S-curve**
  trajectory with **velocity + acceleration feedforward** and a light
  tracking PID on the MT6701 encoder (optional encoder LUT). Firmware 1.17
  gives the PID full braking authority and keeps it steering through
  direction reversals. All motion limits are *configurable defaults*, never
  hard clamps.
- **Firmware updates without USB** — firmware ≥1.13 accepts a new
  application image over CAN (frame-level procedure in
  [docs/protocol.md](docs/protocol.md)); firmware ≥1.15 also accepts it over
  the Wi-Fi access point (see the security warning above).
- **On-bus leader/follower** — dual-motor gantries stay coupled with no
  host in the loop (`DualMotorAxis`).
- **Encoder-gated dual screws** — `IndependentDualAxis` commands both
  motors independently and **blocks the next pass until both encoders**
  are within mm tolerance of the target.
- **Simulator included** — `canstepper.sim.SimNetwork` implements the whole
  protocol in software; the test suite and the examples run without hardware.

## Install & first spin

```bash
pip install grafito-canstepper

# Development (from this directory):
# pip install -U pip setuptools && pip install -e ".[dev]"
```

```python
from canstepper import CANStepperBus

with CANStepperBus.serial("/dev/ttyACM0") as bus:
    print(bus.discover())
    node = bus.node(1)
    node.set_run_current(40).enable()
    node.move_to(360.0, blocking=True)
```

Continue with:

- [docs/flashing.md](docs/flashing.md) — Arduino IDE + arduino-cli (GCSP and CANopen)
- [docs/canopen.md](docs/canopen.md) — EDS/DCF, PLC enable, tune Kp/Ki/Kd/Ka
- [docs/quickstart.md](docs/quickstart.md) — first motion
- [docs/closed_loop_tuning.md](docs/closed_loop_tuning.md) — trapezoid + v_ff
- [docs/protocol.md](docs/protocol.md) — GCSP v1 wire protocol
- [docs/mechanical_cad.md](docs/mechanical_cad.md) — CAD, drawings, assembly video

G-code examples (from this directory):

```bash
PYTHONPATH=. python3 examples/gcode_cartesian.py /dev/ttyACM0 1 2
PYTHONPATH=. python3 examples/gcode_corexy.py /dev/ttyACM0 1 2
PYTHONPATH=. python3 examples/gcode_from_file.py examples/gcode/square.gcode
```

Homing examples (IO8 endstop, StallGuard sensorless, set-zero):

```bash
PYTHONPATH=. python3 examples/home_endstop.py /dev/ttyACM0 1 -1
PYTHONPATH=. python3 examples/home_sensorless.py /dev/ttyACM0 1 -1 60
PYTHONPATH=. python3 examples/home_set_zero.py /dev/ttyACM0 1
```

Belt axis (mm):

```bash
PYTHONPATH=. python3 examples/belt_move_mm.py /dev/ttyACM0 1 50 77.2 150
```

## Development

```bash
python3 -m pytest
```

Current GCSP firmware is **1.17** (S-curve + Ka + LUT, closed-loop braking
authority, PID active through reversals, CAN OTA and Wi-Fi OTA; motors off at
boot until `enable()`). Wire protocol is still GCSP v1 (`proto 1`): 1.17
only adds new command and telemetry IDs. The Python package version (0.2.3)
is separate from the firmware version; it uses only commands and telemetry
that 1.17 keeps unchanged, and it has no OTA client.

Optional **CANopen 2.1** is unchanged by the 1.17 update. It keeps the GCSP
1.12 motion code (it does not get the 1.17 closed-loop changes) and starts
no Wi-Fi access point. It lives in
`firmware/GrafitoCANStepper_C3_CANopen/` with `GrafitoCANStepper.eds` and
`GrafitoCANStepper_Node1.dcf` / `GrafitoCANStepper_Node2.dcf`
(FileRevision 2, identity `0x00020100`). Discard any older 2.0 EDS — it
will not import this board. Node 2 must be flashed with
`-DCO_FACTORY_NODE_ID=2`. See [docs/canopen.md](docs/canopen.md) and
**https://docs.grafito.in/docs/canopen**. PLC gains: 0x200F Kp, 0x2010 Ki,
0x2011 Kd, 0x201A Ka (REAL32). Do not mix GCSP and CANopen on one bus.

**How to flash (Arduino IDE + arduino-cli, GCSP and CANopen):**
[docs/flashing.md](docs/flashing.md) · https://docs.grafito.in/docs/flashing

Firmware builds with Arduino IDE or `arduino-cli` (ESP32C3 Dev Module, USB
CDC On Boot = Enabled, Partition Scheme = Default 4MB with spiffs, which the
OTA updates need). The GCSP 1.17 release binaries were built with esp32 core
**3.3.10**, **FastAccelStepper 1.2.7** and **TMC2209 10.1.1** (janelia-arduino).
**Apply Vin (5–24 V, typically 24 V) before upload** — USB-C is data only and
does not power the ESP32 for programming. CAN termination is **on by default**
(0 Ω jumper); remove that 0 Ω on mid-chain daisy-chain nodes.

```bash
arduino-cli compile --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc,PartitionScheme=default \
  firmware/GrafitoCANStepper_C3
arduino-cli upload -p /dev/ttyACM0 --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc,PartitionScheme=default \
  firmware/GrafitoCANStepper_C3
```

Prebuilt GCSP binaries, with SHA-256 checksums, are attached to
[GitHub Releases](https://github.com/Grafito-Innovations/grafito-canstepper/releases).
To flash them without compiling, see
[docs/flashing.md](docs/flashing.md#flash-a-prebuilt-release-no-compiling).

## Future improvements (not part of GCSP 1.17)

These address the Wi-Fi OTA limitation described at the top of this page.
They are planned work, not features of 1.17:

1. **Authentication for OTA uploads**: the board accepts a new image only
   from a client that proves it is authorised.
2. **Configurable Wi-Fi OTA enable/disable**: the access point stays off
   unless Wi-Fi OTA is deliberately turned on.
3. **Credential management**: no shared hard-coded password; per-board
   credentials that the owner can change.
4. **Firmware image validation**: the board checks that an uploaded image is
   genuine Grafito firmware before it boots it, beyond the current `0xE9`
   magic-byte check.
