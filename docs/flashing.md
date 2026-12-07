# Flashing firmware

Step-by-step upload for a Grafito CANStepper board (ESP32-C3). Pick **one**
sketch per board. **Do not mix GCSP and CANopen on the same CAN bus** — the
ID maps collide.

| Sketch | Version | When to use |
| --- | --- | --- |
| `firmware/GrafitoCANStepper_C3` | **GCSP 1.17** | Python (`grafito-canstepper`), G-code, Test Station |
| `firmware/GrafitoCANStepper_C3_CANopen` | **CANopen 2.1** | PLC that imports an EDS / DCF |

Public docs: **https://docs.grafito.in/docs/flashing**  
Firmware downloads: **https://docs.grafito.in/docs/firmware**  
Prebuilt GCSP binaries + SHA-256 checksums: **https://github.com/Grafito-Innovations/grafito-canstepper/releases**  
Source: **https://github.com/Grafito-Innovations/grafito-canstepper**

> **Security warning: GCSP 1.17 starts a Wi-Fi access point at every boot.**
> As soon as GCSP 1.17 is flashed, the board raises the access point
> `Grafito-XXXX` (visible, channel 1) with the hard-coded password
> `grafito123`, the same on every board. `http://192.168.4.1/` then accepts a
> firmware upload (`POST /ota`) **without authentication**; the only check is
> the ESP image byte `0xE9`. Anyone within Wi-Fi range can replace the
> firmware. Not using Wi-Fi OTA does **not** remove this exposure, because the
> access point starts at boot anyway, and 1.17 has no setting to turn it off.
> Deploy GCSP 1.17 only in controlled environments where this risk is
> understood and accepted. Details: [section 8](#8-firmware-updates-without-usb-ota).
> CANopen 2.1 does not start a Wi-Fi access point.

## 1. Power and USB (do this first)

USB-C on this board is **data only**. It does **not** power the ESP32 for
programming.

1. Apply **Vin 5–24 V** (typically **24 V**) to the power / CAN connector.
2. Then plug USB-C into the host.
3. Keep Vin connected for the whole compile + upload. If Vin drops, the port
   disappears and the flash fails.

Do **not** hold a HOME switch closed at power-on. GPIO8 is a strapping pin:
if it is held LOW at reset, the C3 can enter download boot and look “dead”.
Leave HOME open (pin HIGH) until the board has booted.

## 2. Host tools (once per computer)

### Option A — Arduino IDE 2 (GUI)

1. Install [Arduino IDE 2](https://www.arduino.cc/en/software).
2. **File → Preferences → Additional boards manager URLs**, add:

   ```
   https://espressif.github.io/arduino-esp32/package_esp32_index.json
   ```

3. **Boards Manager:** install **esp32** by Espressif Systems, version
   **3.3.10**.
4. **Library Manager:** install
   - **FastAccelStepper** (gin66), version **1.2.7**
   - **TMC2209** (janelia-arduino / Peter Polidoro), version **10.1.1**

These are the versions the GCSP 1.17 release binaries were built with
(Arduino IDE: pick the version in the drop-down next to **Install**).

### Option B — arduino-cli

```bash
curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh | sh
export PATH="$HOME/bin:$PATH"

arduino-cli config init
arduino-cli config add board_manager.additional_urls \
  https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli core update-index
arduino-cli core install esp32:esp32@3.3.10
arduino-cli lib install "FastAccelStepper@1.2.7"
arduino-cli lib install "TMC2209@10.1.1"
```

`arduino-cli core list` and `arduino-cli lib list` show what is installed.

On Debian/Ubuntu, add your user to `dialout` (log out and back in once):

```bash
sudo usermod -aG dialout "$USER"
```

## 3. Board settings (both IDE and CLI)

| Setting | Value |
| --- | --- |
| Board | **ESP32C3 Dev Module** |
| USB CDC On Boot | **Enabled** |
| Upload Speed | 921600 (drop to 115200 if uploads flake) |
| Flash Size | 4 MB (default) |
| Partition Scheme | **Default 4MB with spiffs (1.2MB APP/1.5MB SPIFFS)** (default; GCSP OTA needs its two app slots) |
| Port | Linux `/dev/ttyACM0`, macOS `/dev/cu.usbmodem*`, Windows `COMx` |

**Arduino IDE:** **Tools → Board → esp32 → ESP32C3 Dev Module**, then
**Tools → USB CDC On Boot → Enabled**, check **Tools → Partition Scheme**,
then **Tools → Port**.

**FQBN** used by `arduino-cli`:

```
esp32:esp32:esp32c3:CDCOnBoot=cdc,PartitionScheme=default
```

Find the port after Vin + USB are connected:

```bash
# Linux
ls /dev/ttyACM* /dev/ttyUSB*

# macOS
ls /dev/cu.usbmodem*

# Windows (PowerShell)
Get-CimInstance Win32_SerialPort | Select-Object DeviceID, Name
```

If two ACM devices appear, pick the CDC serial port (the one that shows the
boot banner at 115200). Opening that port **resets** the ESP32-C3 — wait for
the banner before talking to the board.

## 4. Flash GCSP 1.17 (Python / Test Station)

Arduino requires the folder name to match the `.ino` name. In this repo that
is already `firmware/GrafitoCANStepper_C3/GrafitoCANStepper_C3.ino`.

### Arduino IDE

1. **File → Open** `firmware/GrafitoCANStepper_C3/GrafitoCANStepper_C3.ino`.
2. Confirm board / CDC / port from the table above.
3. Click **Upload**. Wait until you see “Hard resetting via RTS pin…”.
4. **Tools → Serial Monitor**, 115200 baud.

### arduino-cli

From the repository root:

```bash
arduino-cli compile --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc,PartitionScheme=default \
  firmware/GrafitoCANStepper_C3
arduino-cli compile --upload -p /dev/ttyACM0 \
  --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc,PartitionScheme=default \
  firmware/GrafitoCANStepper_C3
```

Windows: replace `-p /dev/ttyACM0` with `-p COM5` (your port).

### GCSP 1.17 boot banner

The 1.17 sketch prints these lines at boot, in this order. Values in
`<angle brackets>` depend on the board and its saved settings; the
`HOME nvs` values shown are what a default build forces at every boot.

```
# GrafitoCANStepper fw 1.17 proto 1
# HOME pin GPIO8 INPUT_PULLUP raw=HIGH (strapping: keep HIGH at power-on)
# HOME nvs enable=1 active_high=1 action=1
# LUT: valid=<0|1> enabled=<0|1> peak_INL=<deg> deg
# POWER: enable_on_boot=0 hold<=<n> run<=<n> standstill=freewheel (fw 1.9)
# MT6701 SSI mode=3 encoder-loss-filter=25ms
# MT6701 raw=0x<frame> angle=<deg> deg
# CAN started (1 Mbps)
# WiFi OTA SoftAP Grafito-<XXXX>  pass grafito123  http://192.168.4.1/  ok
```

The last line is the Wi-Fi access point that 1.17 starts at every boot (see
the security warning at the top of this page and
[section 8](#8-firmware-updates-without-usb-ota)). After the banner, a
`# HOME gpio8_raw=… logical_active=…` line appears whenever the HOME input
changes state, including once right after boot if it reads active.

Build option: compiling with `-DGCSP_KEEP_MACHINE_NVS` (for example
`--build-property "compiler.cpp.extra_flags=-DGCSP_KEEP_MACHINE_NVS"`) stops
the boot code from overwriting the saved endstop, hold/run current and
standstill settings, for tuned multi-axis machines. The release binaries are
built without it.

### Flash a prebuilt release (no compiling)

Each [GitHub Release](https://github.com/Grafito-Innovations/grafito-canstepper/releases)
of GCSP firmware carries four files for the ESP32-C3, plus `SHA256SUMS.txt`:

| Flash address | File (GCSP 1.17) |
| --- | --- |
| `0x0` | `GrafitoCANStepper_C3_gcsp1.17.bootloader.bin` |
| `0x8000` | `GrafitoCANStepper_C3_gcsp1.17.partitions.bin` |
| `0xe000` | `boot_app0.bin` |
| `0x10000` | `GrafitoCANStepper_C3_gcsp1.17.bin` (application; also the OTA image) |

Check the downloads, then write all four files in one go. This is the same
set of files and addresses that an Arduino IDE upload writes, and it works for
a brand-new blank board as well as for a board that already runs GCSP:

```bash
sha256sum -c SHA256SUMS.txt          # every line must say OK

pip install esptool                  # esptool v5 (v4 uses write_flash / --flash_mode ...)
esptool --chip esp32c3 --port /dev/ttyACM0 --baud 921600 \
  --before default-reset --after hard-reset write-flash -z \
  --flash-mode keep --flash-freq keep --flash-size keep \
  0x0     GrafitoCANStepper_C3_gcsp1.17.bootloader.bin \
  0x8000  GrafitoCANStepper_C3_gcsp1.17.partitions.bin \
  0xe000  boot_app0.bin \
  0x10000 GrafitoCANStepper_C3_gcsp1.17.bin
```

Browser alternative: [ESP Tool](https://espressif.github.io/esptool-js/)
(Chrome / Edge) at 115200 baud, with the same four address / file pairs.

**Do not erase the flash** (no `erase-flash`, no "Erase all" option). The
saved node ID, tuning and encoder LUT live in the NVS area (`0x9000`), which
the four files above do not touch; erasing deletes them.

Motors stay **off** until the host calls `enable()` (fw ≥1.9). Continue with
[quickstart.md](quickstart.md) or the
[Test Station](https://docs.grafito.in/dashboard).

GCSP node ID is stored in NVS and **survives a reflash**. Default is **1**.
Change it from Python (`node.set_node_id(n)` then `save_config()`), then
power-cycle. Do this **before** putting two boards on one CAN bus.

## 5. Flash CANopen 2.1 (PLC)

Flash the **folder**, not a lone `.ino`. The sketch includes `canopen_stack.h`.

```
firmware/GrafitoCANStepper_C3_CANopen/
  GrafitoCANStepper_C3_CANopen.ino
  canopen_stack.h
  GrafitoCANStepper.eds
  GrafitoCANStepper_Node1.dcf
  GrafitoCANStepper_Node2.dcf
```

Same board settings as GCSP (ESP32C3 Dev Module, USB CDC On Boot Enabled,
FastAccelStepper + TMC2209).

### Factory node 1 (default)

```bash
arduino-cli compile --upload -p /dev/ttyACM0 \
  --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc \
  firmware/GrafitoCANStepper_C3_CANopen
```

Heartbeat COB-ID is `0x701`. Import `GrafitoCANStepper.eds`, then
`GrafitoCANStepper_Node1.dcf` if the PLC wants a commissioned instance.

### Factory node 2 (customer PLC pack)

If the PLC imports **`GrafitoCANStepper_Node2.dcf`**, the board **must** be
node 2. Heartbeat `0x702`, SDO `0x602` / `0x582`, RPDO1 `0x202`, TPDO1 `0x182`.

**arduino-cli:**

```bash
arduino-cli compile --upload -p /dev/ttyACM0 \
  --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc \
  --build-property "compiler.cpp.extra_flags=-DCO_FACTORY_NODE_ID=2" \
  firmware/GrafitoCANStepper_C3_CANopen
```

**Arduino IDE:** at the **top** of `GrafitoCANStepper_C3_CANopen.ino` (before
the `#ifndef CO_FACTORY_NODE_ID` block), add:

```cpp
#define CO_FACTORY_NODE_ID 2
```

Then Upload. Revert that line before flashing a node-1 board.

### Healthy CANopen banner (node 2)

```
# GrafitoCANStepper CANopen fw 2.1 CiA402
702 0 00
# CAN started (1000000 bit/s) node 2
702 0 7F
```

Opening the USB serial monitor **resets** the C3. Wait for `7F` (pre-operational
heartbeat) before the PLC starts SDOs.

CANopen NVS namespace is `co402`. It does **not** inherit a GCSP node ID.
After a first flash, if NVS already stored a different ID, write object
`0x2000` = desired ID, `0x2008` = 1 (save), then reset.

PLC import: delete any older **2.0** EDS (revision `0x00020000`), then import
the **2.1** `GrafitoCANStepper.eds` (FileRevision 2, revision `0x00020100`)
and the matching Node DCF.

## 6. Confirm the flash

| You flashed | Serial (115200) | Host check |
| --- | --- | --- |
| GCSP 1.17 | `fw 1.17 proto 1` | `pip install -U grafito-canstepper` then `bus.discover()` → `{1: '1.17'}` |
| CANopen 2.1 node 1 | `CANopen fw 2.1` and `node 1` | Heartbeat `701 0 7F`. Python `discover()` is **empty** (wrong protocol) |
| CANopen 2.1 node 2 | `node 2` | Heartbeat `702 0 7F` |

Empty `discover()` after a CANopen flash is expected. Re-flash GCSP if you
need Python again.

## 7. If upload fails

| Symptom | Fix |
| --- | --- |
| Port missing / board not found | Vin first, then USB. Close Serial Monitor, Test Station, and other scripts. |
| `Failed to connect to ESP32: No serial data` | CDC On Boot was **Disabled** on the last flash, or GPIO8 held LOW at reset. Release HOME, hold **BOOT**, tap **RESET**, retry upload, then release BOOT. |
| Upload starts then stalls | Drop upload speed to 115200. Use a short USB data cable (not charge-only). |
| Linux `Permission denied` | `sudo usermod -aG dialout $USER` and re-login. |
| Banner is CANopen but you wanted Python | You flashed the PLC sketch. Flash `GrafitoCANStepper_C3`. |
| Two boards, CAN silent / collisions | Both still node 1. Set unique IDs **before** joining the bus. |
| PLC talks, motor never enables | Enable `6 → 7 → 15`. If HOME is already active, set `0x200C = 0`. |
| GCSP 1.17: Python gets no replies or telemetry, but the board is powered and on USB | A phone or laptop is connected to the board's `Grafito-XXXX` access point. While any Wi-Fi client is connected, 1.17 stops printing CAN frames on USB. Disconnect it from the access point. |

## 8. Firmware updates without USB (OTA)

GCSP 1.17 can take a new application image (the `.bin` written at `0x10000`,
for example `GrafitoCANStepper_C3_gcsp1.17.bin` or the `.ino.bin` from your own
build) without a USB cable. Both paths write the idle app slot of the default
partition scheme, keep NVS (node ID, tuning, LUT) and reboot into the new
image. Starting an update stops any motion and disables the motor driver on
that board. The first install of an OTA-capable firmware is always by USB.

### CAN OTA (GCSP ≥1.13)

The host sends the image to one node over the CAN bus (unicast only; a
broadcast is ignored), in 7-byte chunks with a CRC-32 check, through the
USB–CAN bridge of any board on the chain. The frame-level procedure is in
[protocol.md](protocol.md#firmware-update-over-can-fw-113). The Python
package `grafito-canstepper` 0.2.3 does **not** include a CAN OTA client.

### Wi-Fi OTA through the access point (GCSP ≥1.15)

> **Security warning.** The access point is not optional. GCSP 1.17 starts it
> automatically at every boot, whether or not you use Wi-Fi OTA, and has no
> setting to turn it off:
>
> - SSID `Grafito-XXXX` (last four hex digits of the board's MAC), visible,
>   2.4 GHz channel 1, up to 4 clients.
> - Password `grafito123`: hard-coded, identical on every board, published
>   in the source.
> - `POST /ota` on `http://192.168.4.1/` writes and boots the uploaded image
>   **without authentication**. The only check is the ESP image byte `0xE9`;
>   nothing verifies that the image is genuine Grafito firmware.
>
> Anyone within Wi-Fi range can therefore replace the firmware. Deploy GCSP
> 1.17 only in controlled environments where this risk is understood and
> accepted. Planned fixes are listed in the README under
> [Future improvements](../README.md#future-improvements-not-part-of-gcsp-117);
> none of them is part of 1.17.

Procedure (bench use):

1. Join the Wi-Fi network `Grafito-XXXX` with password `grafito123`. The
   exact name is in the boot banner (`# WiFi OTA SoftAP …`).
2. Open `http://192.168.4.1/` and upload the `.bin`, or from a shell:

   ```bash
   curl -F update=@GrafitoCANStepper_C3_gcsp1.17.bin http://192.168.4.1/ota
   ```

3. The board answers `OK` and reboots into the new image (`FAIL` means the
   upload was rejected and the running firmware stays).
4. Disconnect from the access point. While a client stays connected, the
   board does not print CAN frames on its USB port.

This updates only the board whose access point you joined. It is not a
substitute for CAN OTA on a daisy-chain.

## Related

- [Firmware downloads](https://docs.grafito.in/docs/firmware)
- [GitHub Releases](https://github.com/Grafito-Innovations/grafito-canstepper/releases) — prebuilt GCSP binaries + SHA-256
- [Protocol](protocol.md) — GCSP v1 frames, including CAN OTA
- [CANopen / CiA 402](canopen.md) — EDS, DCF, [tune gains from the PLC](canopen.md#tune-gains-from-the-plc)
- [Quickstart](quickstart.md)
- [Hardware (docs site)](https://docs.grafito.in/docs/hardware)
