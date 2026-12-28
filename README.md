# esp32-osmo-action-4-remote

A standalone Bluetooth remote for the DJI Osmo Action 4, built from an ESP32 and a push button. No phone and no DJI app needed.

The ESP32 scans for the camera, pairs once, then speaks DJI's R SDK protocol over BLE to start and stop recording, take photos, switch Quick Switch profiles, and put the camera to sleep or wake it.

> **Tested on an Osmo Action 4** (device id `0xFF33`, firmware 01.07.06.10) with an ESP32-D0WDQ6 DevKit V1: pairing, re-pairing after forget, record start/stop, Quick Switch, sleep, and wake from sleep all work. The protocol was ported from [osmo-action-remote](https://github.com/retweakeverything/osmo-action-remote), which verified it on an Osmo Action 5 Pro. Other models (Action 5 Pro, Action 6, Osmo 360) should work but are untested with this sketch.

## Features

- Start/stop recording with one button (photo shutter in Photo mode)
- Optional second button for Quick Switch (QS) profiles
- Sleep and wake the camera (wake needs a public BLE address, which the original ESP32 has)
- Pairs once; the camera address is kept in flash across reboots
- Status LED
- Serial commands for testing from a PC, no button needed

## Hardware

| Part | Notes |
|---|---|
| ESP32 DevKit V1, 30 pin (original ESP32, CP2102 USB) | ESP32-S3/C3 are untested with this sketch |
| Push button (tactile, 12x12 mm or 6x6 mm) | Record button (required) |
| 4 more push buttons (optional) | Sleep, wake, Quick Switch, forget |
| 2 LEDs + 2 resistors 220-330 Ω (optional) | Status and recording LEDs on the case |
| 2 jumper wires per button / LED | Or solder directly |
| USB power bank or adapter | Micro-USB |

Optional battery build (see `case.scad`): TP4056 USB-C charger, MT3608 5 V step-up, 18650 cell and holder, SS12D00 slide switch. Set the MT3608 output to 5 V **before** connecting the ESP32.

### Wiring

| Function | Serial | GPIO | Connect to |
|---|---|---|---|
| Record button (short press / hold) | `s` / `l` | 4 | other leg to GND |
| Sleep button (optional) | `l` | 16 | other leg to GND |
| Wake button (optional) | `w` | 17 | other leg to GND |
| Quick Switch button (optional) | `q` | 18 | other leg to GND |
| Forget button (optional, hold 3 s) | `f` | 19 | other leg to GND |
| BOOT button (on-board, multi-function) | `s` `q` `l` `f` | 0 | nothing to wire |
| Status LED (on-board) | | 2 | nothing to wire |
| Status LED (external, optional) | | 23 | 220-330 Ω resistor → LED anode (long leg); cathode to GND |
| Recording LED (external, optional) | | 25 | 220-330 Ω resistor → LED anode (long leg); cathode to GND |

Buttons use the internal pull-up, so they need no resistors. LEDs do need a series resistor. On a 4-pin tactile button, use two legs on **different** sides (the legs on the same side are connected internally). Unconnected optional pins are simply ignored.

## Controls

### Record button (GPIO 4)

| Action | Result |
|---|---|
| Short press | Start/stop recording. In Photo mode: take a photo |
| Short press while the camera sleeps | Wake the camera |
| Press while not connected | Send the wake advertisement |
| Hold 1.2 s | Put the camera to sleep; if it already sleeps, wake it |
| Hold while powering up, 8 s | Forget the paired camera |

### BOOT button (on-board, GPIO 0)

The board's own BOOT button works as a multi-function remote, so every function can be used with no extra hardware. The external buttons keep working alongside it.

| Action | Result | Same as |
|---|---|---|
| Tap | Start/stop recording, shutter, or wake when the camera sleeps / is not connected | `s` |
| Double tap (within 350 ms) | Next Quick Switch profile | `q` |
| Hold 1.2-5 s, then release | Sleep; if the camera sleeps, wake it | `l` |
| Hold 5 s | Forget the paired camera and reboot | `f` |

Notes:

- A single tap is sent about 350 ms after release, because the sketch waits to see whether a second tap follows.
- A long press is sent on **release**, so holding past 5 s gives forget instead of sleep.
- Use it only **after** the ESP32 has booted. Holding BOOT while powering up or pressing EN puts the ESP32 into flash mode and the sketch does not start. For the same reason, the power-up "hold 8 s to forget" gesture only works on the GPIO 4 button.
- The **EN** button is the hardware reset and cannot be read by the firmware.

### Single-function buttons (optional)

| Button | GPIO | Result |
|---|---|---|
| Sleep | 16 | Put the camera to sleep; if it already sleeps, wake it |
| Wake | 17 | Send the wake advertisement (works connected or not) |
| Quick Switch | 18 | Next Quick Switch profile, like the camera's QS button. Ignored while recording (the camera would add a highlight tag), asleep, or not connected. The camera does not acknowledge it, so watch its screen |
| Forget | 19 | Hold 3 s: forget the paired camera and reboot |

### LEDs

Status LED (on-board GPIO 2, and external GPIO 23 with the same pattern):

| LED | Meaning |
|---|---|
| Slow blink | Scanning for the camera |
| Fast blink | Connecting / pairing (confirm on the camera) |
| Solid | Ready |
| Double blink | Recording |

Recording LED (GPIO 25): on while the camera records.

External LED brightness is set by `LED_BRIGHTNESS` (percent, 1-100, default `10`) at the top of the sketch. The LEDs are dimmed by PWM so they inform without glaring; the on-board LED stays at full brightness. With a 330 Ω resistor, try 5-20; with 1 kΩ, raise it.

### Serial commands (115200 baud)

| Type | Same as | Button |
|---|---|---|
| `s` | Short press | GPIO 4, or BOOT tap |
| `l` | Long press | GPIO 4 held 1.2 s, GPIO 16, or BOOT held 1.2-5 s |
| `q` | Quick Switch | GPIO 18, or BOOT double tap |
| `w` | Send the wake advertisement | GPIO 17 |
| `f` | Forget the paired camera and reboot | GPIO 19 held 3 s, or BOOT held 5 s |
| `?` | Show the command list | |

## Build and flash

Tested toolchains:

- esp32 core 3.3.11 + NimBLE-Arduino 2.5.1
- esp32 core 3.1.1 + NimBLE-Arduino 2.6.1

Board: **ESP32 Dev Module**.

### Arduino IDE

1. Add `https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json` under File > Preferences > Additional boards manager URLs.
2. Install **esp32 by Espressif Systems** (Boards Manager) and **NimBLE-Arduino** (Library Manager).
3. Open `osmo-button-remote/osmo-button-remote.ino`, select ESP32 Dev Module and your COM port, and click Upload. (Arduino needs the sketch inside a folder of the same name, which is why it lives in a subfolder.)
4. If upload stops at `Connecting....`, hold the **BOOT** button on the board until writing starts.

### arduino-cli + esptool

```sh
arduino-cli compile --fqbn esp32:esp32:esp32 --build-path build osmo-button-remote
pip install esptool
python -m esptool --chip esp32 --port COM5 --baud 460800 write-flash 0x0 build/osmo-button-remote.ino.merged.bin
```

Replace `COM5` with your port (`/dev/ttyUSB0` on Linux). Hold **BOOT** if it cannot connect.

### Windows: "Unable to load DLL" / XTENSA_GNU_CONFIG

Smart App Control can block the unsigned Xtensa compiler DLLs. These blocks are not shown in Protection history; look in Event Viewer > Applications and Services Logs > Microsoft > Windows > CodeIntegrity > Operational. Either build elsewhere (Linux, WSL, CI) and flash the `.bin` with `esptool`, or turn Smart App Control off.

## First use

1. Flash the sketch and open Serial Monitor at 115200 baud.
2. Turn on the camera and stay on the main screen (not playback).
3. Disconnect the camera from the DJI Mimo app or any other remote.
4. When the ESP32 finds the camera, the camera asks you to confirm the pairing. Accept it.
5. When the LED is solid, press the record button or type `s`.

If something fails, the Serial Monitor log shows where: scan, device id, pairing, or command.

## Case

`case.scad` is a parametric OpenSCAD case for the ESP32, TP4056, MT3608 and an 18650 cell, with holes for buttons, LEDs, a slide switch and both USB ports. `case-base.stl` and `case-lid.stl` are exported from it. The board sizes in the file are assumptions; measure your parts and edit them before printing. Print both parts flat, no supports.

## Protocol notes

- BLE service `fff0`, write `fff5`, notify `fff4`.
- R SDK frame: `[0xAA][Ver/Len:2][CmdType][Enc][Res:3][Seq:2][CRC16:2][CmdSet][CmdId][payload][CRC32:4]`.
- CRC16 ARC (poly `0xA001`, init `0x3AA3`), CRC32 reflected (poly `0xEDB88320`, init `0x3AA3`).
- Record `0x1D/0x03`, status push `0x1D/0x05`, sleep `0x00/0x1A`, key report `0x00/0x11` (QS key `0x02`).
- Wake: connectable advertisement `0A FF 'W' 'K' 'P' <camera MAC reversed>` from a **public** address. Works on the Action 4 (firmware 01.07.06.10); upstream needed firmware 01.04.08.10+ on the Action 5 Pro. When the camera wakes it drops the old link (`link down (reason 531)` in the log) and the ESP32 reconnects by itself.

Full details: [osmo-action-remote PROTOCOL.md](https://github.com/retweakeverything/osmo-action-remote/blob/main/docs/PROTOCOL.md).

## Credits and license

The protocol code is ported from [retweakeverything/osmo-action-remote](https://github.com/retweakeverything/osmo-action-remote) (MIT, see `LICENSE-osmo-action-remote`), which builds on [dji-sdk/Osmo-GPS-Controller-Demo](https://github.com/dji-sdk/Osmo-GPS-Controller-Demo), [rhoenschrat/DJI-Remote](https://github.com/rhoenschrat/DJI-Remote) and [theserialhobbyist/M5StickCPlus2_Remote_For_DJI_Osmo](https://github.com/theserialhobbyist/M5StickCPlus2_Remote_For_DJI_Osmo).

This is an unofficial project, not affiliated with or supported by DJI. It uses a reverse-engineered protocol; use it at your own risk, and expect camera firmware updates to change its behaviour.
