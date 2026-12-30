# RC Excavator: improved firmware

This is a fork of [ProfBoots/3D-Printed-RC-Excavator](https://github.com/ProfBoots/3D-Printed-RC-Excavator), the ESP32 code for the 3D printed RC excavator by ProfBoots. It drives the same excavator, and adds softer movements, safety stops, wireless uploads and a live log over Bluetooth.

The original files are still here and unchanged:

| File | What it is |
|---|---|
| `Mini_Excavator_ESP1.ino`, `Mini_Excavator_Esp2.ino` | Original ProfBoots sketches |
| `Excavator/` | Improved sketch for the main ESP32 (ESP1), currently V2 |
| `Excavator-ESP2/` | Improved sketch for the second ESP32 (ESP2), currently V2 |
| `Mettre a jour.cmd`, `Mettre a jour.ps1` | Windows script that builds and uploads both sketches over WiFi (messages in French) |

> **Both ESP32s need the improved sketches, in the same version.** They talk to each other in another way than the original ones, so don't mix them. The pins are those of the Excavator 2.0 board.

## What is improved

**Driving**
- Movements start and stop smoothly instead of all at once, and there is a slow mode (45%).
- The tracks go backward with L2 and R2: the further you pull, the faster they turn.
- The turret is finer at low speed. Its motor gets slow pulses and is braked in between, and the first part of the stick travel is softer.
- The quick coupler does not move at power-on.
- Slow mode and the position of the claw are saved.

**Safety: the motors stop by themselves**
- when the controller is switched off or silent for 250 ms
- when the connection is too weak (fewer than 50 messages per second)
- when a program freezes. That ESP32 then also restarts after a few seconds.
- when ESP2 gets no orders from ESP1 for 250 ms

After such a stop, let go of all sticks and buttons once before it moves again.

**Updates and troubleshooting**
- Upload new code to both ESP32s over WiFi, with a setup page to choose your network. Start and leave WiFi mode with the controller.
- The controller rumbles 3 times when its battery is at 10%.
- Live log over Bluetooth while you drive.
- Each excavator has its own name, such as `excavator-1a2b`, for WiFi and Bluetooth.

## Versions

| Version | Main changes |
|---|---|
| V2 | First published version: everything above |

The V1 numbers were test versions.

## Controls

Tested with a PS4 controller.

| Control | Action |
|---|---|
| Left stick left/right | Turret |
| Left stick up/down | Dipper (the middle arm) |
| Right stick up/down | Boom (the big arm) |
| Right stick left/right | Bucket |
| L1 / R1 | Left / right track forward |
| L2 / R2 | Left / right track backward |
| D-pad up/down | Thumb |
| D-pad left / right, 3 quick presses | Lock / unlock the quick coupler |
| Square / Circle | Claw rotation (optional claw) |
| Triangle / Cross | Open or close the claw |
| R3 (press the right stick) | Cab lights |
| L3 (press the left stick) | Second light output |
| Options | Slow mode on (1 rumble) or off (2 rumbles) |
| Share + Options, hold 3 seconds | Stop driving and switch WiFi mode on |
| PS, in WiFi mode | Go back to driving |

To pair a controller, hold Share and PS until its light flashes quickly.

## Installation

1. In the Arduino IDE, install two board packages: **esp32_bluepad32**, version **4.1.0**, for ESP1 (the [Bluepad32 documentation](https://bluepad32.readthedocs.io/) explains how), and **esp32** by Espressif for ESP2.
2. Install the libraries **ESP32Servo** by Kevin Harrington (tested with 6.0.0) and **WiFiManager** by tzapu (tested with 2.0.17).
3. **Set your own upload password.** Create a file `Secrets.h` with this line, and put the same file in both folders, `Excavator` and `Excavator-ESP2`. Git ignores it.
   ```cpp
   const char *UPDATE_PASSWORD = "your password";
   ```
4. Take each ESP32 off the board for its first upload over USB, because the two ESP32s and USB share the same wires.

   | | Sketch | Board |
   |---|---|---|
   | ESP1, on the power switch side | `Excavator/Excavator.ino` | esp32_bluepad32 > ESP32 Dev Module |
   | ESP2, on the servo connector side | `Excavator-ESP2/Excavator-ESP2.ino` | esp32 > ESP32 Dev Module |

   Choose the partition scheme **Minimal SPIFFS (1.9MB APP with OTA)** for both.
5. Make the first test with the tracks off the ground.

### Check the directions

On our excavator, every movement goes the right way with the settings as they are. The motor wires decide this, so check yours. When one goes the wrong way, set its `REVERSE_...` line at the top of `Excavator.ino` to `true`. When L1 and L2 drive the right track, set `SWAP_TRACKS` to `true`.

On ours, D-pad left locks the quick coupler (`COUPLER_LEFT`, 10 degrees) and D-pad right unlocks it (`COUPLER_RIGHT`, 170 degrees). These are the positions of the original sketch. Check that yours locks the same way before you lift anything.

### Tune the turret

The `TURRET_...` values were set on one excavator, and yours may need others. The comments next to them say which one to change. If the turret doesn't start, a short push can help: set `TURRET_KICK_MS` to 60, for example.

## Upload over WiFi

1. Hold **Share + Options** for 3 seconds, or press **BOOT** on ESP1. The controls switch off and WiFi switches on.
2. The first time, join the open network `excavator-xxxx` with a phone and choose your WiFi on the setup page. ESP2 gets the network from ESP1.
3. When the LED gives one short flash every 2 seconds, upload in the Arduino IDE. Do **ESP2 first**, on port `excavator-xxxx-2`, then ESP1 on port `excavator-xxxx`.
4. After the upload of ESP1, the excavator restarts and is ready to drive. To leave WiFi mode without an upload, press PS on the controller or BOOT.

On Windows, `Mettre a jour.cmd` does this for you: it builds both sketches, waits for WiFi mode and uploads them in the right order. It needs the Arduino IDE 2 with the board packages and libraries above.

## Live log over Bluetooth

Connect to `excavator-xxxx` with a Bluetooth LE terminal that supports the Nordic UART service, for example Bluefruit Connect on a phone or NeutralNUS Terminal on a PC. The same log goes to USB at 115200 baud. The log is in French.

## Credits

The excavator, its PCB and the original code are by [ProfBoots](https://github.com/ProfBoots). This fork is not an official ProfBoots project. The original repository has no licence file, so this fork doesn't add one.

It uses [Bluepad32](https://github.com/ricardoquesada/bluepad32) by Ricardo Quesada, [ESP32Servo](https://github.com/madhephaestus/ESP32Servo) by Kevin Harrington, and [WiFiManager](https://github.com/tzapu/WiFiManager) by tzapu. The improved version was written with the help of Claude, an AI assistant by Anthropic.
