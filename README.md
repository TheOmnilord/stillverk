# Stillverk

A signal box for wooden trains: a physical control panel, built on an ESP32, that drives up to three BRIO Smart Tech Sound ("Smart 2.0") engines at the same time over Bluetooth LE.

*Stillverk* is the Norwegian word for a railway signal box, the place where one person controls many trains from a panel of levers.

Each train gets its own speed slider, a light button and a sound button. One shared button stops every train.

> **Status: untested.** This sketch has never been compiled and never been run on hardware. The command bytes were checked against the test vectors published by the protocol sources, and the slider maths was checked in a simulation, but nothing here has been tried on a real ESP32 or a real engine. The pin choices are unchecked against a physical board, and the detection of stop signs and the engine's stop button has never seen a real report from an engine. Expect to fix things.

Not affiliated with, endorsed by or supported by BRIO. BRIO and Smart Tech Sound are trademarks of their owner.

## What it does

| Control | Action |
|---|---|
| Slider (one per train) | Middle is stop. Up is forward, down is reverse, seven steps each way |
| Light button (one per train) | Click for the next headlight colour, hold for lights off |
| Sound button (one per train) | Click to play the sound, hold for the next sound theme. The engine also stops when it plays the sound |
| Stop all | Stops every train |

A train ignores its slider until the slider has been moved back to the middle after any of these:

- Stop all was pressed
- a sound was played
- the engine connected or reconnected
- the engine reported a stop sign or stop tunnel on the track
- the stop button on the engine was pressed

This mirrors the official app, where the on-screen slider springs back to the middle. It also keeps a train from shooting off because its slider was left pushed up.

The status LED blinks slowly when no train is connected, flashes once or twice when that many trains are connected, and is solid when all are connected.

## Hardware

- 1 × classic ESP32 DevKit with a WROOM-32 module. Not an ESP32-S2 or ESP8266 (no Bluetooth), and not a WROVER, C3 or S3 without changing the pins
- 3 × slide potentiometer, 10 kΩ linear, ideally with a centre detent
- 6 × momentary push button (light and sound for each train)
- 1 × large momentary push button (stop all)
- 1 × LED with a 330 Ω resistor for a status light on the panel (optional)
- 3 × 100 nF capacitor, wiper to GND, for steadier slider readings (optional)
- Power: for example a 4 × AA battery holder with a switch, wired to VIN and GND

## Wiring

| | Slider | Light | Sound |
|---|---|---|---|
| Train 1 | GPIO 34 | GPIO 25 | GPIO 26 |
| Train 2 | GPIO 35 | GPIO 27 | GPIO 14 |
| Train 3 | GPIO 32 | GPIO 13 | GPIO 33 |

| Other | Pin |
|---|---|
| Stop all | GPIO 23 |
| Status LED | GPIO 2 (on-board on most DevKits) |

- **Sliders:** one end to 3V3, the other end to GND, the wiper (middle pin) to the GPIO. Never use the 5V/VIN pin for the sliders; that would damage the ESP32.
- **Buttons:** between the GPIO and GND. No resistors are needed.

All pins can be changed in the settings at the top of the sketch.

## Building

1. Install the Arduino IDE and the ESP32 board package (3.x or 4.x).
2. Install the library **NimBLE-Arduino** by h2zero, version 2.x. The sketch was written against 2.6.0. Version 3 has a different callback API and will not compile.
3. Open `stillverk.ino`. The Arduino IDE requires the folder to have the same name as the sketch, so if you downloaded a ZIP, rename the unpacked `stillverk-main` folder to `stillverk`.
4. Select your ESP32 board and upload.

## First test on a bare board

Before wiring anything, set `SLIDERS_FITTED` to `false` in the sketch. Otherwise the unconnected slider pins read random values and can drive the trains.

Close the official app first: an engine that is connected to the app is invisible to the panel.

Open the Serial Monitor at 115200 baud and send a train number followed by letters:

| Key | Action |
|---|---|
| `1` `2` `3` | Pick the train |
| `f` / `b` | Faster / slower and back (only while `SLIDERS_FITTED` is `false`) |
| `s` | Stop this train |
| `l` / `o` | Next light colour / lights off |
| `h` / `t` | Play sound / next sound theme |
| `x` | Stop all trains |
| `r` | Show the slider readings |

Example: `2f` makes train 2 go one step faster.

## Which engine becomes which train

All engines advertise the same name, so the panel tells them apart by Bluetooth address. With `ENGINE_ADDRESSES` left empty, the first engine found becomes train 1, the next train 2, and so on, so switch the engines on one at a time. The panel forgets this when it loses power. To make it permanent, copy the addresses printed in the Serial Monitor into `ENGINE_ADDRESSES`.

## Known limits

- While the panel is connecting to an engine (normally about a second, at most a few), the sliders and buttons are not read.
- An engine keeps driving if the panel is switched off or the Bluetooth link drops. The stop button on the engine is the fallback.
- Only the stop sign and the engine's stop button are followed. Other track features (change direction, break down, wash) and the forward and backward buttons on the engine are not, so a slider can disagree with its train until it is moved.
- The colour names in the sketch come from one of the protocol sources and may not match what the headlights show.

## Safety

The sketch only ever sends three kinds of command: speed, light and sound theme. The engine also accepts firmware-update commands that can leave it permanently unresponsive. Do not add other command bytes unless you know what they do.

## Protocol and credits

The Bluetooth protocol was worked out by others. This project only uses what they published:

- [cpetrich/Smart-Tech-Sound-BLE](https://github.com/cpetrich/Smart-Tech-Sound-BLE): protocol notes (CC-BY) covering speed, sound themes and the reports the engine sends
- [Paluche/brio-smart-tech](https://github.com/Paluche/brio-smart-tech): a Rust crate, the source for the light command and the checksum
- [andiikaa/brio-bluetooth](https://github.com/andiikaa/brio-bluetooth): the Rust project that the crate above started from

The behaviour of an engine depends on its firmware version, and those notes date from 2023, so details may differ on newer engines.

## Licence

No licence has been chosen yet, so all rights are reserved for now. You are welcome to read the code; please ask before reusing or redistributing it.
