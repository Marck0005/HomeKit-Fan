# HomeKit Fan

Control a 433 MHz remote-controlled ceiling fan and its light from Apple Home, using an ESP32-C3 and a CC1101 radio module.

The ESP32 learns the buttons of the original remote and imitates it over the air. The fan itself is not modified, and the original remote keeps working.

```
Apple Home  --Wi-Fi-->  ESP32-C3  --SPI-->  CC1101  --434 MHz-->  Fan
```

## Hardware

- ESP32-C3 board (an ESP32-C3 Super Mini, using the `esp32-c3-devkitm-1` PlatformIO configuration)
- CC1101 module with a 433 MHz antenna
- USB cable, and any 5 V USB charger once it is set up

![Wiring diagram: CC1101 to ESP32-C3](docs/wiring.svg)

| CC1101 | Pin no. | ESP32-C3 |
|---|---|---|
| VCC | 2 | 3.3 V (**not 5 V**) |
| GND | 1 | GND |
| SCK | 5 | GPIO 4 |
| MISO | 7 | GPIO 5 |
| MOSI | 6 | GPIO 6 |
| CSN | 4 | GPIO 10 |
| GDO0 | 3 | GPIO 2 |
| GDO2 | 8 | GPIO 3 |

Pin numbers are for the common 2x4-header CC1101 module. The diagram shows an ESP32-C3 Super Mini. Other boards may differ, so check the pinout of yours before connecting power.

## Getting started

You need [PlatformIO](https://platformio.org/). It downloads the libraries ([RadioLib](https://github.com/jgromes/RadioLib) and [HomeSpan](https://github.com/HomeSpan/HomeSpan)) on the first build.

If your board uses a USB-serial chip (CP2102, CH340), first remove the two `ARDUINO_USB_*` flags from `platformio.ini`.

1. Upload the firmware and open the serial monitor (115200 baud):

   ```
   pio run -e esp32-c3-devkitm-1 -t upload
   pio device monitor -e esp32-c3-devkitm-1
   ```

2. Type `W` to set up Wi-Fi. The ESP32-C3 only supports 2.4 GHz networks.
3. Record each button. Type the command, then hold the button on the original remote until it says `Saved`:

   ```
   @g off
   @g v1
   @g v2
   @g v3
   @g light
   ```

4. Test each one, for example `@t light`.
5. In the Home app, add an accessory and enter the setup code. HomeSpan's default is `466-37-726`, unless you changed it.

After that, the board only needs power. Recordings, Wi-Fi settings and HomeKit pairing are kept in flash memory.

## Serial commands

| Command | Action |
|---|---|
| `W` | Set up Wi-Fi (HomeSpan command) |
| `@g <name>` | Record a button (20 s timeout) |
| `@t <name>` | Transmit a recorded button |
| `@l` | List recordings |
| `@b <name>` | Delete a recording |

Valid names are `off`, `v1`, `v2`, `v3` (fan speeds) and `light`.

## How it works

### The remote's protocol

The protocol was worked out by capturing the original remote. It uses on-off keying (OOK) at about 434.00 MHz. Each bit lasts about 985 µs:

| Bit | Carrier on | Carrier off |
|---|---|---|
| `0` | 255 µs | 730 µs |
| `1` | 735 µs | 250 µs |

A frame has 33 bits: eight 4-bit groups (nibbles) and a final `0`. For example, the light button can send `06 40 34 69`:

| Nibbles | Example | Meaning |
|---|---|---|
| 1-4 | `0640` | Same for every button; assumed to be the remote's ID |
| 5-6 | `34` | Button |
| 7 | `6` | Counter, 0 to 7 |
| 8 | `9` | Check value: the XOR of all eight nibbles is `0xA` |

> **Note:** these values come from my own remote. Yours may use a different ID and different button codes. You do not need to enter them anywhere: the firmware learns them when you record each button, as long as your remote uses this same frame format.

Each press sends the frame 5 times, with 8.36 ms of silence between copies.

### Why a plain replay does not work

The counter goes up by one on every press, and the fan mostly ignores a frame whose counter it has just seen. Replaying a recording always sends the same counter, so it is treated as a duplicate.

The number of copies and the gap also matter. In testing, 10 copies with a 10 ms gap were ignored even when the counter was advancing.

### What the firmware does

- **Recording:** waits for two matching captures in a row, checks that they follow the protocol, and saves the pulses to LittleFS as `/<name>.txt`. Signals from other 433 MHz devices are rejected.
- **Transmitting:** reads the button code from the recording, advances the counter, recalculates the check value and sends a freshly generated frame. The counter is saved, so it continues after a restart.
- **HomeKit:** exposes a fan with speed levels and a light. Each change in the Home app transmits the matching button.

## Customizing

These constants are in `src/main.cpp`:

- `NUM_SPEEDS`: number of fan speeds. Set it to 6 to allow `v1` to `v6`. Each speed needs its own button on the remote; `+` / `-` buttons are not supported.
- `FREQUENCY_MHZ`: radio frequency.
- `PIN_*`: wiring.

The frame timing and check value match one specific remote. Other models may need changes.

## Limitations

- **No feedback from the fan.** No reply was detected on 433.92 or 434.00 MHz, so Home shows the last command sent, not the real state. It can be wrong after using the original remote or after a power cut.
- **The light button is a toggle.** If Home shows the light the wrong way round, press the light button on the original remote once.
- **Occasional missed commands.** The original remote has its own counter. If both counters happen to match, the fan may ignore a command; send it again.

## Diagnostic firmware

`diagnostics/` contains a separate firmware for analysing the radio signal: raw captures, frequency sweeps and custom transmissions. Its commands are listed at the top of `diagnostics/diagnostics.cpp`.

```
pio run -e diagnostics -t upload
python diagnostics/bridge.py
```

`bridge.py` needs `pyserial`. It logs the board's output to `diagnostics/capture.log` and sends it any line added to `diagnostics/commands.txt`. Close it before uploading, because it keeps the serial port open.

HomeKit does not work while this firmware is loaded. Upload the main firmware again when you finish; the recordings and pairing are kept.

## Project structure

```
src/main.cpp      Main firmware (HomeKit + radio)
diagnostics/      Diagnostic firmware and serial bridge
docs/             Wiring diagram
platformio.ini    Build configuration
```

## Acknowledgements

Built with the help of Claude, Anthropic's AI assistant, which was used for the signal analysis, code and documentation. The hardware setup and the tests with the real fan were done by me.

## License

Released under the [MIT License](LICENSE).
