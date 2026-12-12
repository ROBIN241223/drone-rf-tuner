# drone-rf-tuner

Qt 6 desktop app for a quadcopter flight controller over an nRF24L01 radio link:
live motor pulses, roll/pitch/yaw, link quality, and rate-loop Kp/Ki/Kd you can set to
5 decimals, plus a PID design tab that simulates the step response with the FC's own
rate-controller code.

```
FC (STM32H750) -- nRF24 ~~~~ nRF24 -- ESP32 bridge -- USB -- rf_tuner
```

The flight controller firmware and the ESP32 bridge firmware live in the
[STM32H750-board](https://github.com/ROBIN241223/STM32H750-board) repo
(`Core/Src/rf_link.c`, `tools/esp32_nrf_bridge`).

## Build

Requires Qt 6 with Widgets, Charts and SerialPort.

```bash
cmake -S . -B build -DCMAKE_PREFIX_PATH=$HOME/Qt/6.10.3/gcc_64
cmake --build build -j
./build/rf_tuner            # auto-detects the bridge when you plug it in
```

To launch the desktop app from the project directory:

```bash
./build/rf_tuner
```

## Plug and play

- The app watches USB serial ports every second. When one appears it tries
  115200, 57600, 9600, 38400, 19200, 230400 and 460800 baud and connects to the one that
  carries valid FC frames (CRC checked). After an unplug it waits and reconnects.
- The ESP32 bridge searches radio channels 0–125 by itself until it hears the FC.
- The **Detected on the FC** panel lists the sensors the FC found (bus, address, chip ID).
  The FC rescans every 2 s while disarmed, so a sensor you plug in shows up within ~2 s.
- **Query bridge (AT?)** compares the bridge's channel, air rate and address with the FC's.
  **Scan channel** steps the bridge through 2400–2525 MHz by hand (`AT+SCAN` returns it to
  automatic search).

## Panels

- **Return signal rate**: frames/s at the PC, FC send rate from its clock and sequence
  numbers, bytes/s and % of the baud rate, lost frames, CRC errors, command round trip.
- **Rate PID**: Kp/Ki/Kd fields with 5 decimals and a step from 0.1 to 0.00001,
  Send / Send all / Read from FC, and the values the FC reports back.
- **Live**: motor pulse (µs), attitude (yaw on the right axis), telemetry rate.
- **PID design (graph)**: step response of `fc_rate.c` on a plant model (gain, motor time
  constant), with overshoot, rise and settling time. It is a model, not the drone.

## Command line

```
--port PATH --baud N      connect to this port (turns auto-detect off)
--watch PATH              extra auto-detect candidate (e.g. a pty)
--no-auto                 disable auto-detect
--set-pid roll,kp,ki,kd   send gains after connecting
--query-radio / --scan-channel
--tab 0|1  --screenshot FILE  --quit-after SECONDS   (prints a link summary on exit)
```

## Without hardware

```bash
python3 tools/fake_fc.py --loss 0.02 --hotplug     # prints /dev/pts/N
./build/rf_tuner --port /dev/pts/N
```

`fake_fc.py` plays both the FC and the ESP32 bridge: telemetry, PID, ACKs, device list
(`--hotplug` plugs/unplugs a compass every 6 s), and the bridge's AT commands
(`--local-freq 2400` starts the bridge on the wrong channel, to try the channel scan).

## Shared firmware code

`fw/` holds copies of the FC's `fc_rftlm` (protocol), `fc_devscan` (device kinds) and
`fc_rate` (rate controller), so PC and drone never disagree on the format. After changing
them in the firmware repo:

```bash
./sync_fw.sh /path/to/STM32H750-board
```
