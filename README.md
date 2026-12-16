# Yaesu G-1000DXC Remote

ESP32 firmware for remote control of a Yaesu G-1000DXC azimuth rotor. The project uses PlatformIO with the Arduino framework and the esp32dev board.

## Features

- Physical clockwise and counterclockwise control, STOP, target movement, and PARK.
- Mechanical position feedback from an ADS1115 on input A0, using a provisional 16-point interpolation table.
- Target selection with mechanical overlap from 0 to 450 degrees. The overlap route is considered only when the actual mechanical position is at least 330 degrees and it is the shorter permitted path.
- Radio Live Knob/PST, Hamlib rotctld, and WS azimuth input.
- A 2 degree target tolerance, a 160 second limit for automatic movement, a 5 second direction reversal pause, and a stop on invalid position feedback.

## Hardware configuration

| Connection | Function |
| --- | --- |
| GPIO18 | Clockwise / right output |
| GPIO19 | Counterclockwise / left output |
| GPIO21 | I2C SDA |
| GPIO22 | I2C SCL |
| GPIO25 | Red movement LED |
| GPIO26 | Yellow heartbeat LED |

The ADS1115 uses address 0x48, a 100 kHz I2C bus, a plus or minus 6.144 V range, and 128 samples per second.

## Local setup

1. Copy `include/credential.example.h` to `include/credential.h` and enter the local Wi-Fi settings. The credential file is excluded from Git.
2. Set `kKnobIPv4` in `include/azimuth_control.h` to the authorized Radio Live Knob address in the local copy. The published value is a placeholder.
3. Build with `pio run -e esp32dev`.

The published source contains no local credentials or private endpoint address. The local installation has been reported working by the operator. The interpolation reference is provisional; its accuracy and the electrical connections have not been independently verified in this repository. Brownout investigation is deferred, and the ESP32 brownout detector remains enabled.
