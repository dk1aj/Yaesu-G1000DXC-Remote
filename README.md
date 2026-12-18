# Yaesu G-1000DXC Remote

ESP32 firmware for remote control of a Yaesu G-1000DXC azimuth rotor. The project uses PlatformIO with the Arduino framework and the esp32dev board.

## Features

- Physical clockwise and counterclockwise control, STOP, target movement, and PARK.
- Mechanical position feedback from an ADS1115 on input A0, using an operationally accepted 16-point operator reference.
- Target selection with mechanical overlap from 0 to 450 degrees. The overlap route is considered only when the actual mechanical position is at least 330 degrees and it is the shorter permitted path.
- Radio Live Knob/PST, Hamlib rotctld, and WS azimuth input.
- A 2.5 degree target tolerance, a 160 second limit for automatic movement, a 5 second direction reversal pause, and a stop on invalid position feedback.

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

The operator-defined electrically plausible nominal position signal spans 0.0000 to 4.5000 V, inclusive; the accepted upper endpoint extension reaches 4.5511 V. The 16-point calibration table converts voltage to angle and does not define the electrical range. Electrical plausibility does not establish ADC freshness, feedback integrity, or permission to move. See REQ-ADC-VALID-RANGE-01 in SPEC.md. Current firmware still withholds position qualification below 0.0570 V pending independent integrity evidence; ORDER #045 documents this conflict without changing firmware.

## Knob and WS target selection

The ESP32 accepts a manual Knob GO packet without WSJT-X or GridTracker. A fresh valid WS target takes priority; after 35 seconds without a valid update, GO uses the Knob angle. AZ?, STOP, and PARK do not require WS. GO and PARK require the authorized Knob IPv4 address and UDP source port 12001. The current local `KNOB_IPV4` matches the observed Knob source. ORDER #042 passive monitoring found 0.0450 V at the indicated lower endpoint. ORDER #043 source interprets 0.0000 to 0.0570 V as possible mechanical zero, but below 0.0570 V a valid AZ reply and movement require independent endstop evidence. The current hardware has no such input, so operation from an ambiguous low reading remains blocked. The ORDER #043 image has not been uploaded.

## Local setup

1. Copy `include/credential.example.h` to `include/credential.h` and enter the local Wi-Fi settings. The credential file is excluded from Git.
2. Set `KNOB_IPV4` in the ignored `include/credential.h` to the authorized Radio Live Knob IPv4 value. The published template contains a placeholder.
3. Build with `pio run -e esp32dev`.

The original PlatformIO project is the Git working tree on `main`. Commit and push reviewed source and templates from this project; `include/credential.h`, logs, backups, and local reports are ignored. The retained `github-publication/` copy is a local fallback and is also ignored.

The published source contains no local credentials or private endpoint address. The operator manually uploaded firmware and confirmed direct PARK from mechanical 450 degrees to 0 degrees, with satisfactory repeatability. The existing interpolation reference is operationally accepted; absolute angular accuracy has not been independently verified. Its 4.548 V upper endpoint and 0.0031 V upper-only tolerance are retained, and the other 15 points are unchanged. Manual and automatic movement require valid measured position and observe directional endstops. Electrical compatibility and analog protection are OPERATOR_CONFIRMATION CHECK; independent measurements have not been documented here. Brownout investigation is CLOSED / MONITORING, with historical cause unconfirmed and detector enabled.
