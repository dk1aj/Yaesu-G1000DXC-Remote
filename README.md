# Yaesu G-1000DXC Remote

ESP32 firmware for remote control of a Yaesu G-1000DXC azimuth rotor. The project uses PlatformIO with the Arduino framework and the esp32dev board.

## Stable release acceptance

The operator accepts this firmware as a stable release: continuous stationary position feedback, visible ACTUAL on the Radio Live Knob, GO available after PARK, precise PARK behavior, and separate mechanical/geographic azimuth handling. The PARK measurement and graphical evaluation are accepted; the underlying serial captures and measurement reports remain private.

PARK requests calibrated mechanical zero without applying the normal GO tolerance. Protective limits can stop it before exact zero; the firmware retains the actual measured position and does not apply reverse correction or report a fabricated zero. Acceptance does not establish independent absolute angular accuracy or electrical compatibility.

## Features

- Physical clockwise and counterclockwise control, STOP, target movement, and PARK.
- Mechanical position feedback from an ADS1115 on input A0, using an operationally accepted 16-point operator reference.
- Target selection with mechanical overlap from 0 to 450 degrees. The overlap route is considered only when the actual mechanical position is at least 330 degrees and it is the shorter permitted path.
- Radio Live Knob/PST, Hamlib rotctld, and WS azimuth input.
- A ±2.5 degree GO tolerance, zero target tolerance for PARK, a 160 second automatic movement limit, a 5 second direction reversal pause, and shutdown on invalid position feedback.
- Mechanical position remains 0–450 degrees for control. Geographic feedback is mechanical position modulo 360: mechanical 360/390/450 degrees reports geographic 0/30/90 degrees.
- Fresh identical ADC readings remain valid and every processed AZ? request receives its own reply when qualified data is available. UDP listener startup is independent of serial capacity; periodic status output is deferred instead of blocking ADC/UDP processing when the UART buffer is full.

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

The nominal 0–4.5 V position signal is approximate; the measured calibration endpoints are retained. The accepted lower endpoint band, ADS1115 raw 240–304 (approximately 0.0450–0.0570 V), maps to exactly zero. Readings below raw 240 remain unqualified. The upper reference is 4.5480 V with an upper-only 0.0031 V allowance. Values within that accepted upper extension map to mechanical 450 degrees.

The fixed ten-sample median preserves half counts. Startup and recovery require ten new qualified conversions; data older than 100 ms is invalid. The latest raw endpoint reading independently vetoes further movement into either stop, even if the median still lags. Qualified feedback alone does not clear a motor fault or authorize movement.

## Knob and WS target selection

The ESP32 accepts a manual Knob GO packet without WSJT-X or GridTracker. A fresh valid WS target takes priority; after 35 seconds without a valid update, GO uses the Knob angle. AZ?, STOP, and PARK do not require WS. GO and PARK require the configured authorized Knob IPv4 address and UDP source port 12001. WS reception alone never starts movement.

PstRotator listens on UDP 12000 and sends geographic position replies to the request sender on UDP 12001 using `AZ:d.d<CR>`. Geographic zero is sent as `AZ:0.0<CR>`; the temporary ORDER #049 zero-to-0.1 workaround was removed in ORDER #050 and is not active. Rounding never emits 360.0, a negative angle or negative zero. Missing, invalid or stale measurements produce no fabricated reply. Fresh measured feedback remains available during a latched movement fault without clearing that fault.

## Local setup

1. Copy `include/credential.example.h` to `include/credential.h` and enter the local Wi-Fi settings. The credential file is excluded from Git.
2. Set `KNOB_IPV4` in the ignored `include/credential.h` to the authorized Radio Live Knob IPv4 value. The published template contains a placeholder.
3. Build with `pio run -e esp32dev`.

Only reviewed source, tests, public documentation and placeholder templates are published. Credentials, personal configuration, private project documents, serial/measurement logs, backups and build artifacts remain excluded by the existing ignore rules. Offline integration fixtures use peripheral substitutes; their execution is separate from operator hardware acceptance.

The published source contains no local credentials or private endpoint address. The 16-point reference is operationally accepted; absolute angular accuracy has not been independently verified. Motor outputs start inactive, simultaneous CW/CCW activation is prohibited, STOP takes priority, and no movement resumes automatically after reset. Retain the required external gate pulldowns and verify electrical compatibility and analog protection for the installation. Software acceptance and a successful build do not establish electrical readiness. The ESP32 brownout detector remains enabled.
