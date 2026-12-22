# WaVeMe 1.0.0

WaVeMe is ESP32 firmware for a propeller-based RPM and flow velocity reader.
It displays live and average measurements, stores calibration presets, and
saves recordings to a microSD card.

## Features

- **RPM and calibrated velocity.** An analog Hall sensor detects two magnets
  per revolution. The firmware counts pulses in 500 ms windows and calculates
  RPM as `60 × C / (k × T)`, where `C` is the pulse count, `k` is pulses per
  revolution, and `T` is the window in seconds. Velocity is
  `a + b × RPM / 60`, with user-calibrated coefficients.
- **Live and average views.** The OLED shows RPM and live velocity. In average
  mode it shows average velocity above live velocity. Zero readings are
  skipped when calculating the display average. The unit selector converts
  calibrated readings to m/s, mm/s, ft/s, or km/h.
- **Calibration and presets.** Edit the `a` and `b` coefficients on the OLED
  or through Serial. Save up to 10 named presets and load them from the
  Calibration screen. Edit the recording length on the row below Presets.
- **CSV recording.** The firmware writes one row per completed 500 ms
  measurement window to a dated file such as
  `/Waveme/data/12-22-2026.csv`. Rows include session number, recording start
  time, reading number, RPM, and velocity in m/s. Existing daily data is
  backed up to `/Waveme/backup` before new rows are appended. A recording
  summary is available in USB Serial and Web Serial.
- **OLED status and power.** The display shows the clock, date, battery
  voltage or estimated percentage with a battery bar, chip temperature,
  and status icons. The OLED stays on during recordings and sleeps after
  30 seconds without button activity or a Hall pulse. A button or Hall
  pulse wakes it and shows the WaVeMe splash. A wake button must be released
  before its next press can act.
- **Local Wi-Fi and Web Serial.** Double-tap POWER to toggle the hotspot.
  The OLED shows the network name, password, and browser address. Web Serial
  shows live status, connected devices, supported commands, and recording
  summaries.

## Buttons

| Physical order | Home screen actions |
| --- | --- |
| POWER (GPIO32) | Double-tap for Wi-Fi. Tap to close the Wi-Fi details panel. Hold 1.5 seconds on the idle home screen for deep sleep, or hold 500 ms to wake from deep sleep. |
| RECORD (GPIO33) | Hold 500 ms to start a recording for the configured duration. |
| NAV DOWN (GPIO25) | Tap to cycle m/s → mm/s → ft/s → km/h. |
| NAV UP (GPIO26) | Tap to start or reset the display average. Hold 600 ms to return to RPM. |

Hold both NAV buttons for one second to open Calibration between recordings.
Select **Rec length** below **Presets**, press RECORD to edit, adjust with NAV,
and press RECORD to save. The default length is 60 seconds and the supported
range is 5 to 3,600 seconds.

## Setup

1. Extract the release ZIP and open `rpm_velocity_reader_1.0.0.ino`.
2. Use Arduino ESP32 board support with the **U8g2** and **RTClib** libraries.
3. The sketch is configured for a **LILYGO T-A7670E R2**, a **128×64 SSD1309
   I²C OLED**, a **DS3231** clock, an analog Hall sensor on GPIO34, and the
   board's built-in microSD slot. The OLED and RTC share SDA on GPIO21
   and SCL on GPIO22. Insert a FAT32 microSD card for recordings.
4. Open USB Serial at **115200 baud**, select **Newline**, and enter `help`
   for the command list. Use `TYYYY-MM-DD HH:MM:SS` to set the clock.

## Release files

- `rpm_velocity_reader_1.0.0.ino` contains the firmware.
- `PATCH_NOTES.txt` records the promotion from PRE11 to 1.0.0.


## Note
This code is made with Claude and Chatgpt while being guided and thoroughly checked for errors and bugs. 
