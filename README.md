# Freenove 4WD Car Kit for ESP32 (FNK0053) – PlatformIO

| Firmware | What it does | Flash command |
|---|---|---|
| `control` (default) | WiFi hotspot + web control page for every part of the car | `pio run -e control -t upload` |
| `selftest` | Serial hardware self-test (115200 baud, send `h` for the menu) | `pio run -e selftest -t upload` |

The `control` firmware's serial port runs at **921600 baud** (`pio device monitor` picks that up from `platformio.ini`).

`pio` is not on PATH on this PC, so in PowerShell use the full path:

```powershell
& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run -e control -t upload    # flash
& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" device monitor              # serial log (Ctrl+C to quit)
```

The upload port is set to `COM7` in `platformio.ini`; change `upload_port` / `monitor_port` if Windows assigns another one.

## Using the control page over the USB cable

1. Flash the `control` firmware (above) and close any serial monitor (only one program can use COM7).
2. Double-click `web/index.html` so it opens in **Chrome or Edge** (Web Serial does not exist in Firefox/Safari).
3. Click **Connect USB**, pick the *USB-SERIAL CH340 (COM7)* port.
4. For motors, servos and LEDs the car's battery switch must still be ON – USB alone cannot power them.

Over USB the camera sends single JPEG frames at 921600 baud: about 5 fps at VGA, about 8 fps at QVGA.

## Using the control page over WiFi

1. Turn the car's battery switch ON.
2. Join WiFi **FreenoveCar-1690**, password **freenove** (change it in `src/control/wifi_config.h`).
3. Open **http://192.168.4.1**.

To also put the car on your normal WiFi, fill in `STA_SSID` / `STA_PASSWORD` in `src/control/wifi_config.h`;
the address it gets is printed on the serial monitor.

## Layout

```
platformio.ini          build environments (control / selftest)
lib/CarHW/              shared drivers: car_pins.h (pin map), PCA9685, PCF8574, ultrasonic, battery, IR, buzzer
src/control/main.cpp    web server, JSON API, camera stream, drive modes, motor watchdog
src/selftest/main.cpp   serial self-test
web/index.html          control page (embedded into the firmware at build time – just edit and re-flash)
```

## API (HTTP GET on port 80, or the same text as one line over USB serial)

Over USB, send e.g. `/api/drive?l=50&r=50` + newline. The car answers `@<path> <json>` for `/api/status`,
for errors and for `/capture` (base64 JPEG). Plain `{"ok":true}` answers are not sent. Lines starting with `#` are log messages.
`x` + newline stops everything.

| Endpoint | Parameters |
|---|---|
| `/api/status` | JSON with every reading and setting |
| `/api/drive` | `l`, `r` = -100..100 % (must be repeated < 700 ms apart or the car stops) |
| `/api/motor` | `i` = 0..3 (-1 all), `v` = -4095..4095, `ms` |
| `/api/stop` | stops everything, back to manual |
| `/api/mode` | `m` = manual / line / avoid |
| `/api/servo` | `pan` 0..180, `tilt` 80..180 |
| `/api/buzz` | `hz`, `ms` or `tune=1` |
| `/api/led` | `mode` = off/solid/blink/breathe/rainbow/chase/police, `c` = RRGGBB, `b` = 0..255 |
| `/api/pixel` | `i` = 0..11 (-1 all), `c` = RRGGBB |
| `/api/config` | `speed`, `min`, `inv` (bit mask), `swap` – saved in flash |
| `/api/cam` | `fs` = QVGA..UXGA, `q`, `vflip`, `hmirror`, `bright` |
| `/api/ir` | `drive` = 0/1 |
| `/capture` | JPEG snapshot |
| `:81/stream` | MJPEG stream |
