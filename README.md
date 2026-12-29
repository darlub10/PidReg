# PidReg - ESP32-C6 PID Temperature Regulation System

A complete PID temperature regulation system with web interface for ESP32-C6.

## Features

- **PID Temperature Controller** - Floating-point PID (P + I with conditional-integration anti-windup, derivative-on-measurement) with time-proportional PWM output
- **MAX6675 Thermocouple Sensor** - SPI driver with open-thermocouple detection; measurements are EMA-filtered and validity-checked by the measurement task
- **On-Device Autotune** - Åström–Hägglund relay-feedback autotuning (Tyreus–Luyben rule) runnable from the web UI or calibration tool
- **Web Interface** - Device AP or router Wi-Fi mode, configurable from the web UI and saved across firmware updates
- **Host Logger & Calibration GUI** - Single-file NiceGUI app (`scripts/pid_ws_logger_gui.py`) for `/log` WebSocket telemetry, CSV capture, FOPDT identification, and closed-loop previews
- **Relay Control** - Output control for heating/cooling devices
- **LED Indicators** - RGB LED (WS2812) and PWM LED for visual status
- **OLED Display** - Real-time status display and EC11 rotary encoder menu (if connected)
- **Multi-Point Temperature Profile** - Up to 10 configurable temperature setpoints with linear interpolation

## Hardware Requirements

### ESP32-C6 Development Board
- ESP32-C6 (any variant)
- USB cable for programming and power

### Temperature Sensor
- MAX6675 thermocouple module (K-type thermocouple)
- SPI wiring: SO (MISO) → GPIO 19, CS → GPIO 5, SCK → GPIO 18, MOSI → GPIO 20 (unused by the sensor, kept for the SPI bus)
- Pin assignments are configurable in `idf.py menuconfig` (see `main/Kconfig.projbuild`)

### Output Control
- Relay module connected to GPIO 11
- Optional PWM LED on GPIO 10
- On-board WS2812 RGB LED on GPIO 8 (status indicator)

### Optional
- OLED display (I2C)

## GPIO Pin Assignment

| GPIO | Function | Direction | Notes |
|------|----------|-----------|-------|
| 1 | EC11 encoder button | Input | Rotary encoder with push switch |
| 2 | EC11 encoder TRA | Input | Quadrature A |
| 3 | EC11 encoder TRB | Input | Quadrature B |
| 5 | MAX6675 CS | Output | SPI chip select |
| 6 | OLED SDA | I/O | I2C data (SH1106) |
| 7 | OLED SCL | Output | I2C clock (SH1106) |
| 8 | WS2812 RGB LED | Output | On-board status LED (RMT) |
| 10 | PWM LED | Output | Optional (LEDC) |
| 11 | Relay Control | Output | PID output control (pin/polarity in menuconfig) |
| 18 | MAX6675 SCK | Output | SPI clock |
| 19 | MAX6675 SO/MISO | Input | SPI data from sensor |
| 20 | MAX6675 SI/MOSI | Output | SPI data to sensor (unused by MAX6675) |

Default pins above; all are changeable via `idf.py menuconfig` and stored in `sdkconfig`.

## Software Architecture

### Main Components

**`main.c`** - Application entry point
- Wi-Fi initialization (device AP by default; saved router-client settings live in NVS)
- Task creation and management
- Display update task (1 second period)

**`temp_reg.c/h`** - Regulation Service
- Coordinates the floating-point PID (`domain/pid_controller.c`), autotuner (`domain/pid_autotune.c`), and profile engine (`domain/profile_engine.c`)
- `IDLE -> RUNNING -> FAULT` state machine with mutex-guarded status snapshots
- Time-proportional PWM output (default 10 second cycle, 1% resolution)
- Relay state management

**`MAX6675_TempSensor.c/h`** - MAX6675 SPI Driver
- SPI read with open-thermocouple (bit 2) detection
- 12-bit conversion result, 0.25°C resolution
- Idempotent init; non-blocking conversion start (`max6675_start_conversion`)

**`temp_measurement.c/h`** - Measurement Task
- Periodic sampling (~every 250 ms conversion) with EMA filtering
- Thread-safe snapshot (`temp_measurement_get_snapshot`): temperature is `valid` only if the sensor is available, at least one read succeeded, and the last success is younger than 3 s
- Regulation refuses to run on an invalid snapshot (sensor FAULT: relay off, fault persisted to NVS)

**`config_store.c/h`** - Configuration Store
- Single RAM owner of persisted settings (points, point mode, mode, PID gains, PWM params); the only writer to NVS
- All readers (HTTP, menu, regulation) use the RAM cache instead of opening NVS per request

**`http_serv.c/h`** - HTTP Server
- Configuration web interface
- Status monitoring API
- PID parameter adjustment
- Temperature profile management

**`relay_control.c/h`** - Relay Output
- GPIO 11 control
- On/Off state management

**`led_control.c/h`** - LED Indicators
- WS2812 RGB LED control (status indication)
- PWM LED control (optional)
- Green = Idle, Red = Regulating

**`app_display.c` & `app_menu.c/h`** - Display & Menu Interface
- Real-time temperature/status rendering and EC11 rotary encoder menu

**`nvm_param.c/h`** - Non-Volatile Storage
- PID parameters persistence
- Temperature profile storage

## Building and Flashing

### Prerequisites
- ESP-IDF v6.1.1 or later
- ESP32-C6 development board

### Build Commands

```bash
# Configure the project (optional, uses existing sdkconfig)
idf.py menuconfig

# Build the project
idf.py build

# Flash to ESP32-C6 and open serial monitor
idf.py -p COM3 flash monitor

# Or flash to specific port
idf.py -p <YOUR_PORT> flash monitor
```

### Configuration Options

Defaults live in `main/Kconfig.projbuild` (Wi-Fi AP credentials/channel, relay GPIO/polarity, sensor/display/encoder pins). `sdkconfig.defaults` only enables log timestamps. Your choices are saved in `sdkconfig` (git-ignored). Change settings with:

```bash
idf.py menuconfig   # Wi-Fi Access Point, Hardware Features, ...
```

Wi-Fi setup is done at runtime from the device web page (`/wifi`), not compiled
into the firmware by default. To optionally provide first-boot router defaults,
copy `.env.example` to `.env` and set `WIFI_MODE=STA`, `WIFI_SSID`, and
`WIFI_PASSWORD`. `.env` is ignored by Git. Values from this file are embedded
in the generated firmware, so only use it for private local builds and do not
share those build artifacts. Placeholder values in `.env.example` are rejected
as credentials. If there are no saved settings, valid `.env` station settings
are saved to the ESP32's separate `wifi_cfg` NVS namespace on first boot; saved
NVS settings take precedence over later `.env` changes.

Alternatively, connect to the device AP, open `http://192.168.4.1/wifi`, choose
device AP or router Wi-Fi, and enter the router SSID/password. The password is
stored in the ESP32's separate `wifi_cfg` NVS namespace; it is not shown on the
setup page or written to source files unless you opt into the `.env` build
defaults. An empty web password field keeps the saved password. If no settings
have been saved or supplied in `.env`, AP mode remains the default. If router
connection fails after retries, the device falls back to its AP so the setup
page remains reachable.

Normal `idf.py -p <PORT> flash` updates the application and preserves NVS Wi-Fi
settings. `idf.py erase-flash` erases the entire flash, including Wi-Fi
credentials and saved regulator configuration; avoid it for routine firmware
updates.

## Usage

### 1. Power On and Connect

With no saved Wi-Fi settings:
1. ESP32-C6 creates a Wi-Fi Access Point
2. **SSID**: `ESP32C6-AP` (default; menuconfig → Wi-Fi Access Point)
3. **Password**: `haslo1234` (default; menuconfig → Wi-Fi Access Point)
4. Connect your device to this network

### 2. Access Web Interface

Open browser and navigate to:
```
http://192.168.4.1
```

In router mode, connect your computer to the same router Wi-Fi and use the IP
address shown on the OLED INFO screen or in the serial log. The router's client
list can also show the device's assigned address. To switch modes later, open
the web UI and use **Wi-Fi Setup**.

**Security note:** the web UI/API has no application-level login or TLS. In
router mode, other devices on that Wi-Fi network can reach the controls. The
setup page is available in both modes; use router mode only on a trusted
network.

### 3. Configure Temperature Profile

The web interface allows you to:
- Set up to 10 temperature points
- Configure start/end temperatures
- Set duration for each segment
- Enable/disable individual points

### 4. Adjust PID Parameters

Default PID gains:
- **Kp** (Proportional): 10
- **Ki** (Integral): 0
- **Kd** (Derivative): 0

Adjust via web interface for optimal control.

### 5. Start/Stop Regulation

- **Start**: Begin temperature regulation according to profile
- **Stop**: Halt regulation and turn off relay

### 6. Monitor Status

- **LED Indicators**:
  - Green: Idle/Stopped
  - Red: Regulating active
- **Web Interface**: Real-time temperature, setpoint, and PWM duty cycle
- **Serial Monitor**: Detailed logging

### 7. Telemetry Logging (CSV)

This project exposes a `/log` WebSocket endpoint that can stream temperature samples to a host PC.

GUI logger:

```bash
python -m pip install -r scripts/requirements.txt
python scripts/pid_ws_logger_gui.py
```

Outputs are written under `scripts/output/pid_ws_logger/` by default:
- `temp_samples.csv`
- `step_response.csv`

## Temperature Measurement

### MAX6675 Configuration

The temperature sensor uses:
- **12-bit resolution** (0.25°C per LSB)
- **Conversion time**: up to ~220 ms (measurement task waits 250 ms between samples)
- **Filtering**: exponential moving average in `temp_measurement`
- **Validity**: a snapshot is invalid if the sensor reported an error/open thermocouple or no read succeeded within 3 s — regulation then stops and latches a `SENSOR_FAULT`

### Wiring

```
MAX6675 VCC  →  ESP32-C6 3.3V (or 5V per module datasheet; SO level must match)
MAX6675 GND  →  ESP32-C6 GND
MAX6675 SCK  →  ESP32-C6 GPIO 18
MAX6675 CS   →  ESP32-C6 GPIO 5
MAX6675 SO   →  ESP32-C6 GPIO 19
MAX6675 SI   →  ESP32-C6 GPIO 20 (not driven by MAX6675; wiring optional)
Thermocouple + / − → MAX6675 K-type terminals
```

### Expected Performance

- **Update Rate**: ~4 samples/second raw, EMA-filtered value used by the PID (PID tick 100 ms)
- **Range**: 0°C to +1023.75°C (MAX6675); open circuit reported separately instead of a fake temperature

## PID Controller

### Operation

The PID controller:
1. Reads the filtered measured temperature from the MAX6675 measurement task (only when the snapshot is valid; otherwise regulation faults safely)
2. Calculates error vs. requested temperature (from profile)
3. Computes PID output (0-100%)
4. Drives relay using time-proportional control

### Time-Proportional PWM

- **Default Cycle**: 10 seconds
- **Resolution**: 1% (100ms steps)
- **Example**: 30% output = 3 seconds ON, 7 seconds OFF per cycle

### Relay Update

Relay state is updated every 1 second to ensure accurate PWM timing within the cycle.

## HTTP API Endpoints

State-changing endpoints are **POST only** (start/stop are not GET links):
`POST /on`, `POST /off`. Configuration/reading endpoints:

### GET /
Main page with live status

### GET /config
Configuration page with PID parameters, curve points and point mode

### POST /on · POST /off
Start regulation (saved point/curve mode; refused with JSON error if the
sensor snapshot is invalid or the profile is empty) / stop regulation and clear fault

### POST /set
Submit temperature profile configuration (JSON array of points)

### POST /save
Persist PID gains + PWM parameters (+ optional points) to NVS

### GET /point · POST /point
Read / save point-mode temperature and duration

### GET /mode · POST /mode
Read / save regulation mode (0 = point, 1 = curve)

### GET /profile
Saved curve profile as JSON

### WS /log
Telemetry stream: `{"type":"temp_batch",...}` float samples; on connect one
`{"type":"info","code":"no_persistence","dropped":N}` frame

### GET /status
Get current status (JSON). Legacy fields (`measured`, `target`, `elapsed`,
`remaining`, `regulating`, `session_id`, `mode`, `point_temp`, `point_time`,
`curve_temp`, `curve_time`) plus PRD fields; temperatures are `null` when
there is no valid measurement:
```json
{
  "regulating": true,
  "measured": 24.5,
  "target": 30.0,
  "elapsed": 120,
  "remaining": 480,
  "total": 600,
  "pwm_duty": 45,
  "session_id": 3,
  "mode": 1,
  "point_temp": 25,
  "point_time": 60,
  "curve_temp": 30,
  "curve_time": 600,
  "sensor_error": false,
  "system_error": null,
  "error_code": 0
}
```

## Hardware smoke checklist

Manual bench steps after flashing (heater load disconnected or on a safe test load):

1. **Flash + boot**: `idf.py -p <PORT> flash monitor` — firmware boots, relay stays OFF, and serial output shows Wi-Fi mode and address.
2. **Connect to web UI**: in AP mode, join SSID `ESP32C6-AP` (default; menuconfig → Wi-Fi Access Point) with the configured password (default `haslo1234`) and open `http://192.168.4.1`. In router mode, join the same router Wi-Fi as the ESP32 and open its `STA IP Address`.
3. **No thermocouple**: boot (or run) with the thermocouple disconnected → relay OFF, `GET /status` shows `"sensor_error": true` (with `measured`/`target` `null`), OLED shows `--.-` for the measured temperature.
4. **Valid regulation run**: connect the thermocouple, start regulation (POST `/on`, or the web Start button) with a short profile → relay cycles, `pwm_duty` tracks the PID output, and regulation completes and auto-stops at profile end (`regulating` back to `0`, relay OFF).
5. **Disconnect mid-run**: pull the thermocouple while regulating → FAULT latches: relay OFF immediately, `/status` shows `sensor_error: true`, `system_error: "SENSOR_FAULT"`, `error_code: 1`; reconnecting the sensor alone does not restart heating.
6. **Stop clears fault**: press Stop (POST `/off`) → fault clears (`sensor_error: false`, `system_error: null`, `error_code: 0` once the sensor snapshot is valid again); a subsequent Start works normally.
7. **Watchdog**: skip unless you can hang a task safely (e.g. a debug build that deliberately blocks a fed task) — expected behaviour is a safe shutdown (relay OFF) and a controlled restart with the fault persisted. Do not hang tasks on production hardware driving a real load.
8. **OLED INFO screen**: navigate the EC11 menu to INFO → it shows AP/router mode and the active IP; AP mode also pages through the AP password, never the router password.

## Troubleshooting

### Temperature Sensor Issues

**Symptom**: sensor FAULT / `sensor_error: true` in `/status`, regulation refuses to start
- Check MAX6675 SPI wiring (SCK GPIO 18, CS GPIO 5, SO GPIO 19) and module power
- Check the thermocouple is firmly connected — an open thermocouple sets the MAX6675 fault bit
- Keep thermocouple leads away from relay/heater noise; shorten SPI leads
- Try a different thermocouple or MAX6675 module

**Symptom**: Temperature stuck at one value
- Check the thermocouple is actually in the measured medium
- Watch the periodic measurement log and `/status` `measured` value

### WiFi Connection Issues

**Cannot connect to Wi-Fi**:
- Check the SSID/password in **Wi-Fi Setup**, save, and reboot; confirm the ESP32 is within router range.
- Verify SSID "ESP32C6-AP" is visible (or your menuconfig SSID)
- Check password: "haslo1234" (or your menuconfig password)
- Wait for Wi-Fi startup/connection messages in the serial log.

**Cannot access web interface**:
- In AP mode, confirm connected to ESP32-C6 AP and try `http://192.168.4.1` (not https).
- In STA mode, connect your computer to the same router and use the logged `STA IP Address`.
- Check serial monitor for "HTTP server started on port 80"

### Relay Not Activating

**Relay never turns on**:
- Check GPIO 11 wiring
- Verify regulation is started (LED should be red)
- Check PWM output is >0% (view in web interface)
- Ensure PID output is sufficient (increase Kp if needed)

## Serial Monitor Output

### Successful Operation

```
I (xxx) WIFI: WiFi AP initialized. SSID:ESP32C6-AP channel:1 max_conn:4
I (xxx) TEMP_MEAS: Temperature: 24.0°C
I (xxx) TEMP_REG: Regulation started
I (xxx) TEMP_REG: New PWM cycle started - PWM duty set to: 45%
```

### Enable Debug Logging

Add to `app_main()` in `main.c`:
```c
esp_log_level_set("TEMP_REG", ESP_LOG_DEBUG);
esp_log_level_set("TEMP_MEAS", ESP_LOG_DEBUG);
```

## Project Structure

```
PidReg/
├── main/                   # ESP-IDF component, layered folders inside
│   ├── main.c              # Composition root / entry point (boot order)
│   ├── app/                # Application services: temp_reg (regulation),
│   │                       # config_store, app_wdg, pid_log (telemetry)
│   ├── domain/             # Pure logic (host-tested): pid_controller,
│   │                       # pid_autotune, profile_engine, regulation_types
│   ├── hal/                # Hardware seams: hal_temp_sensor, hal_display
│   ├── drivers/            # Devices: MAX6675, SH1106, EC11, relay, LED,
│   │                       # temp_measurement
│   ├── platform/           # ESP-IDF infra: nvm_param, wifi, http_serv,
│   │                       # log_ws, utils_stack
│   ├── presentation/       # Web/OLED UI: web_pages, api_handlers,
│   │                       # app_menu, app_display
│   └── CMakeLists.txt      # Component build (all layer dirs on include path)
├── docs/                   # API_SCHEMA, PINOUT, PRD, AI_CODING_GUIDE
├── scripts/                # Host calibration/logging GUI (pid_ws_logger_gui.py)
├── tests/                  # Host-side Unity tests and /status validator
├── CMakeLists.txt          # Project build
├── sdkconfig               # Project configuration (git-ignored)
└── README.md               # This file
```

## Technical Specifications

- **Target**: ESP32-C6
- **ESP-IDF Version**: v6.1.1
- **Build System**: CMake
- **Temperature Range**: 0°C to +1023.75°C (MAX6675 + K-type thermocouple; open circuit detected)
- **Temperature Resolution**: 0.25°C (12-bit)
- **PID Update Rate**: 10 Hz tick, time-proportional PWM (default 10 s cycle)
- **Temperature Measurement Rate**: ~4 readings/second, EMA-filtered
- **WiFi**: AP or STA mode, 2.4 GHz
- **HTTP Server**: Port 80

## License

This project is licensed under the MIT License — see [LICENSE](LICENSE).
Third-party components (ESP-IDF, `espressif/led_strip`, `espressif/cjson`, Unity) retain their own licenses.

## Version

**Current Version**: develop branch  
**Last Updated**: December 2026
