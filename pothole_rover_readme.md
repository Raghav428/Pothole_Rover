# Pothole Detection and Geotagging Rover

A Wi-Fi-controlled, ESP32-based autonomous/teleoperated rover that fuses downward-facing optical Time-of-Flight (ToF) ranging with 6-axis inertial sensing (IMU) and GPS to detect, classify, and geotag road surface anomalies in real time.

> **Academic Context:** Mini-Project for *Sensors, Microcontrollers and Embedded Systems* (M.Tech Artificial Intelligence), Maulana Azad National Institute of Technology (MANIT), Bhopal — November 2026.

---

## Team

| Name | Roll Number |
| :--- | :--- |
| Raghav Goel | 26215011133 |
| Omkar Yellaram | 26215011130 |
| Pankaj Singha | 26215011127 |

---

## System Overview

A vibration spike alone cannot reliably distinguish a pothole from a raised speed bump or motor transient. This rover pairs two observations of the same wheel track:
1. **Optical Ranging (ToF):** A downward-facing sensor mounted ahead of the front wheel measures ground clearance ($\Delta r(t) = r(t) - r_0$).
2. **Inertial Response (IMU):** A chassis-mounted GY-87 (MPU6050) records vertical acceleration and angular rate when the wheel crosses that same patch of road.
3. **Geotagging (GPS):** A NEO-6M receiver supplies NMEA position fixes over UART, paired with telemetry and event logs.
4. **Onboard Web Dashboard:** The ESP32 hosts an offline Wi-Fi Access Point (`PotholeRover`) serving a live telemetry dashboard, D-pad motor controls, and one-click CSV/JSON data export.

---

## Hardware & Pinout

> **Note on Firmware vs. Report Hardware:** The project report specifies an `ESP32-WROOM-32` and a `VL53L3CX` sensor, while the current firmware (`recovered_sketch_candidate_2.cpp`) uses `GPIO 41` (specific to **ESP32-S3**) and the `Adafruit_VL53L0X` library. Adjust the pinout or library if targeting a classic ESP32 or VL53L3CX breakout.

| Subsystem | Component | Interface / Pins (ESP32-S3) | Notes |
| :--- | :--- | :--- | :--- |
| **Controller** | ESP32-S3 (or ESP32-WROOM-32) | — | Runs 10 Hz sensor loop + HTTP server |
| **Motor Driver** | L298N Dual H-Bridge | `L_FWD`: GPIO 41, `L_BWD`: GPIO 4<br>`R_FWD`: GPIO 7, `R_BWD`: GPIO 6 | Jumpers **ON** `ENA`/`ENB`; PWM applied directly to `IN1`–`IN4` |
| **IMU** | GY-87 (MPU6050) | I2C Bus 0 (`Wire`): SDA 8, SCL 9 | Address `0x68` / `0x69`; ±4g accel, ±500°/s gyro, 21 Hz LPF |
| **ToF Sensor** | VL53L0X / VL53L3CX | I2C Bus 1 (`VL53Wire`): SDA 11, SCL 12 | Address `0x29`; mounted ahead of front wheel |
| **GPS** | u-blox NEO-6M | UART1 (`GPS`): RX 16, TX 17 | 9600 baud, ceramic patch antenna facing up |
| **Power** | 2S Li-ion Pack + USB-C 2S Charger | Rocker switch on drive supply | Common ground required between L298N and ESP32 |

---

## Firmware Architecture

The firmware operates non-blockingly in `loop()`, serving HTTP requests and parsing incoming GPS bytes continuously while sampling the IMU and ToF sensor at **10 Hz** (every 100 ms):

* **Auto-Calibration:** At boot (and via `/cal`), `calibrateSensors()` averages 15 samples on flat ground to establish baseline clearance (`baseDist`) and vertical acceleration (`baseAz`).
* **Temporal Analysis:** Maintains a 12-sample (1.2 s) sliding window tracking ToF clearance deviations ($\ge 10\text{ mm}$) and vertical acceleration disruptions ($\ge 1.8\text{ m/s}^2$).
* **3-Class Surface Classification (`roadState`):**
  * `0` — **Clear Surface**
  * `1` — **Single Pothole** (transient clearance drop + recovery window)
  * `2` — **Bad Road / Rough Terrain** (sustained ToF and IMU disruptions across the window)
  * Combines a 3-class linear softmax model with a deterministic threshold guard.
* **Skid-Steer Motor Control:** Maps speed limit (35%–100%) to PWM and applies a torque boost (`+75`, clamped to `230–255`) during left/right turns.

---

## Setup & Flashing (Arduino IDE)

1. **Prepare the Sketch:**
   Create a new sketch in Arduino IDE (e.g., `PotholeRover.ino`), paste the firmware code, and remove any `#line` directives or auto-generated prototypes if using a recovered `.cpp` file.
2. **Install Board Support:**
   In **Tools → Board → Boards Manager**, install **esp32** by Espressif Systems and select your board (e.g., **ESP32S3 Dev Module**).
3. **Install Required Libraries:**
   In **Sketch → Include Library → Manage Libraries**, install:
   * `TinyGPSPlus` (Mikal Hart)
   * `Adafruit MPU6050`
   * `Adafruit Unified Sensor`
   * `Adafruit VL53L0X`
4. **Upload & Verify:**
   Flash the board and open the Serial Monitor at `115200` baud. You should see:
   ```text
   AP Started. Connect to PotholeRover -> http://192.168.4.1
   ```

---

## Usage & Web Dashboard

1. Power on the rover on a flat surface so startup calibration establishes an accurate baseline.
2. Connect your phone or laptop to the Wi-Fi network:
   * **SSID:** `PotholeRover`
   * **Password:** `rover1234`
3. Open a browser and navigate to **`http://192.168.4.1`**.

### Dashboard Features
* **Live Status Banner:** Color-coded road state (`SURFACE CLEAR`, `SINGLE POTHOLE`, `BAD ROAD / ROUGH TERRAIN`) with confidence percentage.
* **Drive Controls:** Touch-friendly D-pad (hold to move, release to stop), emergency `STOP` button, speed limit slider (35%–100%), and `Re-Calibrate` button.
* **Real-Time Charts:** 60-point rolling graphs for ToF Distance (mm), Accelerometer (X/Y/Z), Gyroscope (X/Y/Z), and EdgeAI Confidence (%).
* **Data Logger:** Start/Stop recording in the browser and download timestamped runs as **CSV** (`pothole_rover_log.csv`) or **JSON** (`pothole_rover_log.json`).

### HTTP API Endpoints

| Endpoint | Method | Description |
| :--- | :--- | :--- |
| `/` | `GET` | Serves the embedded HTML/JS telemetry dashboard |
| `/cmd?c=<dir>` | `GET` | Motor command: `fwd`, `bwd`, `left`, `right`, or `stop` |
| `/speed?v=<pct>` | `GET` | Sets max motor speed percentage (`35`–`100`) |
| `/cal` | `GET` | Stops motors and re-runs flat-ground sensor calibration |
| `/data` | `GET` | Returns current telemetry, GPS fix, and classification state as JSON |

---

## Verification & Evaluation Protocol

As detailed in the project report, field validation should be conducted at the **crossing level** using labeled test routes (flat road, raised bump, and shallow depression):

1. **Calibration Sequence:** Record stationary baselines, level-road powered runs (to characterize motor vibration), and repeated marked crossings.
2. **Metrics to Report:**
   * **Pothole Recall:** $TP / (TP + FN)$
   * **Detection Precision:** $TP / (TP + FP)$
   * **Bump False-Alarm Rate:** Bump passes flagged as potholes / total labeled bump passes
   * **Geotag Availability:** Detected events with a valid, fresh GPS fix / all detected events
   * **Position Repeatability:** Spatial spread of recorded coordinates across repeated passes at a marked location

---

## Known Limitations & Future Work

* **Motor Watchdog:** Add a server-side heartbeat timeout in `loop()` to automatically stop the motors if Wi-Fi disconnects while a drive button is held.
* **ML Model Training:** Replace the hand-tuned softmax weights and deterministic override with a model trained and evaluated on held-out labeled runs.
* **Time-Lag Alignment:** Explicitly model the geometric delay $\tau \approx L / v$ between the forward ToF beam and front-wheel impact across varying speeds.