# Design and Implementation of a UAV for 3D Radiation Mapping and Air-Quality Monitoring, Featuring a Custom MPC-Based Flight Control System

A UAV-based sensing and geospatial visualization platform for collecting radiation and environmental measurements, associating them with GPS positions, transmitting telemetry to a ground station, and visualizing the resulting flight track and spatial radiation estimates in 3D.

The project combines a custom-developed flight-control system, sensor acquisition, LoRa telemetry, ESP32-based ground communications, a Python WebSocket backend, and a CesiumJS dashboard.

> **Flight mode clarification:** The aircraft is manually piloted through a joystick-based radio-control link. The custom flight controller estimates attitude and performs closed-loop stabilization/control; the project should not be described as an autonomous route-following or self-piloting UAV.

---

## Project at a Glance

- **UAV platform:** Quadrotor with a custom ESP32-based flight controller.
- **Flight control:** Custom three-axis, MPC-based controller with constrained motor allocation.
- **State estimation:** Seven-state Extended Kalman Filter (EKF), using quaternion attitude representation and gyroscope-bias estimation.
- **Sensors:** GPS, Geiger–Müller radiation detector, six-axis IMU, external magnetometer, and BME680-family environmental sensor.
- **Telemetry:** LoRa packet transport with packet identifiers and CRC-16/CCITT validation.
- **Ground station:** ESP32 joystick controller with telemetry reception and Wi-Fi connectivity.
- **Backend:** Python asynchronous WebSocket server with JSON history storage and live broadcast.
- **Visualization:** CesiumJS 3D globe, flight track, live instrument panel, and an IDW-interpolated radiation point cloud.

## System Architecture

```mermaid
flowchart TD
    subgraph UAV[UAV / Airborne Unit]
        GPS[GPS Receiver]
        RAD[Geiger-Muller Detector]
        ENV[BME680-Family Sensor]
        FC[ESP32 Flight Controller]
        IMU[6-Axis IMU + External Magnetometer]
        ESC[4 ESCs and Motors]
        AIR[Airborne ESP32 Sensor / Telemetry Node]

        IMU --> FC
        FC --> ESC
        GPS --> AIR
        RAD --> AIR
        ENV --> AIR
        AIR -->|Control data over UART| FC
    end

    subgraph Ground[Ground Station]
        GND[ESP32 Joystick and Telemetry Controller]
        WIFI[Wi-Fi]
        WS[Python WebSocket Server]
        STORE[(flight_data.json)]
        WEB[CesiumJS 3D Dashboard]

        GND --> WIFI
        WIFI --> WS
        WS --> STORE
        WS --> WEB
    end

    AIR -->|Sensor packets over LoRa| GND
    GND -->|Joystick control packets over LoRa| AIR
```

The diagram is a functional overview. The airborne sensor/telemetry node and ground controller exchange control and sensor data through their respective serial and LoRa interfaces; the ground controller forwards received telemetry to the computer over Wi-Fi/WebSocket.

## Main Subsystems

### 1. Custom Flight Controller

The flight-controller firmware runs the attitude-estimation and control loop on an ESP32-S3-class board.

Implemented functions include:

- IMU acquisition over I²C and external magnetometer acquisition.
- Gyroscope and accelerometer offset calibration during startup.
- Digital biquad filtering for gyro and accelerometer measurements.
- Body-frame axis transformation for inertial and magnetic measurements.
- Nominal control-loop scheduling at **400 Hz** (2.5 ms period).
- Quaternion-based attitude estimation using a custom seven-state EKF.
- Gyroscope-bias estimation as part of the EKF state.
- Accelerometer and magnetometer measurement updates.
- Innovation gating / rejection for measurement consistency.
- Joseph-form covariance update and quaternion/covariance normalization handling.
- Joystick-based roll, pitch, yaw, and throttle command processing.
- Arming/disarming conditions, command-link timeout handling, and motor stop logic.
- Four-motor PWM output and motor-thrust allocation (50 Hz PWM configuration with 14-bit LEDC resolution in the supplied sketch).
- Fixed magnetometer offset and per-axis scale factors loaded from firmware constants; the current sketch does not perform an interactive magnetometer calibration routine at runtime.

#### EKF State Estimation

The EKF state contains four quaternion components and three gyroscope-bias components:

`x = [q0, q1, q2, q3, bgx, bgy, bgz]`

The quaternion represents the vehicle attitude. Gyroscope measurements propagate the state, while accelerometer and magnetometer observations provide measurement corrections. The implementation contains analytical state/measurement Jacobian calculations and covariance propagation/update operations.

#### MPC-Based Flight Control

The custom controller is implemented as a three-axis coupled/constrained MPC routine. Its current implementation includes:

- Roll, pitch, and yaw control channels.
- A finite prediction horizon (configured as `Np = 10` in the supplied firmware).
- Iterative optimization of the control sequence.
- A simplified coupled rotational model that includes gyroscopic coupling terms.
- Torque limits that depend on available motor-thrust margin.
- A motor-allocation stage that combines collective thrust and roll, pitch, and yaw torque requests.
- PWM conversion for the four ESC outputs.

The pilot's joystick commands provide the requested attitude/throttle inputs. The MPC controller calculates the control torques used by the motor allocator; it does not by itself provide autonomous waypoint navigation or mission planning.

### 2. Airborne Sensor Acquisition and Telemetry Node

The airborne ESP32 firmware collects and packages sensor readings.

**GPS**
- Latitude and longitude.
- Altitude in metres.
- Ground speed.
- Course over ground.
- GPS date/time fields are included in the radiation/time packet.

**Radiation**
- Geiger–Müller pulse counting using an interrupt input.
- A rolling 15-second count window is used to calculate CPM.
- A dose-rate estimate is calculated in the firmware from CPM using a fixed conversion factor.

**Environmental measurements**
- Temperature.
- Relative humidity.
- Atmospheric pressure.
- Gas resistance.
- A percentage-style gas/pollution indicator derived from gas resistance.

The supplied source uses the Adafruit BME680 library/API. Confirm the exact fitted sensor variant (BME680 or BME688) before publishing the hardware list as a definitive part specification.

#### LoRa Packet Format

Telemetry is divided into three packet types, sent in sequence:

| Packet ID | Payload | Main fields |
|---|---|---|
| `1` | GPS position | Latitude, longitude, speed, altitude, course |
| `2` | Time and radiation | Date/time fields, GPS validity flag, CPM |
| `3` | Environmental data | Temperature, pressure, humidity, pollution indicator, gas resistance |

Each packet is framed with sync bytes `0xBB 0xCC` and protected by a CRC-16/CCITT checksum (initial value `0xFFFF`, polynomial `0x1021` in the supplied implementation).

### 3. Ground Controller and Telemetry Receiver

The ground-side ESP32 firmware performs several tasks:

- Reads four analog joystick axes.
- Applies smoothing and joystick calibration/deadband mapping.
- Sends throttle, roll, pitch, and yaw commands in a compact serial control frame.
- Receives and parses the three LoRa telemetry packet types.
- Validates packet CRC before updating the telemetry values.
- Connects to Wi-Fi and forwards the latest telemetry values to the computer through WebSocket.
- Uses separate FreeRTOS tasks for joystick handling, telemetry reception, and WebSocket transmission.

The joystick control frame uses the `0xAA 0x55` header, four 16-bit control values, and an 8-bit checksum (11 bytes total).

### 4. Python WebSocket Backend

The Python server provides the bridge between the ESP32 ground controller and browser clients.

Current server functions:

- Listens for WebSocket clients on port `8080`.
- Loads previously stored measurements from `flight_data.json` at startup.
- Adds a server-side ISO timestamp to each incoming telemetry record.
- Appends new records to the in-memory history and saves the JSON file.
- Sends the full available history to a newly connected dashboard client.
- Broadcasts each new measurement to connected clients other than the sending ESP32 connection.

### 5. CesiumJS 3D Dashboard

The browser dashboard uses CesiumJS and OpenStreetMap imagery to provide a live geographic view.

Implemented interface elements include:

- Live drone marker positioned from GPS latitude, longitude, and altitude.
- Flight-path polyline built from received GPS positions.
- Heading estimate calculated from consecutive GPS positions.
- Enable/disable tracking button for the drone marker.
- Radiation dose-rate estimate and gas/pollution indicator gauges.
- Live values for speed, CPM, temperature, humidity, pressure, and connection status.
- Historical point loading when the dashboard connects.
- An IDW-based spatial interpolation of CPM values, rendered as a coloured 3D point cloud.

The current interpolation uses the collected GPS-tagged samples and displays estimated CPM values between sample locations. It is an interpolation of measured data, not a direct radiation measurement at every rendered point.

---

## Data Flow

1. The airborne sensors acquire GPS, radiation, and environmental readings.
2. The airborne ESP32 packages the readings into GPS, radiation/time, and environmental LoRa packets.
3. The ground controller receives the packets and validates their CRC.
4. The ground controller sends a combined JSON telemetry record to the Python WebSocket server over Wi-Fi.
5. The Python server timestamps and stores the record in `flight_data.json`.
6. The CesiumJS dashboard receives live updates and/or historical records and updates its instruments, marker, flight path, and radiation interpolation.

The WebSocket JSON record currently uses these field names:

| Field | Meaning |
|---|---|
| `lat`, `lng` | GPS latitude and longitude |
| `alt` | Altitude in metres |
| `spd` | Speed in km/h |
| `cpm` | Geiger–Müller counts per minute |
| `usv` | Firmware-derived dose-rate estimate |
| `temp` | Temperature in °C |
| `pres` | Atmospheric pressure in hPa |
| `hum` | Relative humidity in % |
| `pol` | Gas-resistance-derived indicator in % |
| `gas` | Gas resistance in kΩ |
| `timestamp` | Server-side ISO timestamp added by Python |

## Technology Stack

| Area | Technologies |
|---|---|
| Flight controller | ESP32 / ESP32-S3, Arduino C++ |
| State estimation | Custom EKF, quaternion attitude representation, Jacobians |
| Flight control | Custom MPC-based controller, constrained motor allocation |
| Sensors | GPS, Geiger–Müller detector, 6-axis IMU, external magnetometer, BME680-family sensor |
| Wireless telemetry | LoRa E32-class link, CRC-16/CCITT |
| Ground controller | ESP32, analog joystick inputs, FreeRTOS |
| Backend | Python, asyncio, websockets, JSON |
| Dashboard | HTML, CSS, JavaScript, CesiumJS 1.114 |
| Geospatial interpolation | Inverse Distance Weighting (IDW) |

## Repository Layout

A suggested public repository structure is:

```text
.
├── firmware/
│   ├── flight_controller/
│   │   └── sketch_dec23b.ino
│   ├── airborne_sensor_telemetry/
│   │   └── telimer_resiver.ino
│   └── ground_controller/
│       └── telmitry_trans.ino
├── backend/
│   ├── server.py
│   └── flight_data.json       # generated at runtime; do not commit flight logs by default
├── dashboard/
│   └── index.html
├── docs/
│   └── architecture.md        # optional extended documentation
├── .gitignore
└── README.md
```

The filenames above match the supplied sketches. You can rename them to clearer names when organizing the repository, but update the Arduino project folders accordingly.

## Setup Overview

### Firmware

1. Install the ESP32 Arduino board support package in the Arduino IDE.
2. Install the libraries used by the sketches, including TinyGPS++, Adafruit BME680, ESP32_SerialRMT, ArduinoJson, and ArduinoWebsockets, as applicable to each firmware target.
3. Review the pin definitions and serial connections in each sketch against the actual wiring.
4. Configure the ground-controller Wi-Fi credentials and the computer's WebSocket server address locally. The supplied controller sketch currently stores these values directly in the source; replace them with local-only configuration and do not commit real credentials or private network details.
5. Flash each sketch to its corresponding ESP32 board.

### Python WebSocket Server

Install the Python WebSocket dependency:

```bash
python -m pip install websockets
```

Save the Python server code as `server.py` (or use your chosen filename), then run:

```bash
python server.py
```

The supplied server listens on `0.0.0.0:8080` and creates/updates `flight_data.json` in its working directory.

### CesiumJS Dashboard

1. Open the dashboard HTML file in a browser or serve it from a local web server.
2. Set the WebSocket URL to the address of the computer running the Python server. `localhost` is only correct when the browser and server are running on the same computer.
3. Ensure the computer firewall allows the configured WebSocket port.

For public or remote access, use a secured deployment and `wss://`; do not expose an unauthenticated development WebSocket server directly to the public internet.

---

## Calibration, Data Interpretation, and Limitations

The following points are important when interpreting the displayed measurements:

- **Radiation dose-rate estimate:** The supplied firmware calculates `uSv` using `CPM / 151`. This is a fixed conversion used by the current implementation, not proof of a traceably calibrated dose-rate measurement. The conversion should be validated for the actual detector, tube, electronics, radiation field, and calibration reference before reporting the value as an accurate dose rate.
- **Air-quality indicator:** The current `pol` value is a heuristic derived from gas resistance. It is not a standards-based AQI value and does not identify individual pollutants or provide calibrated gas concentrations.
- **3D radiation map:** The dashboard uses IDW to estimate CPM between GPS-tagged measurements. The displayed point cloud is a modelled/interpolated field, not a direct measurement at each point.
- **Position and altitude:** GPS accuracy and the altitude reference affect the spatial placement of samples. Validate the vertical reference and GPS quality before making quantitative 3D comparisons.
- **Heading:** The dashboard estimates heading from successive GPS positions. At low speed or while stationary, this estimate may be unstable; it is not a direct display of the flight controller's magnetometer/attitude yaw.
- **Historical storage:** The current Python server holds the complete history in memory and rewrites the JSON history file when new data arrives. This is suitable for a prototype, but a database or append-oriented storage design is more appropriate for long-duration operation and large datasets.
- **Connection recovery:** The current dashboard and firmware have basic connection handling, but robust reconnect, stale-data detection, and long-duration network testing should be completed before field deployment.

## Safety

- Remove all propellers during bench testing, motor-direction checks, ESC configuration, and controller tuning.
- The supplied flight-controller startup routine currently sends a high PWM command as part of its ESC calibration sequence before sending the minimum command. Review this behaviour and follow the ESC manufacturer's calibration procedure in a controlled setup before connecting the propellers or conducting a powered test.
- Verify motor order, motor rotation direction, propeller orientation, failsafe behaviour, arming/disarming, sensor calibration, and control response before any flight.
- This repository describes a development project and is not a flight-safety certification. Conduct flight testing only in a suitable, controlled environment and in accordance with applicable local regulations.

## Current Development Status

The supplied code implements the main sensing, telemetry, data-storage, visualization, state-estimation, and MPC-based flight-control software paths. The project remains under development; hardware validation, calibration, flight testing, robustness testing, and measurement uncertainty characterization should be documented as they are completed.

## Future Work

- Replace heuristic radiation and gas-indicator conversions with documented calibration procedures and validated models.
- Add configurable flight-session management and structured long-term data storage.
- Improve WebSocket reconnection, data-quality monitoring, and telemetry-loss indicators.
- Add spatial layers for additional environmental variables where sufficient georeferenced samples are available.
- Add export tools for flight tracks and measurement datasets (for example, CSV and GeoJSON).
- Characterize interpolation accuracy and measurement uncertainty using controlled reference measurements.

## Acknowledgements

This project brings together embedded systems, control engineering, wireless communication, environmental sensing, and 3D geospatial visualization. Component and library credits should be added here as the final hardware and software dependencies are confirmed.
