# Design and Implementation of a UAV for 3D Radiation Mapping and Air-Quality Monitoring, Featuring a Custom MPC-Based Flight Control System

A UAV-based sensing and geospatial visualization platform designed to collect radiation and environmental measurements, associate them with GPS positions, transmit telemetry to a ground station, and visualize the resulting flight track and spatial radiation estimates in 3D.

The project combines a custom-developed flight-control system, embedded sensor integration, LoRa telemetry, ESP32-based ground communications, a Python WebSocket server, and a CesiumJS 3D dashboard.

> **Flight mode clarification:** The aircraft is manually piloted through a joystick-based radio-control link. The custom flight controller estimates attitude and performs closed-loop stabilization and control. It does not provide autonomous route-following or self-piloting.

---

## Project at a Glance

- **UAV Platform:** Quadrotor with a custom ESP32-based flight controller.
- **Flight Control:** Custom three-axis MPC-based controller with constrained motor allocation.
- **State Estimation:** Seven-state Extended Kalman Filter (EKF), using quaternion attitude representation and gyroscope-bias estimation.
- **Sensors:** GPS, Geiger–Müller radiation detector, six-axis IMU, external magnetometer, and BME680-family environmental sensor.
- **Telemetry:** LoRa wireless communication with packet identifiers and CRC-16/CCITT validation.
- **Ground Station:** ESP32 joystick controller with telemetry reception and Wi-Fi connectivity.
- **Backend:** Python asynchronous WebSocket server for real-time telemetry communication.
- **Visualization:** CesiumJS 3D globe, live flight tracking, instrument panel, and IDW-interpolated radiation point cloud.

## System Architecture

```mermaid
flowchart TD
    subgraph UAV[UAV / Airborne Unit]
        GPS[GPS Receiver]
        RAD[Geiger-Muller Detector]
        ENV[Environmental Sensor]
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
        PY[Python WebSocket Server]
        WEB[CesiumJS 3D Dashboard]

        GND --> WIFI
        WIFI --> PY
        PY --> WEB
    end

    AIR -->|Sensor packets over LoRa| GND
    GND -->|Joystick control packets over LoRa| AIR
```

The airborne sensor/telemetry node and ground controller exchange control and sensor data through their respective serial and LoRa interfaces. The ground controller forwards received telemetry to the computer over Wi-Fi using WebSocket communication.

## Main Subsystems

### 1. Custom Flight Controller

The flight-controller firmware runs the attitude-estimation and control loop on an ESP32-S3-class board.

Implemented functions include:

- IMU acquisition over I²C and external magnetometer acquisition.
- Gyroscope and accelerometer offset calibration during startup.
- Digital biquad filtering for gyroscope and accelerometer measurements.
- Body-frame axis transformation for inertial and magnetic measurements.
- Nominal control-loop scheduling at **400 Hz** (2.5 ms period).
- Quaternion-based attitude estimation using a custom seven-state EKF.
- Gyroscope-bias estimation as part of the EKF state.
- Accelerometer and magnetometer measurement updates.
- Innovation gating and rejection for measurement consistency.
- Joseph-form covariance update and quaternion/covariance normalization.
- Joystick-based roll, pitch, yaw, and throttle command processing.
- Arming/disarming conditions, command-link timeout handling, and motor-stop logic.
- Four-motor PWM output and motor-thrust allocation.

#### EKF State Estimation

The EKF state contains four quaternion components and three gyroscope-bias components:

`x = [q0, q1, q2, q3, bgx, bgy, bgz]`

The quaternion represents the vehicle attitude. Gyroscope measurements propagate the state, while accelerometer and magnetometer observations provide measurement corrections. The implementation includes analytical state and measurement Jacobian calculations, covariance propagation, and measurement updates.

#### MPC-Based Flight Control

The custom controller is implemented as a three-axis coupled and constrained MPC routine. Its current implementation includes:

- Roll, pitch, and yaw control channels.
- A finite prediction horizon.
- Iterative optimization of the control sequence.
- A simplified coupled rotational model that includes gyroscopic coupling terms.
- Torque limits based on available motor-thrust margin.
- Motor allocation combining collective thrust with roll, pitch, and yaw torque requests.
- PWM conversion for the four ESC outputs.

The pilot's joystick commands provide the requested attitude and throttle inputs. The MPC controller calculates the control torques used by the motor allocator; it does not provide autonomous waypoint navigation or mission planning.

### 2. Airborne Sensor Acquisition and Telemetry Node

The airborne ESP32 firmware collects and packages sensor readings.

**GPS**
- Latitude and longitude.
- Altitude in metres.
- Ground speed.
- Course over ground.
- GPS date and time information.

**Radiation**
- Geiger–Müller pulse counting using an interrupt input.
- A rolling 15-second count window for calculating CPM.
- Dose-rate estimation from CPM using a fixed conversion factor.

**Environmental Measurements**
- Temperature.
- Relative humidity.
- Atmospheric pressure.
- Gas resistance.
- A percentage-style gas/pollution indicator derived from gas resistance.

The supplied source uses the Adafruit BME680 library/API. Confirm the exact fitted sensor variant (BME680 or BME688) before publishing the hardware list as a definitive part specification.

#### LoRa Packet Format

Telemetry is divided into three packet types, sent in sequence:

| Packet ID | Payload | Main Fields |
|---|---|---|
| `1` | GPS position | Latitude, longitude, speed, altitude, course |
| `2` | Time and radiation | Date/time fields, GPS validity flag, CPM |
| `3` | Environmental data | Temperature, pressure, humidity, pollution indicator, gas resistance |

Each packet is framed with sync bytes `0xBB 0xCC` and protected by a CRC-16/CCITT checksum.

### 3. Ground Controller and Telemetry Receiver

The ground-side ESP32 firmware performs several tasks:

- Reads four analog joystick axes.
- Applies smoothing, joystick calibration, and deadband mapping.
- Sends throttle, roll, pitch, and yaw commands in a compact serial control frame.
- Receives and parses the three LoRa telemetry packet types.
- Validates packet integrity using CRC before updating telemetry values.
- Connects to Wi-Fi and forwards telemetry to the computer through WebSocket communication.
- Uses separate FreeRTOS tasks for joystick handling, telemetry reception, and WebSocket transmission.

### 4. Python WebSocket Backend

The Python server provides the communication bridge between the ESP32 ground controller and browser clients.

Its responsibilities include:

- Establishing a WebSocket server on port `8080`.
- Receiving real-time telemetry from the ground controller.
- Managing connected dashboard clients.
- Forwarding incoming telemetry measurements to connected browser clients.
- Handling client connections and disconnections.

### 5. CesiumJS 3D Dashboard

The browser dashboard uses CesiumJS and OpenStreetMap imagery to provide a live geographic view.

Implemented interface elements include:

- Live drone marker positioned using GPS latitude, longitude, and altitude.
- Flight-path polyline built from received GPS positions.
- Heading estimate calculated from consecutive GPS positions.
- Enable/disable tracking button for the drone marker.
- Radiation dose-rate and gas/pollution indicator gauges.
- Live values for speed, CPM, temperature, humidity, pressure, and connection status.
- IDW-based spatial interpolation of CPM values, rendered as a coloured 3D point cloud.

The interpolation uses collected GPS-tagged measurements to estimate CPM values between sample locations. It represents an interpolated field, not a direct radiation measurement at every rendered point.

---

## Data Flow

1. Airborne sensors acquire GPS, radiation, and environmental measurements.
2. The airborne ESP32 packages sensor readings into separate GPS, radiation/time, and environmental telemetry packets.
3. The ground controller receives the LoRa packets and validates their integrity.
4. The ground controller forwards the received telemetry to the Python server over Wi-Fi.
5. The Python WebSocket server distributes incoming telemetry to connected browser clients.
6. The CesiumJS dashboard updates its instruments, drone position, flight path, and 3D radiation visualization in real time.

## Technology Stack

| Area | Technologies |
|---|---|
| Flight Controller | ESP32 / ESP32-S3, Arduino C++ |
| State Estimation | Custom EKF, quaternion attitude representation, Jacobians |
| Flight Control | Custom MPC-based controller, constrained motor allocation |
| Sensors | GPS, Geiger–Müller detector, 6-axis IMU, external magnetometer, BME680-family sensor |
| Wireless Telemetry | LoRa E32-class modules, CRC-16/CCITT |
| Ground Controller | ESP32, analog joystick inputs, FreeRTOS |
| Backend | Python, asyncio, WebSockets |
| Dashboard | HTML, CSS, JavaScript, CesiumJS 1.114 |
| Geospatial Interpolation | Inverse Distance Weighting (IDW) |

## Repository Layout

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
│   └── server.py
├── dashboard/
│   └── index.html
├── docs/
│   └── architecture.md
├── .gitignore
└── README.md
```

The filenames above reflect the supplied sketches. They can be renamed to clearer names when organizing the repository, provided the corresponding Arduino project folders are updated.

## Setup Overview

### Firmware

1. Install the ESP32 Arduino board support package in Arduino IDE.
2. Install the libraries used by the sketches, including TinyGPS++, Adafruit BME680, ESP32_SerialRMT, and the required communication libraries.
3. Review pin definitions and serial connections against the actual wiring.
4. Configure Wi-Fi credentials and the computer's WebSocket server address locally. Do not publish private credentials or network details.
5. Flash each sketch to its corresponding ESP32 board.

### Python WebSocket Server

Install the Python WebSocket dependency:

```bash
python -m pip install websockets
```

Save the Python server code as `server.py`, then run:

```bash
python server.py
```

The server listens on `0.0.0.0:8080`.

### CesiumJS Dashboard

1. Open the dashboard HTML file in a browser or serve it from a local web server.
2. Set the WebSocket URL to the computer's network address and port where the Python server is running.
3. Ensure the computer firewall allows the configured WebSocket port.

For public or remote access, use a secured deployment and `wss://`. Do not expose an unauthenticated development WebSocket server directly to the public internet.

---

## Calibration, Data Interpretation, and Limitations

- **Radiation dose-rate estimate:** The firmware calculates `uSv` using a fixed CPM conversion factor. This does not establish a traceably calibrated dose-rate measurement. The conversion should be validated against the actual detector and an appropriate calibration reference.
- **Air-quality indicator:** The `pol` value is a heuristic derived from gas resistance. It is not a standards-based AQI value and does not identify individual pollutants or provide calibrated gas concentrations.
- **3D radiation map:** The dashboard uses IDW to estimate CPM between GPS-tagged measurements. The displayed point cloud is an interpolated model, not a direct measurement at every point.
- **Position and altitude:** GPS accuracy and altitude reference affect the spatial placement of samples. Validate GPS quality and the vertical reference before making quantitative 3D comparisons.
- **Heading:** The dashboard estimates heading from successive GPS positions. At low speed or while stationary, this estimate may be unstable; it is not a direct display of the flight controller's magnetometer or attitude yaw.
- **Connection recovery:** Reconnection handling, stale-data detection, and long-duration network testing should be completed before field deployment.

## Safety

- Remove all propellers during bench testing, motor-direction checks, ESC configuration, and controller tuning.
- Review the ESC startup and calibration sequence and follow the ESC manufacturer's procedure in a controlled setup.
- Verify motor order, motor rotation direction, propeller orientation, failsafe behaviour, arming/disarming, sensor calibration, and control response before flight.
- This repository describes a development project and is not a flight-safety certification. Conduct flight testing only in a suitable, controlled environment and in accordance with applicable local regulations.

## Current Development Status

The supplied code implements the main sensing, telemetry, visualization, state-estimation, and MPC-based flight-control software paths. The project remains under development. Hardware validation, calibration, flight testing, robustness testing, and measurement uncertainty characterization should be documented as they are completed.

## Future Work

- Replace heuristic radiation and gas-indicator conversions with documented calibration procedures and validated models.
- Improve WebSocket reconnection, data-quality monitoring, and telemetry-loss indicators.
- Add spatial layers for additional environmental variables where sufficient georeferenced samples are available.
- Add export tools for flight tracks and measurement datasets, such as CSV and GeoJSON.
- Characterize interpolation accuracy and measurement uncertainty using controlled reference measurements.

## Acknowledgements

This project brings together embedded systems, control engineering, wireless communication, environmental sensing, and 3D geospatial visualization. Component and library credits should be added as the final hardware and software dependencies are confirmed.
