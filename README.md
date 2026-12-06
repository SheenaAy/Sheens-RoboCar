# Sheens-RoboCar
RoboCar - A 3-phase project

# Autonomous 4-Channel IR Line-Following Robot (Phase 1)

An embedded closed-loop differential-drive line-following robot built on an **Arduino UNO R3**. This repository contains the **Phase 1 baseline firmware** featuring a 4-state Finite-State Machine (FSM), differential PWM motor control, real-time visual cornering feedback, a line-loss safety watchdog, and non-blocking 10 Hz CSV Serial telemetry.

---

## Project Roadmap

This project is structured across three iterative development phases:

- **Phase 1 (Current):** Bare-metal implementation on **Arduino UNO R3** (`5V` logic) using a 4-channel digital IR comparator array, discrete multi-zone differential PWM control, and USB UART CSV logging.
- **Phase 2 (Planned):** Migration to **ESP32** (`3.3V` logic) with analog reflectance calibration, continuous **PID** steering control, and wireless Wi-Fi/BLE telemetry.
- **Phase 3 (Planned):** High-level autonomy upgrade with **Raspberry Pi** for camera-based vision and obstacle/intersection handling.

---

## Hardware Architecture

### Core Sensors & Actuators

| Role | Component | Qty | Interface / Pin |
| :--- | :--- | :---: | :--- |
| **Sensors (1–4)** | 4-Channel IR Line Sensor Module (`YL-70` LM393 + `4× TCRT5000` probes @ `5.0 mm` clearance) | 1 set | Digital Inputs `A0`–`A3` (Active-Low on matte black) |
| **Actuator 1** | Left 6V 250 RPM Geared DC Motor | 1 | PWM `D9` (`ENA`), Direction `D7` (`IN1`) & `D6` (`IN2`) |
| **Actuator 2** | Right 6V 250 RPM Geared DC Motor | 1 | PWM `D3` (`ENB`), Direction `D5` (`IN3`) & `D4` (`IN4`) |
| **Output 3** | 5mm External Status LED | 1 | Digital Output `D13` (`ON` during sharp turns) |

### Supporting Electronics & Power

- **Microcontroller:** Arduino UNO R3 SMD (`ATmega328P`, CH340 USB-UART)
- **Motor Driver:** L298N Dual H-Bridge (`ENA` & `ENB` jumpers removed for PWM speed modulation)
- **Power Supply:** 6× AA GP ReCyko NiMH battery pack (`7.2V` nominal)
- **Chassis:** 2-layer acrylic differential-drive robot platform with front caster wheel

---

## Pin Mapping

| Arduino Pin | Signal / Peripheral | Connected Module | Function |
| :--- | :--- | :--- | :--- |
| `A0` | Digital Input | YL-70 `IN1` (`S1`) | Far-left IR sensor |
| `A1` | Digital Input | YL-70 `IN2` (`S2`) | Inner-left IR sensor |
| `A2` | Digital Input | YL-70 `IN3` (`S3`) | Inner-right IR sensor |
| `A3` | Digital Input | YL-70 `IN4` (`S4`) | Far-right IR sensor |
| `D9` | Hardware PWM | L298N `ENA` | Left motor speed (`0–255`) |
| `D7` / `D6` | Digital GPIO | L298N `IN1` / `IN2` | Left motor forward polarity (`HIGH` / `LOW`) |
| `D5` / `D4` | Digital GPIO | L298N `IN3` / `IN4` | Right motor forward polarity (`HIGH` / `LOW`) |
| `D3` | Hardware PWM | L298N `ENB` | Right motor speed (`0–255`) |
| `D13` | Digital GPIO | 5mm Status LED (`+`) | Illuminates during `SHARP_TURN` (`S1` or `S4`) |
| `5V` / `GND` | Regulated Rail | YL-70 `VCC` / `GND` | Clean `5V` reference for IR comparators |
| `VIN` / `GND` | Unregulated Rail | L298N `+12V` / `GND` | `7.2V` nominal battery distribution |

---

## Control Logic & Finite-State Machine (FSM)

The firmware runs a deterministic **4-state FSM** without blocking `delay()` calls:

```mermaid
stateDiagram-v2
    [*] --> GO_STRAIGHT : Power-On & Pin Init

    GO_STRAIGHT --> SLIGHT_STEER : (s2 != s3) && !s1 && !s4
    GO_STRAIGHT --> SHARP_TURN : s1 || s4
    GO_STRAIGHT --> FAULT_SAFE : All sensors white >= 1500 ms

    SLIGHT_STEER --> GO_STRAIGHT : (s2 == s3) && (s2 || s3)
    SLIGHT_STEER --> SHARP_TURN : s1 || s4
    SLIGHT_STEER --> FAULT_SAFE : All sensors white >= 1500 ms

    SHARP_TURN --> GO_STRAIGHT : (s2 == s3) && (s2 || s3)
    SHARP_TURN --> SLIGHT_STEER : (s2 != s3) && !s1 && !s4
    SHARP_TURN --> FAULT_SAFE : All sensors white >= 1500 ms

    FAULT_SAFE --> GO_STRAIGHT : Any sensor re-acquires line
```

| State | Trigger Condition | Left PWM (`ENA`) | Right PWM (`ENB`) | Status LED (`D13`) |
| :--- | :--- | :---: | :---: | :---: |
| `GO_STRAIGHT` | Centered on track (`s2 == s3`) | `150` | `150` | `OFF` (`0`) |
| `SLIGHT_STEER` | Inner sensor offset (`s2` or `s3`) | `70` / `150` | `150` / `70` | `OFF` (`0`) |
| `SHARP_TURN` | Outer sensor triggered (`s1` or `s4`) | `0` / `150` | `150` / `0` | `ON` (`1`) |
| `FAULT_SAFE` | No line detected (`0\|0\|0\|0`) for `>= 1500 ms` | `0` | `0` | `OFF` (`0`) |

---

## Calibration & Setup Notes

1. **Sensor Mounting Height:** Keep all four `TCRT5000` probes fixed at **`5.0 mm`** above the track surface for optimal signal contrast.
2. **Track Material:** Use **matte black electrical tape** on a matte white background. Glossy black surfaces cause specular IR reflection that can trigger false readings on 1–2 channels.
3. **Potentiometer Tuning:** Adjust the four trimpots on the `YL-70` board individually so each onboard LED switches **OFF** (`LOW`) over the matte black track and **ON** (`HIGH`) over the white background.
4. **Power Safety:** Disconnect or switch off the battery pack before connecting the USB cable to your PC for code uploads or Serial Monitor logging.

---

## Serial Telemetry Format

Open the Arduino Serial Monitor at **`115200 baud`** to capture real-time CSV telemetry logged every **`100 ms` (`10 Hz`)**:

```csv
Timestamp_ms,Raw_S1_S4,Processed_Bool,FSM_State,Left_PWM,Right_PWM,LED_D13
113300,0|0|0|0,1|1|1|1,SHARP_TURN,0,150,1
113600,0|0|0|1,1|1|1|0,SHARP_TURN,0,150,1
```

- `Raw_S1_S4`: Active-low hardware comparator state (`0` = black line, `1` = white surface)
- `Processed_Bool`: Normalized line detection flags (`1` = line detected, `0` = no line)
