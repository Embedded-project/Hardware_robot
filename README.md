# Wi-Fi Controlled 4WD Robot — STM32 + ESP8266

Embedded Systems Laboratory project: a remotely controlled four-wheel differential-drive robot using **STM32 NUCLEO-F411RE**, **ESP8266 NodeMCU**, **NETPIE MQTT**, MPU6050 IMU, KY-032 obstacle sensor, and TB6612FNG motor driver.

**Companion dashboard:** [Web_dashbroad](https://github.com/Embedded-project/Web_dashbroad)

## Features

- Remote forward/backward/left/right/stop control from a browser.
- Four DC motors controlled as two independent left/right sides with TIM4 PWM.
- KY-032 obstacle detection, motor stop, and automatic clearance after the sensor remains clear.
- MPU6050 roll/pitch complementary filter and yaw estimation.
- Experimental accelerometer-integrated distance estimate (not precise odometry).
- RGB LED direction/obstacle status, OLED connection status, optional MP3 playback.
- Wi-Fi MQTT telemetry and UART communication between the two controllers.

## System architecture

```mermaid
flowchart TD
    B[Web dashboard] <-->|WebSocket| G[Node.js gateway]
    G <-->|MQTT| N[NETPIE broker]
    N <-->|Wi-Fi MQTT| E[ESP8266 NodeMCU]
    E <-->|UART 57600 8N1| S[STM32 NUCLEO-F411RE]
    S <-->|I2C| I[MPU6050]
    S <-->|GPIO| O[KY-032]
    S -->|TIM4 PWM + GPIO| M[TB6612FNG]
    M --> L[2 left motors]
    M --> R[2 right motors]
    S -->|TIM3 PWM| RGB[RGB LED]
    S -->|USART6| MP3[MP3 module]
    E -->|I2C| OLED[SSD1306 OLED]
```

The ESP8266 acts as a Wi-Fi/MQTT bridge; STM32 controls motors and reads sensors. The website runs separately on a persistent Node.js gateway.

## Repository structure

```text
Hardware_robot/
├── nodeMCU.ino
└── stm32_project/
    ├── Core/
    ├── Drivers/
    ├── project.ioc
    └── ... (STM32CubeIDE project files)
```

## Hardware pinout

| STM32 | Function | Connection |
|---|---|---|
| PA9 / PA10 | USART1 TX / RX | ESP8266 D6/GPIO12 RX / D7/GPIO13 TX |
| PB8 / PB9 | I2C1 SCL / SDA | MPU6050 |
| PB5 | GPIO input, active-low | KY-032 OUT |
| PB4 | GPIO **input in current .ioc** | Check KY-032 EN jumper / wiring; not a configured EN output |
| PB6 / PB7 | TIM4 CH1 / CH2 | TB6612FNG PWMA / PWMB |
| PC0 / PC1 | GPIO outputs | AIN1 / AIN2 |
| PC2 / PC3 | GPIO outputs | BIN1 / BIN2 |
| PC4 | GPIO output | STBY |
| PA6 / PA7 / PB0 | TIM3 CH1 / CH2 / CH3 | RGB red / green / blue |
| PC6 / PC7 | USART6 TX / RX | MP3 module |
| PA2 / PA3 | USART2 | ST-LINK debug serial |

**PWM settings:** The committed CubeMX configuration uses 84 MHz timer clock, PSC 83, ARR 999, giving **1 kHz PWM** on TIM3/TIM4. The motor firmware starts at compare value 300 (about 30% duty).

**Motor wiring:** Two motors on each side share one driver channel. Confirm combined startup and stall current is within the TB6612FNG channel rating; do not assume a single channel can safely drive any pair of motors. Connect all logic grounds together; use an appropriately rated motor supply on VM and 3.3 V logic on VCC. Add an independent physical motor-disable switch.

## Setup

### STM32 firmware

1. Clone the repository.
2. Open `stm32_project` in **STM32CubeIDE** and inspect `project.ioc`.
3. Check actual KY-032 wiring, GPIO assignments, driver STBY, and power connections.
4. Build and flash the **NUCLEO-F411RE** through ST-LINK.
5. Observe USART2 diagnostics using the ST-LINK virtual COM port.

STM32 ↔ ESP8266 UART is **57600 baud, 8N1**. USART6 for the optional MP3 module is **9600 baud**.

### ESP8266 firmware

1. Install the ESP8266 Arduino board package and required libraries: **PubSubClient**, **Adafruit GFX**, **Adafruit SSD1306**. `ESP8266WiFi`, `SoftwareSerial`, and `Wire` come from the board environment.
2. Open `nodeMCU.ino` in Arduino IDE.
3. Set Wi-Fi credentials and a dedicated **ESP-device** NETPIE identity.
4. Ensure MQTT topics match the dashboard namespace `robot01`.
5. Upload to NodeMCU. Check Serial Monitor at **115200 baud**.

**Credential exposure:** The currently committed ESP sketch includes NETPIE credentials. **Revoke and rotate them**, then remove sensitive values from the public source and Git history. Never commit replacement credentials.

### Website

See [Web_dashbroad](https://github.com/Embedded-project/Web_dashbroad) for Node.js gateway installation and browser access. The ESP and gateway require **different MQTT client IDs**.

## MQTT and UART protocol

| MQTT topic | Direction | Payload |
|---|---|---|
| `@msg/robot01/cmd` | Gateway → ESP8266 | `F`, `B`, `L`, `R`, `S`, or `P<track>` |
| `@msg/robot01/state` | ESP8266 → gateway | Direction character |
| `@msg/robot01/telemetry` | ESP8266 → gateway | JSON readings |

Move commands: `F` forward, `B` backward, `L` left, `R` right, `S` stop. `P12` requests audio track 12. Commands and state are non-retained.

STM32 publishes comma-separated UART telemetry terminated by newline:

```text
00125.75,-010.8,-005.7,+178.5
```

Fields: **distance (cm), roll (degrees), pitch (degrees), yaw (degrees)**. ESP8266 publishes this data as MQTT JSON:

```json
{
  "type": "telemetry", "distance": 125.75,
  "angle_x": -10.8, "angle_y": -5.7, "angle_z": 178.5,
  "battery": null, "rssi": -58, "uptime": 42, "direction": "F"
}
```

`battery` is currently not measured in the ESP sketch. **Obstacle status is not included in real ESP telemetry**, even though the browser has an obstacle indicator.

## Obstacle handling and limitations

The current firmware interprets **KY-032 OUT LOW** as an obstacle, stops the motors, and later clears the latch after the signal remains clear. A previous robot test revealed false obstacle readings when motors start, potentially caused by electrical noise, supply voltage dips, IR reflections, or vibration. Verify the physical output and improve filtering/power integrity rather than disabling protection.

- **Angle:** Roll and pitch use a complementary filter; yaw is gyroscope-integrated and drifts over time.
- **Distance:** Double integration of acceleration accumulates error and is not reliable odometry; add wheel encoders for accurate tracking.
- **Safety:** KY-032 and web/MQTT control are **not safety-rated**. Initial tests should be done with wheels raised, away from people.
- **Watchdog limitation:** The committed ESP sketch has a movement timeout check **commented out**, an extremely long timeout value, and suppresses repeated identical UART direction commands. Therefore a network disconnection may fail to stop a moving physical robot. Implement and verify independent ESP and STM32 command timeouts and a hardware stop before unrestricted use.
- **Security:** The ESP firmware currently uses unencrypted MQTT on port 1883. Configure validated TLS before deployment.

## Troubleshooting

| Problem | What to check |
|---|---|
| Motors do not turn | VM supply, STBY, common GND, PWM, GPIO direction, obstacle latch |
| Obstacle triggers only when driving | Motor EMI, wiring, sensor alignment, sensor supply voltage |
| UART data missing | PA9 → D6, D7 → PA10, 57600 baud, common GND, newline |
| NETPIE disconnected | Wi-Fi, unique client IDs, device tokens, matching topics |
| Distance drifts | Expected limitation of accelerometer-only distance estimation |

## Project status

Educational prototype. Use a hardware emergency motor-disable mechanism and independent fail-safe behavior before operating around people or equipment.
