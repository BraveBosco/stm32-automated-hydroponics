# Automated Desktop Hydroponics Controller (STM32F103)

An embedded closed-loop environmental control system built on an **STM32F103VETx (ARM Cortex-M3)** microcontroller in C using STM32 HAL drivers. The system monitors ambient light, temperature, humidity, and reservoir water level in real time using a non-blocking multi-rate loop to drive PWM grow lighting and scheduled 12V water circulation with hardware safety interlocks and an onboard TFT LCD interface.

## Key Features

* **10 Hz Closed-Loop PI Lighting Control:** Regulates grow LED brightness via `TIM3` PWM (`PWM_MAX = 999`) using a discrete PI controller ($K_p = 0.8$, $K_i = 0.4$, `dt = 0.1 s`, `10 lux` deadband) with EMA lux filtering ($\alpha = 0.25$), integral anti-windup, slew-rate limiting, and bumpless handoff across crop profile transitions (intentionally omitting the derivative term to prevent LED flicker from noisy sensor readings).
* **Multi-Mode & Crop Profile Management:** Supports **5 operating modes** (`AUTO`, `DAY/NIGHT`, `ECO`, `MANUAL`, `DIAGNOSTIC`) and **4 configurable crop profiles** (`SEEDLING`, `LETTUCE`, `HERBS`, `CUSTOM`) with distinct target illuminance, thermal caps, humidity floors, and pump duty cycles.
* **Multi-Sensor Acquisition & Power Isolation:**
  * **BH1750 Light Sensor (`I2C2`):** Continuous high-resolution lux measurement (`PB10` SCL / `PB11` SDA).
  * **DHT11 Temp/Humidity Sensor (`GPIO` + `TIM2` µs timer):** Real-time ambient temperature and relative humidity tracking with min/max logging (`PD2`).
  * **HC-SR04 Ultrasonic Sensor (`TIM2 CH4` Input Capture):** Non-blocking echo pulse measurement (`PA2` trigger / `PA3` echo) for reservoir depth monitoring.
  * **Potentiometer Override (`ADC1 CH1`):** Analog target-lux adjustment (100–1,000 lux) in automatic modes or direct LED PWM control in manual mode (`PA1`).
  * **Dual MOSFET Power Isolation:** Switches high-current 12V pump and grow LED loads via MOSFET gates to keep the STM32 3.3 V rail stable.
* **Hysteresis-Based Safety & Diagnostics:** Automatic dry-tank pump lockout (`≥ 11.0 cm` trigger, `≤ 9.5 cm` recovery with manual acknowledgement), thermal LED PWM capping (`1.5 °C` hysteresis), and fused plant health status (`OPTIMAL`, `LOW LIGHT`, `HEAT STRESS`, `LOW HUMIDITY`, `DRY TANK`, `SENSOR FAULT`).
* **Onboard TFT LCD Menu UI:** 240×320 TFT LCD driven over **FSMC Bank 1 NOR/SRAM1** with a 4-button debounced navigation interface (`UP`, `DOWN`, `ENTER`, `BACK`) for live telemetry, mode/crop selection, manual override, clock setup, and raw diagnostics.

<!-- Uncomment after uploading hardware photo or block diagram to assets/ -->
<!-- ![System Prototype](assets/hydroponics_prototype.jpg) -->

---

## Hardware & Pinout Summary

| Peripheral / Module | Interface | STM32F103 Pin(s) | Purpose |
| :--- | :--- | :--- | :--- |
| **BH1750 Ambient Light** | `I2C2` | `PB10` (SCL), `PB11` (SDA) | Real-time lux feedback for PI controller |
| **DHT11 Temp & Humidity** | Single-Wire GPIO | `PD2` | Thermal safety & humidity monitoring |
| **HC-SR04 Ultrasonic** | GPIO + `TIM2 CH4` IC | `PA2` (TRIG), `PA3` (ECHO) | Water level detection & dry-tank lockout |
| **Potentiometer** | `ADC1 CH1` | `PA1` | Target-lux / manual PWM setpoint adjustment |
| **Grow LED Driver (MOSFET)** | `TIM3 CH1` PWM | `PC6` (Remapped) | Closed-loop / manual lighting dimming |
| **12V Water Pump (MOSFET)** | GPIO Output | `PB12` | Scheduled & safety-interlocked circulation |
| **240×320 TFT LCD** | `FSMC` (16-bit) | `PD0–1, 4–5, 7–11, 14–15`, `PE7–15` | Multi-screen real-time UI & diagnostics |
| **Control Buttons (×4)** | GPIO Input | `PA0`, `PC13`, `PB7`, `PC4` | Debounced menu navigation (`UP`/`DOWN`/`ENT`/`BACK`) |

---

## Repository Structure

```text
stm32-automated-hydroponics/
├── Core/
│   ├── Inc/
│   │   ├── main.h
│   │   ├── lcd.h
│   │   ├── ascii.h
│   │   └── stm32f1xx_it.h
│   └── Src/
│       ├── main.c              # Non-blocking loop, PI controller, sensor drivers & LCD UI
│       ├── lcd.c               # FSMC TFT LCD driver
│       ├── stm32f1xx_hal_msp.c # Peripheral clock, GPIO, I2C, ADC, TIM & FSMC init
│       └── stm32f1xx_it.c      # TIM2 & system interrupt handlers
├── assets/
│   └── hydroponics_prototype.jpg
└── README.md
```

## Build & Flashing
1. Open the project in **STM32CubeIDE** (configured for `STM32F103VETx` with STM32F1xx HAL).
2. Build using GNU Tools for STM32 (`arm-none-eabi-gcc`).
3. Flash to the target board via ST-Link (SWD).

## Tech Stack
`C` · `STM32F103 (ARM Cortex-M3)` · `STM32CubeIDE` · `STM32 HAL` · `I2C` · `ADC` · `PWM / TIM Input Capture` · `FSMC` · `Closed-Loop PI Control`

## Author
**Ming Hin Choi (Bosco)** — BEng in Computer Engineering (Extended Major in AI), HKUST  
[LinkedIn](https://www.linkedin.com/in/ming-hin-choi) | mhchoiak@connect.ust.hk
