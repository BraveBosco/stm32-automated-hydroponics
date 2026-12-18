/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "lcd.h"
#include <stdio.h>
#include <string.h>
#include <stdbool.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum {
    SYS_MODE_AUTO = 0,
    SYS_MODE_DAY_NIGHT,
    SYS_MODE_ECO,
    SYS_MODE_MANUAL,
    SYS_MODE_DIAGNOSTIC,
    SYS_MODE_COUNT
} SystemMode;

typedef enum {
    MENU_HOME = 0,
    MENU_MODE_SELECT,
    MENU_CROP_SELECT,
    MENU_MANUAL,
    MENU_SET_TIME,
    MENU_DIAGNOSTIC
} MenuState;

typedef enum {
    CROP_SEEDLING = 0,
    CROP_LETTUCE,
    CROP_HERBS,
    CROP_CUSTOM,
    CROP_COUNT
} CropProfileId;

typedef struct {
    const char *name;
    float       target_lux;
    float       temp_cap_c;
    float       min_hum;
    uint32_t    pump_on_ms;
    uint32_t    pump_off_ms;
} CropProfile;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
 ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c2;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

SRAM_HandleTypeDef hsram1;

/* USER CODE BEGIN PV */
#define PWM_MAX                 999U

// ---- LED PI Controller & Potentiometer ----
#define LED_CTRL_DT             0.1f    // 100ms Update_Actuators() period
#define LED_PI_KP               0.8f
#define LED_PI_KI               0.4f
#define LED_PI_DEADBAND_LUX     10.0f

#define POT_MIN_LUX             100.0f
#define POT_MAX_LUX             1000.0f
#define POT_MOVE_THRESH         45

// ---- Water & Thermal Safety ----
#define WATER_LOW_DIST_CM       11.0f
#define WATER_OK_DIST_CM        9.5f
#define TEMP_HYST_C             1.5f

// ---- BH1750 I2C Address ----
#define BH1750_ADDR             (0x23U << 1)
#define BH1750_CMD_POWER_ON     0x01U
#define BH1750_CMD_CONT_HRES    0x10U

// ---- Pins ----
#define DHT11_PORT              GPIOD
#define DHT11_PIN               GPIO_PIN_2
#define TRIG_PORT               GPIOA
#define TRIG_PIN                GPIO_PIN_2
#define PUMP_GPIO_PORT          GPIOB
#define PUMP_GPIO_PIN           GPIO_PIN_12

static  CropProfile crop_profiles[CROP_COUNT] = {
    // Name,        TargetLux, TempCap, MinHum, OnMS,  OffMS
    { "SEEDLING",   350.0f,    28.0f,   55.0f,  2000U, 10000U }, // 12s period (16.7% duty)
    { "LETTUCE ",   500.0f,    1.0f,   45.0f,  3000U, 8000U  }, // 11s period (27.3% duty)
    { "HERBS   ",   750.0f,    32.0f,   150.0f,  4000U, 6000U  },
	{ "CUSTOM  ",   500.0f,    30.0f,   45.0f,  3000U, 8000U  } // 10s period (40.0% duty)
};

// System & UI State
SystemMode    current_mode    = SYS_MODE_AUTO;
MenuState     current_menu    = MENU_HOME;
MenuState     last_drawn_menu = MENU_DIAGNOSTIC; // Force initial clear
CropProfileId current_crop    = CROP_LETTUCE;

uint8_t  home_cursor     = 0U;
uint8_t  mode_cursor     = 0U;
uint8_t  crop_cursor     = 1U;
uint8_t  manual_cursor   = 0U;
uint8_t  set_time_field  = 0U;
uint8_t  ui_dirty        = 1U;

// Clock
uint32_t clock_seconds   = 12U * 3600U; // Start at 12:00:00

// Sensors
float    ambient_lux     = 0.0f;
float    filtered_lux    = 0.0f;
bool     bh1750_ok       = false;

float    dht_temp        = 25.0f;
float    dht_hum         = 50.0f;
float    min_temp        = 99.0f, max_temp = -99.0f;
float    min_hum         = 99.0f, max_hum  = 0.0f;
bool     dht11_ok        = false;

volatile uint32_t ic_val1       = 0U;
volatile uint32_t ic_val2       = 0U;
volatile uint32_t echo_us       = 0U;
volatile uint8_t  ic_captured   = 0U;
volatile bool     water_sensor_ready = false;
float             distance_cm   = 99.0f; // Safe default until first echo

// Potentiometer & PI Control
float    target_lux      = 500.0f;
float    led_pi_integral = 0.0f;
uint16_t pot_adc_raw     = 0U;
int32_t  pot_last_adc    = -1;

// Actuators & Safety
uint16_t current_pwm      = 0U;
uint16_t manual_pwm_val   = 500U;
bool     manual_pump_on   = false;

bool     pump_sched_on    = true;
bool     pump_actual_on   = false;
uint32_t pump_phase_start = 0U;
uint32_t active_on_ms     = 3000U;
uint32_t active_off_ms    = 8000U;
uint32_t pump_rem_s       = 0U;

bool     water_low_active     = false;
bool     water_warning_active = false;
bool     temp_cap_active      = false;

// Button Debounce / Repeat
typedef struct {
    GPIO_TypeDef *port;
    uint16_t      pin;
    GPIO_PinState active_state;
    uint8_t       stable;
    uint8_t       prev_stable;
    uint32_t      last_change;
    uint32_t      press_start;
    uint32_t      last_repeat;
} ButtonState;

ButtonState btns[4] = {
    { GPIOA, GPIO_PIN_0,  GPIO_PIN_SET,   0, 0, 0, 0, 0 }, // 0: UP (K1)
    { GPIOC, GPIO_PIN_13, GPIO_PIN_SET,   0, 0, 0, 0, 0 }, // 1: DOWN (K2)
    { GPIOB, GPIO_PIN_7,  GPIO_PIN_RESET, 0, 0, 0, 0, 0 }, // 2: ENTER
    { GPIOC, GPIO_PIN_4,  GPIO_PIN_RESET, 0, 0, 0, 0, 0 }  // 3: BACK
};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_FSMC_Init(void);
static void MX_I2C2_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_ADC1_Init(void);
/* USER CODE BEGIN PFP */
static const char* Get_Mode_Name(SystemMode m);
static void        Apply_Crop_Profile(CropProfileId id);
static void        Reset_Pump_Schedule(uint32_t now);
static const char* Get_Plant_Health(void);
static void        Delay_us(uint16_t us);
static void        BH1750_Init(void);
static float       BH1750_ReadLux(void);
static void        DHT11_Read(void);
static void        Trigger_Ultrasonic(void);
static void        Read_Potentiometer(void);
static void        Update_Water_Safety(void);
static void        Update_Actuators(uint32_t now);
static void        Handle_Buttons(uint32_t now);
static void        Draw_LCD_UI(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static const char* Get_Mode_Name(SystemMode m) {
    switch (m) {
        case SYS_MODE_AUTO:       return "AUTO      ";
        case SYS_MODE_DAY_NIGHT:  return "DAY/NIGHT ";
        case SYS_MODE_ECO:        return "ECO       ";
        case SYS_MODE_MANUAL:     return "MANUAL    ";
        case SYS_MODE_DIAGNOSTIC: return "DIAGNOSTIC";
        default:                  return "AUTO      ";
    }
}

static void Reset_Pump_Schedule(uint32_t now) {
    pump_sched_on    = true;
    pump_phase_start = now;
}

static void Apply_Crop_Profile(CropProfileId id) {
    if (id >= CROP_COUNT) id = CROP_LETTUCE;
    current_crop    = id;
    target_lux      = crop_profiles[id].target_lux;
    led_pi_integral = (float)current_pwm; // Smooth PI handoff
    Reset_Pump_Schedule(HAL_GetTick());
    ui_dirty        = 1U;
}

static const char* Get_Plant_Health(void) {
    if (water_warning_active)                return "DRY TANK [ENT=OK] ";
    if (!water_sensor_ready)                 return "WAIT WATER SENSOR ";
    if (water_low_active)                    return "DRY TANK (LOCKED) ";
    if (!bh1750_ok || !dht11_ok)             return "SENSOR FAULT      ";
    if (temp_cap_active)                     return "HEAT STRESS (CAP) ";
    if (dht_hum < crop_profiles[current_crop].min_hum)
                                             return "LOW HUMIDITY      ";
    if (filtered_lux < (target_lux * 0.6f) && current_mode != SYS_MODE_MANUAL)
                                             return "LOW LIGHT (RAMP)  ";
    return "OPTIMAL           ";
}

static void Delay_us(uint16_t us) {
    uint16_t start = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
    while ((uint16_t)(__HAL_TIM_GET_COUNTER(&htim2) - start) < us) { }
}

static void BH1750_Init(void) {
    uint8_t cmd = BH1750_CMD_POWER_ON;
    if (HAL_I2C_Master_Transmit(&hi2c2, BH1750_ADDR, &cmd, 1, 50) == HAL_OK) {
        cmd = BH1750_CMD_CONT_HRES;
        bh1750_ok = (HAL_I2C_Master_Transmit(&hi2c2, BH1750_ADDR, &cmd, 1, 50) == HAL_OK);
    } else {
        bh1750_ok = false;
    }
}

static float BH1750_ReadLux(void) {
    uint8_t buf[2] = {0};
    if (HAL_I2C_Master_Receive(&hi2c2, BH1750_ADDR, buf, 2, 50) == HAL_OK) {
        uint16_t raw = ((uint16_t)buf[0] << 8) | buf[1];
        float lux = (float)raw / 1.2f;
        if (!bh1750_ok) filtered_lux = lux;
        else            filtered_lux = 0.25f * lux + 0.75f * filtered_lux;
        bh1750_ok = true;
        return lux;
    }
    bh1750_ok = false;
    return filtered_lux;
}

static void DHT11_SetPinOutput(void) {
    GPIO_InitTypeDef g = {0};
    g.Pin   = DHT11_PIN;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(DHT11_PORT, &g);
}
/* Onboard RGB LEDs (MINI V3) – active low
 * PB5 = Red, PB0 = Green, PB1 = Blue
 * Green  = normal
 * Blue   = no water
 * Red    = temp too high
 * Purple = both (red + blue) */

static void DHT11_SetPinInput(void) {
    GPIO_InitTypeDef g = {0};
    g.Pin  = DHT11_PIN;
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(DHT11_PORT, &g);
}

static void DHT11_Read(void) {
    uint8_t data[5] = {0};
    uint32_t timeout;

    DHT11_SetPinOutput();
    HAL_GPIO_WritePin(DHT11_PORT, DHT11_PIN, GPIO_PIN_RESET);
    HAL_Delay(18);
    HAL_GPIO_WritePin(DHT11_PORT, DHT11_PIN, GPIO_PIN_SET);
    Delay_us(30);
    DHT11_SetPinInput();

    timeout = 0;
    while (HAL_GPIO_ReadPin(DHT11_PORT, DHT11_PIN) == GPIO_PIN_SET) {
        if (++timeout > 200U) { dht11_ok = false; return; }
        Delay_us(1);
    }
    timeout = 0;
    while (HAL_GPIO_ReadPin(DHT11_PORT, DHT11_PIN) == GPIO_PIN_RESET) {
        if (++timeout > 200U) { dht11_ok = false; return; }
        Delay_us(1);
    }
    timeout = 0;
    while (HAL_GPIO_ReadPin(DHT11_PORT, DHT11_PIN) == GPIO_PIN_SET) {
        if (++timeout > 200U) { dht11_ok = false; return; }
        Delay_us(1);
    }

    for (int i = 0; i < 40; i++) {
        timeout = 0;
        while (HAL_GPIO_ReadPin(DHT11_PORT, DHT11_PIN) == GPIO_PIN_RESET) {
            if (++timeout > 200U) { dht11_ok = false; return; }
            Delay_us(1);
        }
        Delay_us(40);
        data[i / 8] <<= 1;
        if (HAL_GPIO_ReadPin(DHT11_PORT, DHT11_PIN) == GPIO_PIN_SET) {
            data[i / 8] |= 1U;
            timeout = 0;
            while (HAL_GPIO_ReadPin(DHT11_PORT, DHT11_PIN) == GPIO_PIN_SET) {
                if (++timeout > 200U) break;
                Delay_us(1);
            }
        }
    }

    if ((uint8_t)(data[0] + data[1] + data[2] + data[3]) == data[4]) {
        dht_hum  = (float)data[0] + (float)data[1] * 0.1f;
        dht_temp = (float)data[2] + (float)data[3] * 0.1f;
        if (dht_temp < min_temp) min_temp = dht_temp;
        if (dht_temp > max_temp) max_temp = dht_temp;
        if (dht_hum  < min_hum)  min_hum  = dht_hum;
        if (dht_hum  > max_hum)  max_hum  = dht_hum;
        dht11_ok = true;
    } else {
        dht11_ok = false;
    }
}

static void Trigger_Ultrasonic(void) {
    ic_captured = 0U;
    __HAL_TIM_SET_CAPTUREPOLARITY(&htim2, TIM_CHANNEL_4, TIM_INPUTCHANNELPOLARITY_RISING);

    HAL_GPIO_WritePin(TRIG_PIN_GPIO_Port, TRIG_PIN_Pin, GPIO_PIN_SET);
    Delay_us(10);
    HAL_GPIO_WritePin(TRIG_PIN_GPIO_Port, TRIG_PIN_Pin, GPIO_PIN_RESET);
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM2 && htim->Channel == HAL_TIM_ACTIVE_CHANNEL_4) {
        if (ic_captured == 0U) {
            ic_val1 = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_4);
            ic_captured = 1U;
            __HAL_TIM_SET_CAPTUREPOLARITY(htim, TIM_CHANNEL_4, TIM_INPUTCHANNELPOLARITY_FALLING);
        } else {
            ic_val2 = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_4);
            uint32_t width = (ic_val2 >= ic_val1) ? (ic_val2 - ic_val1)
                                                  : ((0xFFFFU - ic_val1) + ic_val2 + 1U);
            if (width >= 100U && width <= 24000U) {
                echo_us = width;
                distance_cm = (float)echo_us * 0.01715f;
                water_sensor_ready = true;
            }
            ic_captured = 0U;
            __HAL_TIM_SET_CAPTUREPOLARITY(htim, TIM_CHANNEL_4, TIM_INPUTCHANNELPOLARITY_RISING);
        }
    }
}

static void Read_Potentiometer(void) {
    HAL_ADC_Start(&hadc1);
    if (HAL_ADC_PollForConversion(&hadc1, 10) == HAL_OK) {
        pot_adc_raw = (uint16_t)HAL_ADC_GetValue(&hadc1);
    }
    HAL_ADC_Stop(&hadc1);

    if (pot_last_adc < 0) {
        pot_last_adc = (int32_t)pot_adc_raw;
        return;
    }

    int32_t diff = (int32_t)pot_adc_raw - pot_last_adc;
    if (diff < 0) diff = -diff;

    if (diff >= POT_MOVE_THRESH) {
            pot_last_adc = (int32_t)pot_adc_raw;
            if (current_mode == SYS_MODE_MANUAL) {
                manual_pwm_val = (uint16_t)(((uint32_t)pot_adc_raw * PWM_MAX) / 4095U);
                ui_dirty = 1U;
            } else if (current_crop == CROP_CUSTOM) {
                float new_lux = POT_MIN_LUX + ((float)pot_adc_raw / 4095.0f) * (POT_MAX_LUX - POT_MIN_LUX);
                crop_profiles[CROP_CUSTOM].target_lux = new_lux;
                target_lux = new_lux;
                ui_dirty = 1U;
            }
        }
}

static void Update_Water_Safety(void) {
    if (water_sensor_ready) {
        if (distance_cm > WATER_LOW_DIST_CM){
            water_low_active     = true;
            water_warning_active = true;
        } else if (distance_cm < WATER_OK_DIST_CM) {
            water_low_active = false;
        }
    }

    float cap_c = crop_profiles[current_crop].temp_cap_c;
    if (dht11_ok && dht_temp >= cap_c) {
        temp_cap_active = true;
    } else if (dht11_ok && dht_temp <= (cap_c - TEMP_HYST_C)) {
        temp_cap_active = false;
    }
}

static void Update_Actuators(uint32_t now) {
    // 1. LED Grow Light PI Control (Anti-Windup + Bumpless Transfer)
    int max_cap = (current_mode == SYS_MODE_ECO) ? 500 : (int)PWM_MAX;
    if (temp_cap_active && max_cap > 400) max_cap = 400;

    int target_pwm = (int)current_pwm;
    uint8_t hour = (clock_seconds / 3600U) % 24U;
    bool is_night = (hour < 6U || hour >= 22U);
    bool use_pi = false;

    switch (current_mode) {
        case SYS_MODE_MANUAL:
            target_pwm = (int)manual_pwm_val;
            led_pi_integral = (float)current_pwm;
            break;

        case SYS_MODE_DAY_NIGHT:
            if (is_night) {
                target_pwm = 0;
                led_pi_integral = 0.0f;
            } else {
                use_pi = true;
            }
            break;

        case SYS_MODE_ECO:
        case SYS_MODE_AUTO:
        case SYS_MODE_DIAGNOSTIC:
        default:
            use_pi = true;
            break;
    }

    if (use_pi && bh1750_ok) {
        float err = target_lux - filtered_lux;
        if (err > -LED_PI_DEADBAND_LUX && err < LED_PI_DEADBAND_LUX) {
            err = 0.0f;
        }

        led_pi_integral += LED_PI_KI * err * LED_CTRL_DT;
        if (led_pi_integral > (float)max_cap) led_pi_integral = (float)max_cap;
        if (led_pi_integral < 0.0f)           led_pi_integral = 0.0f;

        float pi_out = (LED_PI_KP * err) + led_pi_integral;
        if (pi_out > (float)max_cap) pi_out = (float)max_cap;
        if (pi_out < 0.0f)           pi_out = 0.0f;

        target_pwm = (int)pi_out;
    }

    if (target_pwm > max_cap) target_pwm = max_cap;
    if (target_pwm < 0)       target_pwm = 0;

    // Slew-rate limiter
    if (current_pwm < (uint16_t)target_pwm) {
        uint16_t step = (uint16_t)target_pwm - current_pwm;
        current_pwm += (step > 25U) ? 25U : step;
    } else if (current_pwm > (uint16_t)target_pwm) {
        uint16_t step = current_pwm - (uint16_t)target_pwm;
        current_pwm -= (step > 25U) ? 25U : step;
    }
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, current_pwm);

    // 2. Adaptive Period Water Pump Control (Fixed Power GPIO ON/OFF)
    uint32_t on_dur  = crop_profiles[current_crop].pump_on_ms;
    uint32_t off_dur = crop_profiles[current_crop].pump_off_ms;

    if (current_mode == SYS_MODE_ECO) {
        off_dur *= 2U; // Longer rest interval in ECO mode
    } else if (dht11_ok && (temp_cap_active || (dht_hum < crop_profiles[current_crop].min_hum))) {
        // Shorten OFF interval by 30% when hot or dry to boost root hydration
        off_dur = (off_dur * 7U) / 10U;
    }

    active_on_ms  = on_dur;
    active_off_ms = off_dur;

    uint32_t elapsed = now - pump_phase_start;
    if (pump_sched_on && elapsed >= on_dur) {
        pump_sched_on    = false;
        pump_phase_start = now;
    } else if (!pump_sched_on && elapsed >= off_dur) {
        pump_sched_on    = true;
        pump_phase_start = now;
    }
    uint32_t cur_dur = pump_sched_on ? on_dur : off_dur;
    uint32_t cur_el  = now - pump_phase_start;
    uint32_t rem_ms  = (cur_el < cur_dur) ? (cur_dur - cur_el) : 0U;
    pump_rem_s       = (rem_ms + 999U) / 1000U;
    bool water_safe = water_sensor_ready && !water_low_active && !water_warning_active;

    if (!water_safe) {
        pump_actual_on = false;
    } else if (current_mode == SYS_MODE_MANUAL) {
        pump_actual_on = manual_pump_on;
    } else if (current_mode == SYS_MODE_DAY_NIGHT && is_night) {
        pump_actual_on = false; // Pause watering during night sleep hours
    } else {
        pump_actual_on = pump_sched_on;
    }

    HAL_GPIO_WritePin(PUMP_GPIO_PORT, PUMP_GPIO_PIN,
                      pump_actual_on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void Handle_Buttons(uint32_t now) {
    bool pressed[4] = {false, false, false, false};
    bool held[4]    = {false, false, false, false};

    for (int i = 0; i < 4; i++) {
        uint8_t raw = (HAL_GPIO_ReadPin(btns[i].port, btns[i].pin) == btns[i].active_state) ? 1U : 0U;
        if (raw != btns[i].stable) {
            if ((now - btns[i].last_change) >= 25U) {
                btns[i].prev_stable = btns[i].stable;
                btns[i].stable      = raw;
                btns[i].last_change = now;
                if (btns[i].stable && !btns[i].prev_stable) {
                    pressed[i]          = true;
                    btns[i].press_start = now;
                    btns[i].last_repeat = now;
                }
            }
        } else {
            btns[i].last_change = now;
            if (btns[i].stable && (now - btns[i].press_start) >= 450U && (now - btns[i].last_repeat) >= 120U) {
                held[i]             = true;
                btns[i].last_repeat = now;
            }
        }
    }

    bool up_p = pressed[0], up_h = held[0];
    bool dn_p = pressed[1], dn_h = held[1];
    bool en_p = pressed[2];
    bool bk_p = pressed[3];

    if (!up_p && !up_h && !dn_p && !dn_h && !en_p && !bk_p) return;
    ui_dirty = 1U;

    if (en_p && water_warning_active && !water_low_active) {
        water_warning_active = false;
        Reset_Pump_Schedule(now);
        return;
    }

    if (current_menu == MENU_HOME) {
        if (up_p || up_h) home_cursor = (home_cursor == 0U) ? 4U : (home_cursor - 1U);
        if (dn_p || dn_h) home_cursor = (home_cursor + 1U) % 5U;
        if (en_p) {
            if (home_cursor == 0U)      { mode_cursor = (uint8_t)current_mode; current_menu = MENU_MODE_SELECT; }
            else if (home_cursor == 1U) { crop_cursor = (uint8_t)current_crop; current_menu = MENU_CROP_SELECT; }
            else if (home_cursor == 2U) { current_mode = SYS_MODE_MANUAL; manual_cursor = 0U; current_menu = MENU_MANUAL; }
            else if (home_cursor == 3U) { set_time_field = 0U; current_menu = MENU_SET_TIME; }
            else                        { current_menu = MENU_DIAGNOSTIC; }
        }
    }
    else if (current_menu == MENU_MODE_SELECT) {
        if (up_p || up_h) mode_cursor = (mode_cursor == 0U) ? (SYS_MODE_COUNT - 1U) : (mode_cursor - 1U);
        if (dn_p || dn_h) mode_cursor = (mode_cursor + 1U) % SYS_MODE_COUNT;
        if (en_p) {
            current_mode = (SystemMode)mode_cursor;
            Reset_Pump_Schedule(now);
            current_menu = (current_mode == SYS_MODE_MANUAL) ? MENU_MANUAL : MENU_HOME;
        }
        if (bk_p) current_menu = MENU_HOME;
    }
    else if (current_menu == MENU_CROP_SELECT) {
        if (up_p || up_h) crop_cursor = (crop_cursor == 0U) ? (CROP_COUNT - 1U) : (crop_cursor - 1U);
        if (dn_p || dn_h) crop_cursor = (crop_cursor + 1U) % CROP_COUNT;
        if (en_p) {
            Apply_Crop_Profile((CropProfileId)crop_cursor);
            current_menu = MENU_HOME;
        }
        if (bk_p) current_menu = MENU_HOME;
    }
    else if (current_menu == MENU_MANUAL) {
        if (en_p) manual_cursor = (manual_cursor + 1U) % 2U;
        if (up_p || up_h) {
            if (manual_cursor == 0U) manual_pwm_val = (manual_pwm_val + 50U > PWM_MAX) ? PWM_MAX : (manual_pwm_val + 50U);
            else                     manual_pump_on = !manual_pump_on;
        }
        if (dn_p || dn_h) {
            if (manual_cursor == 0U) manual_pwm_val = (manual_pwm_val < 50U) ? 0U : (manual_pwm_val - 50U);
            else                     manual_pump_on = !manual_pump_on;
        }
        if (bk_p) current_menu = MENU_HOME;
    }
    else if (current_menu == MENU_SET_TIME) {
        if (en_p) set_time_field = (set_time_field + 1U) % 2U;
        if (up_p || up_h) clock_seconds = (clock_seconds + ((set_time_field == 0U) ? 3600U : 60U)) % 86400U;
        if (dn_p || dn_h) clock_seconds = (clock_seconds + 86400U - ((set_time_field == 0U) ? 3600U : 60U)) % 86400U;
        if (bk_p) current_menu = MENU_HOME;
    }
    else if (current_menu == MENU_DIAGNOSTIC) {
        if (bk_p || en_p) current_menu = MENU_HOME;
    }
}

static void Draw_LCD_UI(void) {
    char buf[40];

    if (current_menu != last_drawn_menu) {
        LCD_Clear(0, 0, 240, 320, BACKGROUND);
        last_drawn_menu = current_menu;
    }

    // Header
    uint8_t hh = (clock_seconds / 3600U) % 24U;
    uint8_t mm = (clock_seconds / 60U) % 60U;
    uint8_t ss = clock_seconds % 60U;
    sprintf(buf, "HYDROPONICS  %02u:%02u:%02u", hh, mm, ss);
    LCD_DrawString(8, 8, buf);

    sprintf(buf, "MODE:%s", Get_Mode_Name(current_mode));
    LCD_DrawString(8, 28, buf);

    LCD_DrawString(8, 46, "STAT:");
    LCD_DrawString(52, 46, (char*)Get_Plant_Health());

    if (current_menu == MENU_HOME) {
        if (dht11_ok)
            sprintf(buf, "Temp:%2dC  Hum:%2d%%    ", (int)dht_temp, (int)dht_hum);
        else
            sprintf(buf, "Temp:ERR  Hum:ERR    ");
        LCD_DrawString(8, 72, buf);

        if (bh1750_ok)
            sprintf(buf, "Lux:%d/%d (PWM %d%%)  ",
                    (int)filtered_lux, (int)target_lux, (current_pwm * 100U) / PWM_MAX);
        else
            sprintf(buf, "Light: ERR (PWM %d%%) ", (current_pwm * 100U) / PWM_MAX);
        LCD_DrawString(8, 92, buf);

        sprintf(buf, "Water:%3d.%dcm           ",
                        (int)distance_cm, ((int)(distance_cm * 10.0f)) % 10);
                LCD_DrawString(8, 112, buf);

                bool water_safe = water_sensor_ready && !water_low_active && !water_warning_active;
                bool is_night   = (hh < 6U || hh >= 22U);

                if (!water_safe) {
                    sprintf(buf, "Pump: LOCKED (WATER)   ");
                } else if (current_mode == SYS_MODE_MANUAL) {
                    sprintf(buf, "Pump: %s (MANUAL)      ", pump_actual_on ? "ON " : "OFF");
                } else if (current_mode == SYS_MODE_DAY_NIGHT && is_night) {
                    sprintf(buf, "Pump: OFF (NIGHT)      ");
                } else {
                    sprintf(buf, "Pump: %s (%2lus left)   ",
                            pump_actual_on ? "ON " : "OFF",
                            (unsigned long)pump_rem_s);
                }
                LCD_DrawString(8, 132, buf);

        sprintf(buf, "%s Crop: %s    ", (home_cursor == 1U) ? ">" : " ", crop_profiles[current_crop].name);
        LCD_DrawString(8, 156, home_cursor == 0U ? "> Switch Mode       " : "  Switch Mode       ");
        LCD_DrawString(8, 174, buf);
        LCD_DrawString(8, 192, home_cursor == 2U ? "> Manual Override   " : "  Manual Override   ");
        LCD_DrawString(8, 210, home_cursor == 3U ? "> Set Clock Time    " : "  Set Clock Time    ");
        LCD_DrawString(8, 228, home_cursor == 4U ? "> Diagnostics View  " : "  Diagnostics View  ");
        LCD_DrawString(8, 285, "UP/DN:Move  ENT:Open ");
    }
    else if (current_menu == MENU_MODE_SELECT) {
        LCD_DrawString(8, 75,  "SELECT SYSTEM MODE  ");
        for (uint8_t i = 0U; i < SYS_MODE_COUNT; i++) {
            sprintf(buf, "%s %s        ", (mode_cursor == i) ? ">" : " ", Get_Mode_Name((SystemMode)i));
            LCD_DrawString(8, 105 + (i * 20), buf);
        }
        LCD_DrawString(8, 265, "UP/DN:Pick  ENT:Apply");
        LCD_DrawString(8, 285, "BACK:Return Home     ");
    }
    else if (current_menu == MENU_CROP_SELECT) {
            LCD_DrawString(8, 75,  "SELECT CROP PROFILE ");
            LCD_DrawString(8, 105, crop_cursor == 0U ? "> SEEDLING (2s/10s) " : "  SEEDLING (2s/10s) ");
            LCD_DrawString(8, 125, crop_cursor == 1U ? "> LETTUCE  (3s/8s)  " : "  LETTUCE  (3s/8s)  ");
            LCD_DrawString(8, 145, crop_cursor == 2U ? "> HERBS    (4s/6s)  " : "  HERBS    (4s/6s)  ");
            LCD_DrawString(8, 165, crop_cursor == 3U ? "> CUSTOM   (POT Lx) " : "  CUSTOM   (POT Lx) ");
            LCD_DrawString(8, 265, "UP/DN:Pick  ENT:Apply");
            LCD_DrawString(8, 285, "BACK:Return Home     ");
        }
    else if (current_menu == MENU_MANUAL) {
        LCD_DrawString(8, 75, "MANUAL OVERRIDE     ");
        sprintf(buf, "%s LED PWM : %3d%%    ", manual_cursor == 0U ? ">" : " ", (manual_pwm_val * 100U) / PWM_MAX);
        LCD_DrawString(8, 105, buf);
        sprintf(buf, "%s Pump    : %s     ", manual_cursor == 1U ? ">" : " ", manual_pump_on ? "ON " : "OFF");
        LCD_DrawString(8, 125, buf);
        LCD_DrawString(8, 265, "ENT:Next  UP/DN:Edit ");
        LCD_DrawString(8, 285, "BACK:Return Home     ");
    }
    else if (current_menu == MENU_SET_TIME) {
        LCD_DrawString(8, 75, "SET SYSTEM CLOCK    ");
        sprintf(buf, "Time: %02u:%02u (%s)  ", hh, mm, set_time_field == 0U ? "HR " : "MIN");
        LCD_DrawString(8, 115, buf);
        LCD_DrawString(8, 265, "ENT:HR/MIN UP/DN:Adj ");
        LCD_DrawString(8, 285, "BACK:Return Home     ");
    }
    else if (current_menu == MENU_DIAGNOSTIC) {
        LCD_DrawString(8, 72, "DIAGNOSTICS VIEW    ");
        sprintf(buf, "Echo:%luus Dist:%2dcm ", (unsigned long)echo_us, (int)distance_cm);
        LCD_DrawString(8, 96, buf);
        sprintf(buf, "RawL:%d  EMA:%d      ", (int)ambient_lux, (int)filtered_lux);
        LCD_DrawString(8, 116, buf);
        sprintf(buf, "PotADC:%4u Tgt:%d   ", pot_adc_raw, (int)target_lux);
        LCD_DrawString(8, 136, buf);
        sprintf(buf, "T:%d-%dC  H:%d-%d%%  ", (int)min_temp, (int)max_temp, (int)min_hum, (int)max_hum);
        LCD_DrawString(8, 156, buf);
        sprintf(buf, "LED:%3u PUMP:%s %lus/%lus",
                current_pwm,
                pump_actual_on ? "ON " : "OFF",
                (unsigned long)(active_on_ms / 1000U),
                (unsigned long)(active_off_ms / 1000U));
        LCD_DrawString(8, 176, buf);
        LCD_DrawString(8, 285, "BACK/ENT:Return Home ");
    }
}
static void Update_Status_LEDs(void)
{


    bool no_water = water_warning_active || water_low_active || !water_sensor_ready;
    bool hot      = temp_cap_active;



    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_SET);

    if (no_water && hot) {
        /* Purple = Red + Blue */
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
    }
    else if (no_water) {
        /* Blue only */
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
    }
    else if (hot) {
        /* Red only */
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
    }
    else {
        /* Normal – Green */
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
    }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_FSMC_Init();
  MX_I2C2_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_ADC1_Init();
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_5, GPIO_PIN_SET);
  /* USER CODE BEGIN 2 */
  LCD_INIT();
  LCD_Clear(0, 0, 240, 320, BACKGROUND);
  HAL_TIM_Base_Start(&htim2);
  HAL_TIM_IC_Start_IT(&htim2, TIM_CHANNEL_4);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0U);
  HAL_GPIO_WritePin(PUMP_GPIO_PORT, PUMP_GPIO_PIN, GPIO_PIN_RESET);
  BH1750_Init();
  Apply_Crop_Profile(CROP_LETTUCE);
  uint32_t last_btn_tick  = HAL_GetTick();
  uint32_t last_ctrl_tick = HAL_GetTick();
  uint32_t last_fast_tick = HAL_GetTick();
  uint32_t last_dht_tick  = HAL_GetTick();
  uint32_t last_sec_tick  = HAL_GetTick();
  pump_phase_start        = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  while (1)
  {
	  uint32_t now = HAL_GetTick();

	        if ((now - last_btn_tick) >= 5U) {
	            last_btn_tick = now;
	            Handle_Buttons(now);
	        }

	        if ((now - last_ctrl_tick) >= 100U) {
	            last_ctrl_tick = now;
	            Update_Actuators(now);
	        }

	        if ((now - last_fast_tick) >= 200U) {
	            last_fast_tick = now;
	            Trigger_Ultrasonic();
	            ambient_lux = BH1750_ReadLux();
	            Read_Potentiometer();
	            Update_Water_Safety();
	            ui_dirty = 1U;
	        }

	        if ((now - last_dht_tick) >= 2000U) {
	            last_dht_tick = now;
	            DHT11_Read();
	        }

	        if ((now - last_sec_tick) >= 1000U) {
	            last_sec_tick = now;
	            clock_seconds = (clock_seconds + 1U) % 86400U;
	            ui_dirty = 1U;
	        }

	        if (ui_dirty) {
	            ui_dirty = 0U;
	            Draw_LCD_UI();
	        }

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	        Update_Status_LEDs();
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_55CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 100000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 71;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_IC_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 0;
  if (HAL_TIM_IC_ConfigChannel(&htim2, &sConfigIC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 71;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(TRIG_PIN_GPIO_Port, TRIG_PIN_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_1, GPIO_PIN_SET);

  /*Configure GPIO pin : PE6 */
  GPIO_InitStruct.Pin = GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : PA0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : TRIG_PIN_Pin */
  GPIO_InitStruct.Pin = TRIG_PIN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(TRIG_PIN_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : PA5 PA11 */
  GPIO_InitStruct.Pin = GPIO_PIN_5|GPIO_PIN_11;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PC4 */
  GPIO_InitStruct.Pin = GPIO_PIN_4;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : PB12 */
  GPIO_InitStruct.Pin = GPIO_PIN_12;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PD12 */
  GPIO_InitStruct.Pin = GPIO_PIN_12;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pin : PD2 */
  GPIO_InitStruct.Pin = GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pin : PB7 */
  GPIO_InitStruct.Pin = GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PE1 */
  GPIO_InitStruct.Pin = GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_5;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

}

/* FSMC initialization function */
static void MX_FSMC_Init(void)
{

  /* USER CODE BEGIN FSMC_Init 0 */

  /* USER CODE END FSMC_Init 0 */

  FSMC_NORSRAM_TimingTypeDef Timing = {0};

  /* USER CODE BEGIN FSMC_Init 1 */

  /* USER CODE END FSMC_Init 1 */

  /** Perform the SRAM1 memory initialization sequence
  */
  hsram1.Instance = FSMC_NORSRAM_DEVICE;
  hsram1.Extended = FSMC_NORSRAM_EXTENDED_DEVICE;
  /* hsram1.Init */
  hsram1.Init.NSBank = FSMC_NORSRAM_BANK1;
  hsram1.Init.DataAddressMux = FSMC_DATA_ADDRESS_MUX_DISABLE;
  hsram1.Init.MemoryType = FSMC_MEMORY_TYPE_SRAM;
  hsram1.Init.MemoryDataWidth = FSMC_NORSRAM_MEM_BUS_WIDTH_16;
  hsram1.Init.BurstAccessMode = FSMC_BURST_ACCESS_MODE_DISABLE;
  hsram1.Init.WaitSignalPolarity = FSMC_WAIT_SIGNAL_POLARITY_LOW;
  hsram1.Init.WrapMode = FSMC_WRAP_MODE_DISABLE;
  hsram1.Init.WaitSignalActive = FSMC_WAIT_TIMING_BEFORE_WS;
  hsram1.Init.WriteOperation = FSMC_WRITE_OPERATION_ENABLE;
  hsram1.Init.WaitSignal = FSMC_WAIT_SIGNAL_DISABLE;
  hsram1.Init.ExtendedMode = FSMC_EXTENDED_MODE_DISABLE;
  hsram1.Init.AsynchronousWait = FSMC_ASYNCHRONOUS_WAIT_DISABLE;
  hsram1.Init.WriteBurst = FSMC_WRITE_BURST_DISABLE;
  /* Timing */
  Timing.AddressSetupTime = 15;
  Timing.AddressHoldTime = 15;
  Timing.DataSetupTime = 255;
  Timing.BusTurnAroundDuration = 15;
  Timing.CLKDivision = 16;
  Timing.DataLatency = 17;
  Timing.AccessMode = FSMC_ACCESS_MODE_A;
  /* ExtTiming */

  if (HAL_SRAM_Init(&hsram1, &Timing, NULL) != HAL_OK)
  {
    Error_Handler( );
  }

  /** Disconnect NADV
  */

  __HAL_AFIO_FSMCNADV_DISCONNECTED();

  /* USER CODE BEGIN FSMC_Init 2 */

  /* USER CODE END FSMC_Init 2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
