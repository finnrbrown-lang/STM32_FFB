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
#include "usb_device.h"
#include "usbd_hid.h"

extern volatile uint8_t FFB_report[64];
extern volatile uint8_t FFB_updated;


/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;

/* USER CODE BEGIN PV */
int16_t Steering;
int duty;
int L_EN;
int R_EN;
int16_t offset;
volatile uint32_t dataout_count = 0;

volatile uint8_t actuators_enabled = 0;
int32_t ffb_output = 0;  // final force value to send to motor

volatile uint32_t handler_count = 0;    // counts every FFB report processed
volatile uint8_t last_report_id = 0;    // last report ID seen

/* External reference to the USB allocator */
extern volatile uint8_t next_effect_id;

volatile uint8_t debug_report[8];

volatile uint8_t ep0_report[8];   // add to PV section
volatile uint32_t ep0_count = 0;

volatile uint8_t cf_report[4];   // constant force report bytes
volatile uint8_t se_report[4];   // set effect report bytes

uint32_t last_usb_tick = 0;

// random debug //
int DataOut = 0;
int init = 0;
int hhidnull = 0;
int randtest = 0;
int getRep = 0;
int setRep = 0;
int setup = 0;
uint8_t last_get_report_id = 0;    /* report ID of the most recent GET_REPORT */
uint8_t last_get_report_type = 0;  /* report type (1=Input,2=Output,3=Feature) */
uint8_t debug_epnum = 0;
uint32_t debug_out_ep0 = 0;
uint32_t debug_out_ep1 = 0;
uint32_t debug_doepctl1 = 0;
uint32_t debug_daintmsk = 0;
uint32_t debug_doepmsk = 0;





typedef struct {
	uint8_t effectID;
	uint8_t effectType;
	uint16_t duration;
	uint16_t gain;
	uint8_t triggerButton;
	uint16_t triggerRepeatInterval;
	uint16_t samplePeriod;

	// Constant/Ramp
	int16_t magnitude;
	int16_t startMagnitude;
	int16_t endMagnitude;

	// Periodic
	int16_t offset;
	int16_t phase;
	uint32_t period;
	uint16_t direction;

	// Condition
	int16_t coefficient;
	int16_t posSaturation;
	int16_t negSaturation;
	int16_t deadband;
	int16_t posCoefficient;
	int16_t negCoefficient;

	// Envelope
	uint16_t attackLevel;
	uint16_t fadeLevel;
	uint32_t attackTime;
	uint32_t fadeTime;


	// Custom
	uint8_t sampleCount;
	int16_t *samples;

	uint8_t active;
	uint32_t startTick;
} FFB_Effect;

#define MAX_EFFECTS 16
FFB_Effect effects[MAX_EFFECTS];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
int _write(int file, char *ptr, int len)
{
    for(int i = 0; i < len; i++)
        ITM_SendChar(*ptr++);
    return len;
}

int map_int(int value, int input_range_min, int input_range_max,
            int out_range_min, int out_range_max)
{
    float float_out_value = (((float)value /
                             (input_range_max - input_range_min)) *
                             (out_range_max - out_range_min));
    return (int)float_out_value;
}

int32_t FFB_Render(uint16_t steering_pos)
{
    int32_t total_force = 0;
    uint32_t now = HAL_GetTick();

    for (int i = 0; i < MAX_EFFECTS; i++)
    {
        // skip empty or inactive slots
        if (effects[i].effectID == 0xFF || !effects[i].active)
            continue;

        int32_t effect_force = 0;
        uint32_t elapsed = now - effects[i].startTick;

        // check if effect has expired
        if (effects[i].duration != 0xFFFF &&
            elapsed > effects[i].duration)
        {
            effects[i].active = 0;
            continue;
        }

        // ── Calculate base force by effect type ──────────────────
        switch (effects[i].effectType)
        {
            case 0x26:  // ET Constant Force
                effect_force = effects[i].magnitude;
                break;

            case 0x27:  // ET Ramp Force
                if (effects[i].duration > 0)
                {
                    // linearly interpolate from start to end magnitude
                    effect_force = effects[i].startMagnitude +
                        (int32_t)(effects[i].endMagnitude -
                                  effects[i].startMagnitude) *
                        (int32_t)elapsed / effects[i].duration;
                }
                break;

            case 0x40:  // ET Spring (condition)
            {
                // force proportional to distance from centre
                int32_t centre = 32767;
                int32_t displacement = (int32_t)steering_pos - centre;
                effect_force = (displacement *
                               effects[i].posCoefficient) / 10000;
                // clamp to saturation
                if (effect_force >  effects[i].posSaturation)
                    effect_force =  effects[i].posSaturation;
                if (effect_force <  effects[i].negSaturation)
                    effect_force =  effects[i].negSaturation;
                // apply deadband
                if (displacement > -effects[i].deadband &&
                    displacement <  effects[i].deadband)
                    effect_force = 0;
                break;
            }

            case 0x41:  // ET Damper (condition)
            {
                // force proportional to wheel velocity
                // velocity estimated from position change
                static int32_t last_pos = 32767;
                int32_t velocity = (int32_t)steering_pos - last_pos;
                last_pos = steering_pos;
                effect_force = (velocity *
                               effects[i].posCoefficient) / 100;
                break;
            }

            case 0x42:  // ET Inertia (condition)
                // treat like damper for now
                effect_force = 0;
                break;

            case 0x43:  // ET Friction (condition)
            {
                static int32_t last_pos_f = 32767;
                int32_t velocity = (int32_t)steering_pos - last_pos_f;
                last_pos_f = steering_pos;
                if (velocity > 0)
                    effect_force =  effects[i].posCoefficient / 10;
                else if (velocity < 0)
                    effect_force = -effects[i].posCoefficient / 10;
                break;
            }

            case 0x31:  // ET Sine
            {
                // sine wave — period in ms
                if (effects[i].period > 0)
                {
                    uint32_t t = elapsed % effects[i].period;
                    // approximate sine using linear segments
                    // t=0: 0, t=period/4: max, t=period/2: 0
                    // t=3*period/4: -max, t=period: 0
                    int32_t quarter = effects[i].period / 4;
                    int32_t mag = effects[i].magnitude;
                    if (t < quarter)
                        effect_force = (mag * (int32_t)t) / quarter;
                    else if (t < 2 * quarter)
                        effect_force = mag - (mag *
                            (int32_t)(t - quarter)) / quarter;
                    else if (t < 3 * quarter)
                        effect_force = -(mag *
                            (int32_t)(t - 2*quarter)) / quarter;
                    else
                        effect_force = -mag + (mag *
                            (int32_t)(t - 3*quarter)) / quarter;
                }
                break;
            }

            case 0x30:  // ET Square
            {
                if (effects[i].period > 0)
                {
                    uint32_t t = elapsed % effects[i].period;
                    effect_force = (t < effects[i].period / 2) ?
                        effects[i].magnitude : -effects[i].magnitude;
                }
                break;
            }

            case 0x32:  // ET Triangle
            {
                if (effects[i].period > 0)
                {
                    uint32_t t = elapsed % effects[i].period;
                    uint32_t half = effects[i].period / 2;
                    int32_t mag = effects[i].magnitude;
                    if (t < half)
                        effect_force = -mag +
                            (2 * mag * (int32_t)t) / half;
                    else
                        effect_force = mag -
                            (2 * mag * (int32_t)(t - half)) / half;
                }
                break;
            }

            default:
                effect_force = 0;
                break;
        }

        // ── Apply envelope ────────────────────────────────────────
        if (effects[i].attackTime > 0 &&
            elapsed < effects[i].attackTime)
        {
            // ramp up from attackLevel to full magnitude
            int32_t atk = effects[i].attackLevel;
            effect_force = atk + (effect_force - atk) *
                           (int32_t)elapsed / effects[i].attackTime;
        }
        else if (effects[i].fadeTime > 0 &&
                 effects[i].duration != 0xFFFF)
        {
            uint32_t fade_start = effects[i].duration -
                                  effects[i].fadeTime;
            if (elapsed > fade_start)
            {
                // ramp down from full magnitude to fadeLevel
                uint32_t fade_elapsed = elapsed - fade_start;
                int32_t fadelvl = effects[i].fadeLevel;
                effect_force = effect_force -
                    (effect_force - fadelvl) *
                    (int32_t)fade_elapsed / effects[i].fadeTime;
            }
        }

        // ── Apply gain ────────────────────────────────────────────
        // gain is 0-255, 255 = full
        effect_force = (effect_force * effects[i].gain) / 255;

        // ── Add to total ──────────────────────────────────────────
        total_force += effect_force;
    }

    // clamp total force to -10000 to +10000
    if (total_force >  10000) total_force =  10000;
    if (total_force < -10000) total_force = -10000;

    return total_force;
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */


for(int i = 0; i < MAX_EFFECTS; i++){
	effects[i].effectID = 0xFF;       // invalid ID to indicate empty slot
	effects[i].effectType = 0;
	effects[i].duration = 0;
	effects[i].gain = 0;
	effects[i].triggerButton = 0;
	effects[i].triggerRepeatInterval = 0;
	effects[i].samplePeriod = 0;
	effects[i].magnitude = 0;
	effects[i].startMagnitude = 0;
	effects[i].endMagnitude = 0;
	effects[i].offset = 0;
	effects[i].phase = 0;
	effects[i].period = 0;
	effects[i].direction = 0;
	effects[i].coefficient = 0;
	effects[i].posSaturation = 0;
	effects[i].negSaturation = 0;
	effects[i].deadband = 0;
	effects[i].posCoefficient = 0;
	effects[i].negCoefficient = 0;
	effects[i].attackLevel = 0;
	effects[i].fadeLevel = 0;
	effects[i].attackTime = 0;
	effects[i].fadeTime = 0;
	effects[i].sampleCount = 0;
	effects[i].samples = NULL;
	effects[i].active = 0;
	effects[i].startTick = 0;
}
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
  MX_USB_DEVICE_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */

  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
  __HAL_TIM_SET_COUNTER(&htim2, 0); /* center of 0-65535 range */

  /* starting PWM */
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5|GPIO_PIN_4, 0);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	Steering = __HAL_TIM_GET_COUNTER(&htim2);
	L_EN = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_4);
	R_EN = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_5);

    /* Report ID 1: X (16-bit) + 8 buttons */
    uint8_t report1[10];
    report1[0] = 0x01;

    /* x-axis */
    report1[1] = (uint8_t)(Steering & 0xFF);
    report1[2] = (uint8_t)((Steering >> 8) & 0xFF);

    /* y-axis */
    report1[3] = 0x00;
    report1[4] = 0x00;

    /* z-axis */
    report1[5] = 0x00;
    report1[6] = 0x00;

    /* Rz-axis */
    report1[7] = 0x00;
    report1[8] = 0x00;

    /* buttons */
    report1[9] = 0x00;

    USBD_HID_SendReport(&hUsbDeviceFS, report1, sizeof(report1));

    /* PID State report (0x0F): tell host about actuator/device state.
     * Some games won't send force effects until they see this. */
    {
        static uint32_t last_pid_state_tick = 0;
        if (HAL_GetTick() - last_pid_state_tick >= 50)
        {
            last_pid_state_tick = HAL_GetTick();
            uint8_t pid_state[2];
            pid_state[0] = 0x0F;
            /* Bits: [DevicePaused=0][ActuatorsEnabled][SafetySwitch=1][ActuatorOverride=0][ActuatorPower=1] + 3 pad + EffectPlaying + EffectBlockIndex(7) */
            pid_state[1] = actuators_enabled ? 0x22 : 0x20; /* ActuatorPower always on, ActuatorsEnabled flag */
            USBD_HID_SendReport(&hUsbDeviceFS, pid_state, sizeof(pid_state));
        }
    }

    if (FFB_updated)
    {
        FFB_updated = 0;
        last_usb_tick = HAL_GetTick();
        handler_count++;
        printf("FFB_updated");
        last_report_id = FFB_report[0];

        // Debug copy
        for(int d = 0; d < 8; d++) debug_report[d] = FFB_report[d];

        uint8_t id = FFB_report[0];

        // 1. PID Device Control (Output Report 0x0C)
        if (id == 0x0C)
        {
            uint8_t cmd = FFB_report[1];
            switch(cmd)
            {
                case 0x01: actuators_enabled = 1; break;
                case 0x02:
                    actuators_enabled = 0;
                    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 2404); // Center/Idle
                    break;
                case 0x03: // Stop All Effects
                    for (int i = 0; i < MAX_EFFECTS; i++) effects[i].active = 0;
                    break;
                case 0x04: // Device Reset
                    for (int i = 0; i < MAX_EFFECTS; i++) {
                        effects[i].active = 0;
                        effects[i].effectID = 0xFF;
                    }
                    next_effect_id = 0; // Reset the allocator in usbd_hid.c
                    break;
            }
        }

        // 2. Set Effect Report (Output Report 0x10)
        else if (id == 0x10)
        {
            uint8_t idx = FFB_report[1] - 1; // 1-based index to 0-based array
            if (idx < MAX_EFFECTS)
            {
                effects[idx].effectID   = FFB_report[1];
                effects[idx].effectType = FFB_report[2];
                // 16-bit fields (Little Endian per USB HID spec)
                effects[idx].duration   = (uint16_t)(FFB_report[3] | (FFB_report[4] << 8));
                effects[idx].triggerRepeatInterval = (uint16_t)(FFB_report[5] | (FFB_report[6] << 8));
                effects[idx].samplePeriod = (uint16_t)(FFB_report[7] | (FFB_report[8] << 8));
                effects[idx].gain       = FFB_report[9];
                effects[idx].triggerButton = FFB_report[10];
                // Direction Enable is at byte 11, actual direction at 12-13
                effects[idx].direction  = (uint16_t)(FFB_report[12] | (FFB_report[13] << 8));
            }
        }

        // 3. Set Constant Force (Output Report 0x05)
        else if (id == 0x05)
        {
            uint8_t idx = FFB_report[1] - 1;
            if (idx < MAX_EFFECTS)
            {
                // Signed 16-bit magnitude
                effects[idx].magnitude = (int16_t)(FFB_report[2] | (FFB_report[3] << 8));
                // Only auto-enable if the host hasn't explicitly disabled actuators
            }
        }

        // 4. Set Envelope (Output Report 0x11)
        else if (id == 0x11)
        {
            uint8_t idx = FFB_report[1] - 1;
            if (idx < MAX_EFFECTS)
            {
                effects[idx].attackLevel = (uint16_t)(FFB_report[2] | (FFB_report[3] << 8));
                effects[idx].fadeLevel   = (uint16_t)(FFB_report[4] | (FFB_report[5] << 8));
                // 32-bit time fields
                effects[idx].attackTime  = (uint32_t)(FFB_report[6] | (FFB_report[7] << 8) | (FFB_report[8] << 16) | (FFB_report[9] << 24));
                effects[idx].fadeTime    = (uint32_t)(FFB_report[10] | (FFB_report[11] << 8) | (FFB_report[12] << 16) | (FFB_report[13] << 24));
            }
        }

        // 5. Set Condition (Output Report 0x12)
        else if (id == 0x12)
            {
                uint8_t idx = FFB_report[1] - 1;
                if (idx < MAX_EFFECTS)
                {
                    // Change .cpOffset to .offset to match your struct
                	effects[idx].offset         = (int16_t)(FFB_report[3] | (FFB_report[4] << 8));
                	effects[idx].posCoefficient = (int16_t)(FFB_report[5] | (FFB_report[6] << 8));
                	effects[idx].negCoefficient = (int16_t)(FFB_report[7] | (FFB_report[8] << 8));
                	effects[idx].posSaturation  = (int16_t)(FFB_report[9] | (FFB_report[10] << 8));
                	effects[idx].negSaturation  = (int16_t)(FFB_report[11] | (FFB_report[12] << 8));
                	effects[idx].deadband       = (int16_t)(FFB_report[13] | (FFB_report[14] << 8));
                }
            }

        // 6. Set Ramp Force (Output Report 0x06)
        else if (id == 0x06)
        {
            uint8_t idx = FFB_report[1] - 1;
            if (idx < MAX_EFFECTS)
            {
                effects[idx].startMagnitude = (int16_t)(FFB_report[2] | (FFB_report[3] << 8));
                effects[idx].endMagnitude   = (int16_t)(FFB_report[4] | (FFB_report[5] << 8));
            }
        }

        // 7. Set Periodic (Output Report 0x04)
        else if (id == 0x04)
        {
            uint8_t idx = FFB_report[1] - 1;
            if (idx < MAX_EFFECTS)
            {
                effects[idx].magnitude = (int16_t)(FFB_report[2] | (FFB_report[3] << 8));
                effects[idx].offset    = (int16_t)(FFB_report[4] | (FFB_report[5] << 8));
                effects[idx].phase     = (uint16_t)(FFB_report[6] | (FFB_report[7] << 8));
                effects[idx].period = (uint32_t)(FFB_report[8] | (FFB_report[9] << 8) | (FFB_report[10] << 16) | (FFB_report[11] << 24));
            }
        }

        // 8. Effect Operation (Output Report 0x0A)
        else if (id == 0x0A)
        {
            uint8_t idx = FFB_report[1] - 1;
            uint8_t op  = FFB_report[2];
            if (idx < MAX_EFFECTS)
            {
                if (op == 0x01 || op == 0x02) { // Start / Start Solo
                    effects[idx].active = 1;
                    effects[idx].startTick = HAL_GetTick();
                }
                else if (op == 0x03) { // Stop
                    effects[idx].active = 0;
                }
            }
        }

        // 9. PID Block Free (Output Report 0x0B)
        else if (id == 0x0B)
        {
            uint8_t idx = FFB_report[1] - 1;
            if (idx < MAX_EFFECTS) {
                effects[idx].active = 0;
                effects[idx].effectID = 0xFF;
            }
        }
    }

    // TEMPORARY — force actuators enabled for testing

    uint8_t any_active = 0;
    for (int i = 0; i < MAX_EFFECTS; i++)
    {
        if (effects[i].active) { any_active = 1; break; }
    }

    if (any_active || actuators_enabled)
	{
    	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5|GPIO_PIN_4, 1);
		int32_t force = FFB_Render((uint16_t)Steering);

		// scale -10000 to +10000  →  0 to 4808
		// center (0 force) = 2404
		uint32_t duty = (uint32_t)(((force + 10000L) * 4808L) / 20000L);
		if (duty > 4808) duty = 4808;
		__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, duty);
	}
	else
	{
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5|GPIO_PIN_4, 0);
		// actuators disabled — hold center
		__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 2404);
	}

    // Simple Watchdog: If no USB reports seen in 2 seconds, kill effects
    if (HAL_GetTick() - last_usb_tick > 2000) {
        for(int i=0; i<MAX_EFFECTS; i++) effects[i].active = 0;
    }

	HAL_Delay(5);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 23;
  RCC_OscInitStruct.PLL.PLLN = 354;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 8;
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
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 4808;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_ENABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 96;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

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

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI1;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4|GPIO_PIN_5, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PA4 PA5 */
  GPIO_InitStruct.Pin = GPIO_PIN_4|GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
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
#ifdef USE_FULL_ASSERT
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
