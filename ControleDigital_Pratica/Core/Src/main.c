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
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

TIM_HandleTypeDef htim2;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM2_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

//---------------- Parametros do sinal (Sinal 2 do slide) ----------------
#define F_S          10000.0f       // frequencia de chaveamento = amostragem
#define F_SINAL      50.0f          // triangular de 20 ms
#define N_TOTAL      200            // F_S / F_SINAL amostras por periodo
#define N_Q          50             // N_TOTAL / 4

#define REF_MIN      6.0f
#define REF_MID      12.0f
#define REF_MAX      18.0f
#define REF_FS       24.0f          // fundo de escala do PWM da referencia (CH2)

//---------------- PWM ----------------
#define PWM_ARR      8999.0f
#define DUTY_MIN     (0.05f * PWM_ARR)   // 5%
#define DUTY_MAX     (0.95f * PWM_ARR)   // 95%

//---------------- Condicionamento (circuito real): Vadc = 1,017 V + Vo/20 ----------------
#define KC           62.06f         // counts/V   = 0,05001 * 4095/3,3
#define ADC_OFFSET   1261.7f        // counts em Vo = 0  (1,0168 V)

//---------------- Opcoes ----------------
#define VIN_NOM        24.0f        // fonte U4 do esquematico
#define USE_FF         1            // 1 = feedforward (duty = ref/Vin) + PID
#define DRIVER_INVERTE 0            // IR2110: HO segue HIN (nao inverte)
#define U_MAX          (0.5f * PWM_ARR)  // anti-windup do integrador

const uint16_t TABELA_PWM[N_TOTAL] = {
    4500, 4544, 4589, 4634, 4679, 4724, 4769, 4814, 4859, 4904,
    4949, 4994, 5039, 5084, 5129, 5174, 5219, 5264, 5309, 5354,
    5399, 5444, 5489, 5534, 5579, 5624, 5669, 5714, 5759, 5804,
    5849, 5894, 5939, 5984, 6029, 6074, 6119, 6164, 6209, 6254,
    6299, 6344, 6389, 6434, 6479, 6524, 6569, 6614, 6659, 6704,
    6749, 6704, 6659, 6614, 6569, 6524, 6479, 6434, 6389, 6344,
    6299, 6254, 6209, 6164, 6119, 6074, 6029, 5984, 5939, 5894,
    5849, 5804, 5759, 5714, 5669, 5624, 5579, 5534, 5489, 5444,
    5399, 5354, 5309, 5264, 5219, 5174, 5129, 5084, 5039, 4994,
    4949, 4904, 4859, 4814, 4769, 4724, 4679, 4634, 4589, 4544,
    4500, 4455, 4410, 4365, 4320, 4275, 4230, 4185, 4140, 4095,
    4050, 4005, 3960, 3915, 3870, 3825, 3780, 3735, 3690, 3645,
    3600, 3555, 3510, 3465, 3420, 3375, 3330, 3285, 3240, 3195,
    3150, 3105, 3060, 3015, 2970, 2925, 2880, 2835, 2790, 2745,
    2700, 2655, 2610, 2565, 2520, 2475, 2430, 2385, 2340, 2295,
    2250, 2295, 2340, 2385, 2430, 2475, 2520, 2565, 2610, 2655,
    2700, 2745, 2790, 2835, 2880, 2925, 2970, 3015, 3060, 3105,
    3150, 3195, 3240, 3285, 3330, 3375, 3420, 3465, 3510, 3555,
    3600, 3645, 3690, 3735, 3780, 3825, 3870, 3915, 3960, 4005,
    4050, 4095, 4140, 4185, 4230, 4275, 4320, 4365, 4410, 4455,
};

uint8_t modo = 0;

// ---- Estimador de Vin ----
volatile float vo = 0.0f;               // Vo medido [V]
volatile float vin_est = VIN_NOM;       // Vin estimado [V], usado no feedforward
volatile float duty_ap = 0.5f * PWM_ARR; // duty realmente aplicado (apos saturacao)

//---------------- Variaveis (volatile para ver no Live Expressions) ----------------
uint16_t ADC_buffer[1] = {0};       // destino do DMA (1 amostra)

volatile float ref = REF_MID;
volatile float ref_ADC = 0.0f;
volatile uint16_t adc_value = 0;

volatile float ek = 0.0f, ek1 = 0.0f;
volatile float uPk = 0.0f, uIk = 0.0f, uIk1 = 0.0f, uDk = 0.0f, uPIDk = 0.0f;

// Ganhos iniciais conservadores. Aumentar aos poucos na bancada/simulacao
volatile float Kp = 2.0f;
volatile float Ki = 0.05f;
volatile float Kd = 0.0f;

volatile float duty = 0.0f;
volatile uint16_t pwm_buck = 0;
volatile uint16_t pwm_ref = 0;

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
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */

  // Preload nos registradores de comparacao: o duty so muda na fronteira do periodo
	__HAL_TIM_ENABLE_OCxPRELOAD(&htim2, TIM_CHANNEL_1);
	// 1) Arma o ADC + DMA: fica esperando o trigger do TIM3 (TRGO)
	HAL_ADC_Start_DMA(&hadc1, (uint32_t*)ADC_buffer, 1);

	// 2) Liga os PWMs. Ao iniciar o contador, cada update gera um TRGO que dispara o ADC
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);   // PA6 -> PWM do buck (HIN do IR2110)
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 180;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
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

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T2_TRGO;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 8999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_OC_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_TIMING;
  if (HAL_TIM_OC_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA2_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

// Chamada quando o DMA termina de copiar a conversao do ADC para ADC_buffer
// (a cada 100 us, disparada pelo TRGO do TIM3)
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc)
{
    if (hadc->Instance != ADC1) return;

    static uint16_t k = 0;
    float base, integral_nova, comando;
    float contagens = PWM_ARR + 1.0f;  // ARR = 8999
    float minimo = 0.05f*contagens;
    float maximo = 0.95f*contagens;

    adc_value = ADC_buffer[0];

    /* Referencia: 12 -> 18 -> 6 -> 12 V */
    if (k < N_Q)
        ref = REF_MID + (REF_MAX-REF_MID)*k/N_Q;
    else if (k < 3*N_Q)
        ref = REF_MAX - (REF_MAX-REF_MIN)*(k-N_Q)/(2*N_Q);
    else
        ref = REF_MIN + (REF_MID-REF_MIN)*(k-3*N_Q)/N_Q;

    /* Referencia na escala do ADC */
    ref_ADC = ADC_OFFSET + KC*ref;
    ek = ref_ADC - (float)adc_value;

    if (modo == 1)
    {
        /* Malha aberta */
        duty = (float)TABELA_PWM[k];
        uPk = uIk = uIk1 = uDk = uPIDk = 0.0f;
    }
    else
    {
        /* Malha fechada */
        base = USE_FF ? (ref/VIN_NOM)*contagens : 0.0f;

        uPk = Kp*ek;
        uDk = Kd*(ek-ek1);
        integral_nova = uIk1 + Ki*ek;

        if (integral_nova > U_MAX)
            integral_nova = U_MAX;

        if (integral_nova < -U_MAX)
            integral_nova = -U_MAX;

        comando = base + uPk + integral_nova + uDk;

        /* Evita acumular integral no sentido da saturacao */
        if ((comando >= minimo && comando <= maximo) ||
            (comando > maximo && ek < 0.0f) ||
            (comando < minimo && ek > 0.0f))
        {
            uIk1 = integral_nova;
        }

        uIk = uIk1;
        uPIDk = uPk + uIk + uDk;
        duty = base + uPIDk;
    }

    /* Limites do duty */
    if (duty < minimo) duty = minimo;
    if (duty > maximo) duty = maximo;

    pwm_buck = (uint16_t)(DRIVER_INVERTE ?
                         contagens-duty : duty);

    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, pwm_buck);

    //__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, uPk);
    //__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, uIk);
    //__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, uDk);

    ek1 = ek;

    if (++k >= N_TOTAL)
        k = 0;
}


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
