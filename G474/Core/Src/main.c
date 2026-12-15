/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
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
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define printf(...) ((int)0)
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
  uint16_t harmonic;
  float frequency_hz;
  float amplitude_mv_peak;
  float phase_rad;
} DspComponent_t;

typedef struct
{
  float f0_hz;
  float vpp_rec_mv;
  float rms_cmp_mv;
  uint8_t gain;
  uint8_t component_count;
  DspComponent_t components[8];
} DisplayMeasurement_t;

typedef struct
{
  uint8_t *data;
  uint32_t length;
} HostPayloadWriter_t;

typedef enum
{
  GRAPH_MODE_SPECTRUM = 0,
  GRAPH_MODE_WAVE_1T,
  GRAPH_MODE_WAVE_3T
} GraphMode_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ADC_BUF_LEN              4096U
#define ADC_REF_MV               3276U
#define ADC_FULL_SCALE_COUNT     4095U
#define ADC_SAMPLE_RATE_HZ       2033840U
#define FRONTEND_FIXED_GAIN      4.0f
#define ADC_USE_SOFTWARE_TRIGGER 0U
#define ADC_VPP_REJECT_COUNT     16U
#define ADC_ACTIVE_CHANNEL       ADC_CHANNEL_VOPAMP1
#define ADC_AGC_TARGET_P2P_COUNT 3000U
#define ADC_AGC_MIN_P2P_COUNT    4U
#define DSP_MAX_COMPONENTS       8U
#define DSP_MIN_FREQ_HZ          8000.0f
#define DSP_MAX_FREQ_HZ          505000.0f
#define HOST_PACKET_MAGIC        0x34373447UL
#define HOST_PROTOCOL_VERSION    1U
#define HOST_PACKET_MEASUREMENT  1U
#define HOST_STATUS_SIGNAL_FOUND     (1UL << 0U)
#define HOST_STATUS_ADC_CLIPPED      (1UL << 1U)
#define HOST_STATUS_PGA_ACTIVE       (1UL << 2U)
#define HOST_STATUS_FREQUENCY_VALID  (1UL << 4U)
#define HOST_WAVEFORM_COUNT      1024U
#define HOST_SPECTRUM_COUNT      512U
#define HOST_PAYLOAD_SIZE        ((8U * 4U) + 4U + 2U + 2U + 4U + (DSP_MAX_COMPONENTS * 12U) + \
                                  (HOST_WAVEFORM_COUNT * 2U) + (HOST_SPECTRUM_COUNT * 2U))
#define HOST_FRAME_SIZE          (24U + HOST_PAYLOAD_SIZE)
#define HOST_BINARY_ENABLE       0U
#define DACAI_UART_BAUD          115200U
#define DACAI_WAVE_POINTS        100U
#define DACAI_SPECTRUM_POINTS    512U
#define DACAI_GRAPH_MAX_VALUE    200U
#define DACAI_WAVE_ZERO_VALUE    125U
#define DACAI_WAVE_AMPLITUDE_VALUE 70U
#define DACAI_SPECTRUM_AXIS_HZ   500000.0f
#define DACAI_FRAME_MAX_LEN      128U
#define DACAI_PAGE_MAIN          0U
#define DACAI_ID_VPP             5U
#define DACAI_ID_RMS             7U
#define DACAI_ID_FREQ            9U
#define DACAI_ID_WAVEFORM        11U
#define DACAI_ID_PERIOD          12U
#define DACAI_ID_START           12U
#define DACAI_ID_SPECTRUM        13U
#define DACAI_ID_ONE_CYCLE       14U
#define DACAI_ID_THREE_CYCLE     15U
#define DACAI_ID_MODE            17U
#define DACAI_ID_STATUS          19U
#define DACAI_ID_PEAKS           21U
#define DACAI_ID_SAMPLE          23U
#define DACAI_ID_FREQ_TICK0      220U
#define DACAI_ID_FREQ_TICK1      221U
#define DACAI_ID_FREQ_TICK2      222U
#define DACAI_ID_FREQ_TICK3      223U
#define DACAI_ID_FREQ_TICK4      224U
#define DACAI_ID_FREQ_TICK5      225U
#define DACAI_ID_FREQ_TICK_UNIT  226U
#define DACAI_GRAPH_CHANNEL      0U
#define DACAI_UPDATE_INTERVAL_MS 800U
#define DACAI_GRAPH_UPDATE_INTERVAL_MS 30000U
#define DACAI_TX_STALL_TIMEOUT_MS 700U
#define DACAI_RX_FRAME_MAX_LEN   64U
#define DACAI_RX_RING_SIZE       1024U
#define DACAI_TX_RING_SIZE       4096U
#define DACAI_FRAME_TAIL_STATE   0xFFFCFFFFUL
#define DACAI_CTRL_MSG_DATA      0x11U
#define DACAI_CTRL_BUTTON        0x10U
#define DACAI_CTRL_SCREEN        0x01U
#define DACAI_NOTIFY_HANDSHAKE   0x55U
#define DACAI_TEXT_UPDATE_BYTES  420U
#define DACAI_GRAPH_UPDATE_BYTES 900U
#define DACAI_ENABLE             1U
#ifndef M_PI
#define M_PI                     3.14159265358979323846
#endif
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;
OPAMP_HandleTypeDef hopamp1;
TIM_HandleTypeDef htim6;
static UART_HandleTypeDef hdacai_uart;

static uint16_t adc_buf[ADC_BUF_LEN];
static uint16_t adc_hist[ADC_FULL_SCALE_COUNT + 1U];
static float dsp_real[ADC_BUF_LEN];
static float dsp_imag[ADC_BUF_LEN];
static volatile uint8_t adc_done = 0;
static uint8_t pga_current_gain = 8U;
static uint32_t agc_last_scout_vpp_count = 0U;
static GraphMode_t graph_mode = GRAPH_MODE_SPECTRUM;
static uint8_t host_frame[HOST_FRAME_SIZE];
static uint32_t host_sequence = 1U;
static uint8_t dacai_wave_points[DACAI_WAVE_POINTS];
static uint8_t dacai_spectrum_points[DACAI_SPECTRUM_POINTS];
static uint32_t dacai_last_update_ms = 0U;
static uint32_t dacai_last_graph_update_ms = 0U;
static GraphMode_t dacai_last_graph_mode = (GraphMode_t)255;
static uint8_t dacai_force_graph_update = 1U;
static uint16_t dacai_last_spectrum_axis_khz = 0U;
static uint32_t dacai_last_spectrum_signature = 0U;
static uint8_t dacai_boot_visible = 0U;
static uint8_t dacai_rx_frame[DACAI_RX_FRAME_MAX_LEN];
static uint16_t dacai_rx_frame_len = 0U;
static uint32_t dacai_rx_tail_state = 0U;
static volatile uint8_t dacai_rx_ring[DACAI_RX_RING_SIZE];
static volatile uint16_t dacai_rx_head = 0U;
static volatile uint16_t dacai_rx_tail = 0U;
static volatile uint8_t dacai_tx_ring[DACAI_TX_RING_SIZE];
static volatile uint16_t dacai_tx_head = 0U;
static volatile uint16_t dacai_tx_tail = 0U;
static uint16_t dacai_tx_watch_tail = 0U;
static uint32_t dacai_tx_watch_ms = 0U;
static uint8_t dacai_current_page = DACAI_PAGE_MAIN;
static uint8_t dacai_display_started = 0U;
static uint16_t dacai_last_button_control = 0U;
static uint32_t dacai_last_button_ms = 0U;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void MX_ADC1_Init(void);
static void MX_OPAMP1_Init(void);
static void MX_TIM6_Init(void);
static uint8_t ADC_ConfigRegularChannel(uint32_t channel);
static void ADC_PollChannelTest(uint32_t channel, const char *name);
static void ADC_PollOnceTest(void);
static uint32_t ADC_RobustVppCount(const uint16_t *buf, uint32_t len);
static uint8_t ADC_SelectPgaGain(uint32_t direct_vpp_count);
static uint32_t PGA_GainToHal(uint8_t gain);
static uint8_t PGA_ApplyGain(uint8_t gain);
static float PGA_CurrentGainFloat(void);
static uint8_t ADC_CaptureOnce(void);
static uint8_t ADC_CaptureChannel(uint32_t channel);
static void ADC_PrintStats(const uint16_t *buf, uint32_t len);
static void ADC_AnalyzeSpectrum(const uint16_t *buf, uint32_t len, uint32_t avg_count);
static void DSP_FftInPlace(float *real, float *imag, uint32_t n);
static float DSP_FftAmplitude(uint32_t bin, float coherent_sum);
static float DSP_RefinePeakFrequency(uint32_t bin, float sample_rate_hz, uint32_t n);
static DspComponent_t DSP_MeasureComponent(const uint16_t *buf, uint32_t len, float mean_count,
                                           uint16_t harmonic, float frequency_hz, float sample_rate_hz);
static float DSP_AmplitudeCorrection(float frequency_hz);
static void DSP_PrintReconstructedStats(const DspComponent_t *components, uint8_t component_count,
                                        float *vpp_rec_mv, float *rms_cmp_mv);
static void KEY_Init(void);
static void KEY_Scan(void);
static void Dacai_Init(void);
static void Dacai_ShowBoot(void);
static void Dacai_ShowBootForced(void);
static void Dacai_ShowMeasurement(const DisplayMeasurement_t *measurement,
                                  const uint16_t *buf, uint32_t len, float mean_count);
static void Dacai_SendHandshake(void);
static void Dacai_SendGetScreen(void);
static void Dacai_SendTextFloat(uint16_t page, uint16_t control, float value, uint8_t precision);
static void Dacai_SendTextString(uint16_t page, uint16_t control, const char *text);
static void Dacai_SendButtonValue(uint16_t page, uint16_t control, uint8_t value);
static void Dacai_SendGraphClear(uint16_t page, uint16_t control, uint8_t channel);
static void Dacai_SendGraphData(uint16_t page, uint16_t control, uint8_t channel,
                                const uint8_t *data, uint16_t length);
static void Dacai_ServiceTx(void);
static void Dacai_PrepareWaveform(const DisplayMeasurement_t *measurement, uint8_t cycles,
                                  const uint16_t *buf, uint32_t len, float mean_count);
static float Dacai_FindRisingZeroPhase(const DisplayMeasurement_t *measurement, float phase_ref);
static float Dacai_FindAbsoluteRisingZeroPhase(const DisplayMeasurement_t *measurement);
static float Dacai_WrapPhase01(float phase_cycles);
static uint16_t Dacai_SelectSpectrumAxisKHz(const DisplayMeasurement_t *measurement);
static void Dacai_SendSpectrumTicks(uint16_t axis_khz);
static uint32_t Dacai_SpectrumSignature(const DisplayMeasurement_t *measurement);
static void Dacai_PrepareSpectrum(const DisplayMeasurement_t *measurement, uint16_t axis_khz);
static void Dacai_ProcessRx(void);
void Dacai_UartIrqHandler(void);
static void Host_SendMeasurement(const DisplayMeasurement_t *measurement, float dc_mv, uint32_t status_flags);
static uint32_t Host_Crc32(const uint8_t *data, uint32_t length);
static void Host_WriteU8(HostPayloadWriter_t *writer, uint8_t value);
static void Host_WriteU16(HostPayloadWriter_t *writer, uint16_t value);
static void Host_WriteU32(HostPayloadWriter_t *writer, uint32_t value);
static void Host_WriteFloat(HostPayloadWriter_t *writer, float value);
static void Host_WriteI16(HostPayloadWriter_t *writer, int16_t value);
static int16_t Host_MvToCentimvI16(float mv);
static uint16_t Host_MvToCentimvU16(float mv);
static uint32_t FloatToU32(float value);
static void Print_Fixed1(uint32_t value_x10, const char *unit);
static uint32_t isqrt_u64(uint64_t x);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  MX_ADC1_Init();
  MX_OPAMP1_Init();
  MX_TIM6_Init();
  KEY_Init();
#if DACAI_ENABLE
  Dacai_Init();
#endif

  printf("\r\nG474 ADC DMA minimum test\r\n");
  printf("FW: adc-dma-opamp-dacai-contest-20260801-93-spectrum-threshold-sync\r\n");
  printf("ADC input: auto OPAMP1 PGA output / ADC_CHANNEL_VOPAMP1, gain=2/4/8/16/32/64x\r\n");
  printf("Wiring: frontend output -> PA0 and PA1, PA3 -> 1.65V bias, USART1: PA9 TX / PA10 RX\r\n");
  printf("Frontend fixed gain compensation: %.2fx\r\n", (double)FRONTEND_FIXED_GAIN);
  printf("Dacai HMI: teacher-style USART1 IRQ ring buffer\r\n");
  printf("KEY/HMI: PD15 or Dacai buttons select SPEC / WAVE 1T / WAVE 3T\r\n");
  printf("USART1: PA9 TX / PA10 RX text log only\r\n");
  printf("Sample rate: %lu Hz, samples: %lu\r\n",
         (unsigned long)ADC_SAMPLE_RATE_HZ,
         (unsigned long)ADC_BUF_LEN);
#if DACAI_ENABLE
  Dacai_ShowBoot();
#endif
  ADC_PollOnceTest();
  printf("DBG: after ADC poll\r\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */
#if DACAI_ENABLE
    Dacai_ProcessRx();
    Dacai_ServiceTx();
#endif
    if (ADC_CaptureOnce())
    {
      ADC_PrintStats(adc_buf, ADC_BUF_LEN);
    }
#if DACAI_ENABLE
    Dacai_ProcessRx();
    Dacai_ServiceTx();
#endif
    KEY_Scan();
    for (uint8_t idle = 0U; idle < 50U; idle++)
    {
#if DACAI_ENABLE
      Dacai_ProcessRx();
      Dacai_ServiceTx();
#endif
      KEY_Scan();
      HAL_Delay(10U);
    }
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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 75;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
static void MX_ADC1_Init(void)
{
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.GainCompensation = 0;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T6_TRGO;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  if (ADC_ConfigRegularChannel(ADC_ACTIVE_CHANNEL) == 0U)
  {
    Error_Handler();
  }

  if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_OPAMP1_Init(void)
{
  hopamp1.Instance = OPAMP1;
  hopamp1.Init.PowerMode = OPAMP_POWERMODE_HIGHSPEED;
  hopamp1.Init.Mode = OPAMP_PGA_MODE;
  hopamp1.Init.NonInvertingInput = OPAMP_NONINVERTINGINPUT_IO0;
  hopamp1.Init.InternalOutput = DISABLE;
  hopamp1.Init.TimerControlledMuxmode = OPAMP_TIMERCONTROLLEDMUXMODE_DISABLE;
  hopamp1.Init.PgaConnect = OPAMP_PGA_CONNECT_INVERTINGINPUT_IO0_BIAS;
  hopamp1.Init.PgaGain = PGA_GainToHal(pga_current_gain);
  hopamp1.Init.UserTrimming = OPAMP_TRIMMING_FACTORY;
  if (HAL_OPAMP_Init(&hopamp1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_OPAMP_SelfCalibrate(&hopamp1) != HAL_OK)
  {
    Error_Handler();
  }

  hopamp1.Init.InternalOutput = ENABLE;
  if (HAL_OPAMP_Init(&hopamp1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_OPAMP_Start(&hopamp1) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_TIM6_Init(void)
{
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 0;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 73;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }

  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
}

static uint8_t ADC_ConfigRegularChannel(uint32_t channel)
{
  ADC_ChannelConfTypeDef sConfig = {0};

  sConfig.Channel = channel;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_2CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  sConfig.OffsetSign = ADC_OFFSET_SIGN_NEGATIVE;
  sConfig.OffsetSaturation = DISABLE;
  return (HAL_ADC_ConfigChannel(&hadc1, &sConfig) == HAL_OK) ? 1U : 0U;
}

static void ADC_PollChannelTest(uint32_t channel, const char *name)
{
  uint32_t raw;
  uint32_t mv;

  if (ADC_ConfigRegularChannel(channel) == 0U)
  {
    printf("POLL %s: HAL_ADC_ConfigChannel failed, adc_state=0x%08lX, adc_err=0x%08lX\r\n",
           name,
           (unsigned long)HAL_ADC_GetState(&hadc1),
           (unsigned long)HAL_ADC_GetError(&hadc1));
    return;
  }

  if (HAL_ADC_Start(&hadc1) != HAL_OK)
  {
    printf("POLL %s: HAL_ADC_Start failed, adc_state=0x%08lX, adc_err=0x%08lX\r\n",
           name,
           (unsigned long)HAL_ADC_GetState(&hadc1),
           (unsigned long)HAL_ADC_GetError(&hadc1));
    return;
  }

  __HAL_TIM_SET_COUNTER(&htim6, 0U);
  if (HAL_TIM_Base_Start(&htim6) != HAL_OK)
  {
    printf("POLL %s: HAL_TIM_Base_Start failed\r\n", name);
    HAL_ADC_Stop(&hadc1);
    return;
  }

  if (HAL_ADC_PollForConversion(&hadc1, 10U) != HAL_OK)
  {
    printf("POLL %s: timeout, adc_state=0x%08lX, adc_err=0x%08lX, isr=0x%08lX, cr=0x%08lX, cfgr=0x%08lX\r\n",
           name,
           (unsigned long)HAL_ADC_GetState(&hadc1),
           (unsigned long)HAL_ADC_GetError(&hadc1),
           (unsigned long)ADC1->ISR,
           (unsigned long)ADC1->CR,
           (unsigned long)ADC1->CFGR);
    HAL_TIM_Base_Stop(&htim6);
    HAL_ADC_Stop(&hadc1);
    return;
  }

  raw = HAL_ADC_GetValue(&hadc1);
  mv = (raw * ADC_REF_MV) / ADC_FULL_SCALE_COUNT;
  printf("POLL %s: raw=%lu, mv=%lu\r\n",
         name,
         (unsigned long)raw,
         (unsigned long)mv);
  HAL_TIM_Base_Stop(&htim6);
  HAL_ADC_Stop(&hadc1);
}

static void ADC_PollOnceTest(void)
{
  ADC_PollChannelTest(ADC_CHANNEL_1, "PA0 direct");
  ADC_PollChannelTest(ADC_ACTIVE_CHANNEL, "OPAMP1 PGA out");
}

static uint32_t ADC_RobustVppCount(const uint16_t *buf, uint32_t len)
{
  uint32_t i;
  uint32_t reject_count;
  uint32_t skipped_count;
  uint32_t low_count = 0U;
  uint32_t high_count = 0U;

  for (i = 0U; i <= ADC_FULL_SCALE_COUNT; i++)
  {
    adc_hist[i] = 0U;
  }
  for (i = 0U; i < len; i++)
  {
    adc_hist[buf[i]]++;
  }

  reject_count = (len > (ADC_VPP_REJECT_COUNT * 2U)) ? ADC_VPP_REJECT_COUNT : 0U;

  skipped_count = 0U;
  for (i = 0U; i <= ADC_FULL_SCALE_COUNT; i++)
  {
    if ((skipped_count + adc_hist[i]) > reject_count)
    {
      low_count = i;
      break;
    }
    skipped_count += adc_hist[i];
  }

  skipped_count = 0U;
  for (i = ADC_FULL_SCALE_COUNT; ; i--)
  {
    if ((skipped_count + adc_hist[i]) > reject_count)
    {
      high_count = i;
      break;
    }
    skipped_count += adc_hist[i];
    if (i == 0U)
    {
      break;
    }
  }

  return (high_count > low_count) ? (high_count - low_count) : 0U;
}

static uint8_t ADC_SelectPgaGain(uint32_t direct_vpp_count)
{
  static const uint8_t gains[] = {64U, 32U, 16U, 8U, 4U, 2U};
  uint32_t i;

  if (direct_vpp_count < ADC_AGC_MIN_P2P_COUNT)
  {
    return 64U;
  }

  for (i = 0U; i < (sizeof(gains) / sizeof(gains[0])); i++)
  {
    if ((direct_vpp_count * (uint32_t)gains[i]) <= ADC_AGC_TARGET_P2P_COUNT)
    {
      return gains[i];
    }
  }

  return 2U;
}

static uint32_t PGA_GainToHal(uint8_t gain)
{
  switch (gain)
  {
    case 2U:
      return OPAMP_PGA_GAIN_2_OR_MINUS_1;
    case 4U:
      return OPAMP_PGA_GAIN_4_OR_MINUS_3;
    case 8U:
      return OPAMP_PGA_GAIN_8_OR_MINUS_7;
    case 16U:
      return OPAMP_PGA_GAIN_16_OR_MINUS_15;
    case 32U:
      return OPAMP_PGA_GAIN_32_OR_MINUS_31;
    case 64U:
      return OPAMP_PGA_GAIN_64_OR_MINUS_63;
    default:
      return OPAMP_PGA_GAIN_2_OR_MINUS_1;
  }
}

static uint8_t PGA_ApplyGain(uint8_t gain)
{
  if (gain == pga_current_gain && HAL_OPAMP_GetState(&hopamp1) == HAL_OPAMP_STATE_BUSY)
  {
    return 1U;
  }

  if (HAL_OPAMP_Stop(&hopamp1) != HAL_OK)
  {
    return 0U;
  }

  hopamp1.Init.PgaGain = PGA_GainToHal(gain);
  if (HAL_OPAMP_Init(&hopamp1) != HAL_OK)
  {
    return 0U;
  }
  if (HAL_OPAMP_Start(&hopamp1) != HAL_OK)
  {
    return 0U;
  }

  pga_current_gain = gain;
  return 1U;
}

static float PGA_CurrentGainFloat(void)
{
  return (float)pga_current_gain;
}

static uint8_t ADC_CaptureChannel(uint32_t channel)
{
  uint32_t start_tick;

  adc_done = 0;

  if (ADC_ConfigRegularChannel(channel) == 0U)
  {
    printf("ERR: ADC_ConfigRegularChannel failed, channel=0x%08lX\r\n", (unsigned long)channel);
    return 0;
  }

  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_buf, ADC_BUF_LEN) != HAL_OK)
  {
    printf("ERR: HAL_ADC_Start_DMA failed, adc_state=0x%08lX, adc_err=0x%08lX\r\n",
           (unsigned long)HAL_ADC_GetState(&hadc1),
           (unsigned long)HAL_ADC_GetError(&hadc1));
    return 0;
  }

  if (ADC_USE_SOFTWARE_TRIGGER == 0U)
  {
    __HAL_TIM_SET_COUNTER(&htim6, 0U);
    if (HAL_TIM_Base_Start(&htim6) != HAL_OK)
    {
      printf("ERR: HAL_TIM_Base_Start failed\r\n");
      HAL_ADC_Stop_DMA(&hadc1);
      return 0;
    }
  }

  start_tick = HAL_GetTick();
  while (adc_done == 0)
  {
    if ((HAL_GetTick() - start_tick) > 100U)
    {
      uint32_t ndtr = __HAL_DMA_GET_COUNTER(&hdma_adc1);
      printf("ERR: ADC DMA timeout, ndtr=%lu, tim=%lu, adc_state=0x%08lX, adc_err=0x%08lX, dma_state=%lu, dma_err=0x%08lX\r\n",
             (unsigned long)ndtr,
             (unsigned long)__HAL_TIM_GET_COUNTER(&htim6),
             (unsigned long)HAL_ADC_GetState(&hadc1),
             (unsigned long)HAL_ADC_GetError(&hadc1),
             (unsigned long)hdma_adc1.State,
             (unsigned long)hdma_adc1.ErrorCode);
      if (ADC_USE_SOFTWARE_TRIGGER == 0U)
      {
        HAL_TIM_Base_Stop(&htim6);
      }
      HAL_ADC_Stop_DMA(&hadc1);
      return 0;
    }
  }

  if (ADC_USE_SOFTWARE_TRIGGER == 0U)
  {
    HAL_TIM_Base_Stop(&htim6);
  }
  HAL_ADC_Stop_DMA(&hadc1);
  return 1;
}

static uint8_t ADC_CaptureOnce(void)
{
  uint8_t selected_gain;

  if (ADC_CaptureChannel(ADC_CHANNEL_1) == 0U)
  {
    return 0;
  }

  agc_last_scout_vpp_count = ADC_RobustVppCount(adc_buf, ADC_BUF_LEN);
  selected_gain = ADC_SelectPgaGain(agc_last_scout_vpp_count);
  if (PGA_ApplyGain(selected_gain) == 0U)
  {
    printf("ERR: PGA_ApplyGain failed, gain=%lux\r\n", (unsigned long)selected_gain);
    return 0;
  }

  HAL_Delay(1U);
  return ADC_CaptureChannel(ADC_ACTIVE_CHANNEL);
}

static void ADC_PrintStats(const uint16_t *buf, uint32_t len)
{
  uint32_t i;
  uint32_t min_count = 0xFFFFU;
  uint32_t max_count = 0U;
  uint64_t sum = 0U;
  uint64_t sum_sq = 0U;
  uint32_t avg_count;
  uint32_t rms_count;
  uint32_t vpp_low_count = 0U;
  uint32_t vpp_high_count = 0U;
  uint32_t reject_count;
  uint32_t skipped_count;
  uint32_t min_mv;
  uint32_t max_mv;
  uint32_t vpp_mv;
  uint32_t rms_mv;
  float gain = PGA_CurrentGainFloat() * FRONTEND_FIXED_GAIN;

  for (i = 0; i <= ADC_FULL_SCALE_COUNT; i++)
  {
    adc_hist[i] = 0U;
  }

  for (i = 0; i < len; i++)
  {
    uint32_t v = buf[i];
    if (v < min_count)
    {
      min_count = v;
    }
    if (v > max_count)
    {
      max_count = v;
    }
    sum += v;
    adc_hist[v]++;
  }

  avg_count = (uint32_t)(sum / len);

  for (i = 0; i < len; i++)
  {
    int32_t diff = (int32_t)buf[i] - (int32_t)avg_count;
    sum_sq += (uint64_t)(diff * diff);
  }

  reject_count = (len > (ADC_VPP_REJECT_COUNT * 2U)) ? ADC_VPP_REJECT_COUNT : 0U;

  skipped_count = 0U;
  for (i = 0; i <= ADC_FULL_SCALE_COUNT; i++)
  {
    if ((skipped_count + adc_hist[i]) > reject_count)
    {
      vpp_low_count = i;
      break;
    }
    skipped_count += adc_hist[i];
  }

  skipped_count = 0U;
  for (i = ADC_FULL_SCALE_COUNT; ; i--)
  {
    if ((skipped_count + adc_hist[i]) > reject_count)
    {
      vpp_high_count = i;
      break;
    }
    skipped_count += adc_hist[i];
    if (i == 0U)
    {
      break;
    }
  }

  rms_count = isqrt_u64(sum_sq / len);
  min_mv = (min_count * ADC_REF_MV) / ADC_FULL_SCALE_COUNT;
  max_mv = (max_count * ADC_REF_MV) / ADC_FULL_SCALE_COUNT;
  vpp_mv = (uint32_t)((((float)(vpp_high_count - vpp_low_count) * (float)ADC_REF_MV) /
                      ((float)ADC_FULL_SCALE_COUNT * gain)) + 0.5f);
  rms_mv = (uint32_t)((((float)rms_count * (float)ADC_REF_MV) /
                      ((float)ADC_FULL_SCALE_COUNT * gain)) + 0.5f);

  printf("min=%lu(%lumV), max=%lu(%lumV), Vpp_in=%lumV, RMS_in=%lumV, avg=%lumV, gain=%lux, scout_vpp=%lu\r\n",
         (unsigned long)min_count,
         (unsigned long)min_mv,
         (unsigned long)max_count,
         (unsigned long)max_mv,
         (unsigned long)vpp_mv,
         (unsigned long)rms_mv,
         (unsigned long)((avg_count * ADC_REF_MV) / ADC_FULL_SCALE_COUNT),
         (unsigned long)pga_current_gain,
         (unsigned long)agc_last_scout_vpp_count);
  ADC_AnalyzeSpectrum(buf, len, avg_count);
}

static void ADC_AnalyzeSpectrum(const uint16_t *buf, uint32_t len, uint32_t avg_count)
{
  uint32_t i;
  uint32_t k;
  uint32_t min_bin;
  uint32_t max_bin;
  uint32_t max_amp_bin;
  uint32_t fundamental_bin;
  uint32_t max_harmonic;
  uint8_t component_count = 0U;
  float mean_count = (float)avg_count;
  float sample_rate_hz = (float)ADC_SAMPLE_RATE_HZ;
  float coherent_sum = 0.0f;
  float max_amp_mv = 0.0f;
  float threshold_mv;
  float fundamental_threshold_mv;
  float fundamental_hz;
  uint16_t harmonics[DSP_MAX_COMPONENTS];
  DspComponent_t components[DSP_MAX_COMPONENTS];
  DisplayMeasurement_t measurement;
  float gain = PGA_CurrentGainFloat() * FRONTEND_FIXED_GAIN;
  uint32_t status_flags = HOST_STATUS_SIGNAL_FOUND | HOST_STATUS_FREQUENCY_VALID | HOST_STATUS_PGA_ACTIVE;

  if (len != ADC_BUF_LEN)
  {
    return;
  }

  for (i = 0U; i < len; i++)
  {
    float window = 0.5f - 0.5f * cosf(2.0f * (float)M_PI * (float)i / (float)(len - 1U));
    float value_mv = (((float)buf[i] - mean_count) * (float)ADC_REF_MV) /
                     ((float)ADC_FULL_SCALE_COUNT * gain);
    dsp_real[i] = value_mv * window;
    dsp_imag[i] = 0.0f;
    coherent_sum += window;
  }

  DSP_FftInPlace(dsp_real, dsp_imag, len);

  min_bin = (uint32_t)ceilf(DSP_MIN_FREQ_HZ * (float)len / sample_rate_hz);
  max_bin = (uint32_t)floorf(DSP_MAX_FREQ_HZ * (float)len / sample_rate_hz);
  if (max_bin >= (len / 2U))
  {
    max_bin = (len / 2U) - 1U;
  }
  if (min_bin < 1U || min_bin >= max_bin)
  {
    return;
  }

  max_amp_bin = min_bin;
  for (k = min_bin; k <= max_bin; k++)
  {
    float amp_mv = DSP_FftAmplitude(k, coherent_sum);
    if (amp_mv > max_amp_mv)
    {
      max_amp_mv = amp_mv;
      max_amp_bin = k;
    }
  }

  if (max_amp_mv < 1.0f)
  {
    memset(&measurement, 0, sizeof(measurement));
    printf("FFT: no signal\r\n");
  #if DACAI_ENABLE
    Dacai_ShowBoot();
  #endif
    Host_SendMeasurement(&measurement,
                         ((float)avg_count * (float)ADC_REF_MV) / (float)ADC_FULL_SCALE_COUNT,
                         0U);
    return;
  }

  threshold_mv = max_amp_mv * 0.025f;
  if (threshold_mv < 1.5f)
  {
    threshold_mv = 1.5f;
  }
  fundamental_threshold_mv = max_amp_mv * 0.25f;
  if (fundamental_threshold_mv < threshold_mv)
  {
    fundamental_threshold_mv = threshold_mv;
  }

  fundamental_bin = max_amp_bin;
  for (k = min_bin + 1U; (k + 1U) <= max_bin; k++)
  {
    float left = DSP_FftAmplitude(k - 1U, coherent_sum);
    float center = DSP_FftAmplitude(k, coherent_sum);
    float right = DSP_FftAmplitude(k + 1U, coherent_sum);
    if (center >= fundamental_threshold_mv && center > left && center >= right)
    {
      fundamental_bin = k;
      break;
    }
  }

  fundamental_hz = DSP_RefinePeakFrequency(fundamental_bin, sample_rate_hz, len);
  if (fundamental_hz < DSP_MIN_FREQ_HZ || fundamental_hz > DSP_MAX_FREQ_HZ)
  {
    memset(&measurement, 0, sizeof(measurement));
    printf("FFT: freq invalid, f=");
    Print_Fixed1((uint32_t)(fundamental_hz * 10.0f + 0.5f), "Hz");
    printf(", bin=%lu\r\n", (unsigned long)fundamental_bin);
    Host_SendMeasurement(&measurement,
                         ((float)avg_count * (float)ADC_REF_MV) / (float)ADC_FULL_SCALE_COUNT,
                         HOST_STATUS_SIGNAL_FOUND);
  #if DACAI_ENABLE
    Dacai_ShowBoot();
  #endif
    return;
  }

  harmonics[component_count++] = 1U;
  max_harmonic = (uint32_t)floorf(DSP_MAX_FREQ_HZ / fundamental_hz);
  if (max_harmonic > 64U)
  {
    max_harmonic = 64U;
  }

  for (k = 2U; k <= max_harmonic && component_count < DSP_MAX_COMPONENTS; k++)
  {
    float target_hz = fundamental_hz * (float)k;
    uint32_t target_bin = (uint32_t)floorf((target_hz * (float)len / sample_rate_hz) + 0.5f);
    float score_mv;
    float side_mv;

    if (target_bin < 1U || (target_bin + 1U) >= (len / 2U))
    {
      continue;
    }

    score_mv = DSP_FftAmplitude(target_bin, coherent_sum);
    side_mv = DSP_FftAmplitude(target_bin - 1U, coherent_sum);
    if (side_mv > score_mv)
    {
      score_mv = side_mv;
    }
    side_mv = DSP_FftAmplitude(target_bin + 1U, coherent_sum);
    if (side_mv > score_mv)
    {
      score_mv = side_mv;
    }

    if (score_mv >= threshold_mv)
    {
      harmonics[component_count++] = (uint16_t)k;
    }
  }

  for (i = 0U; i < component_count; i++)
  {
    float component_hz = fundamental_hz * (float)harmonics[i];
    components[i] = DSP_MeasureComponent(buf, len, mean_count, harmonics[i], component_hz, sample_rate_hz);
    components[i].amplitude_mv_peak *= DSP_AmplitudeCorrection(component_hz);
  }

  for (i = 0U; i < len; i++)
  {
    if (buf[i] < 8U || buf[i] > (ADC_FULL_SCALE_COUNT - 8U))
    {
      status_flags |= HOST_STATUS_ADC_CLIPPED;
      break;
    }
  }

  DSP_PrintReconstructedStats(components, component_count,
                              &measurement.vpp_rec_mv,
                              &measurement.rms_cmp_mv);
  measurement.f0_hz = fundamental_hz;
  measurement.gain = pga_current_gain;
  measurement.component_count = component_count;
  for (i = 0U; i < component_count; i++)
  {
    measurement.components[i] = components[i];
  }
  printf("FFT: f0=");
  Print_Fixed1((uint32_t)(fundamental_hz * 10.0f + 0.5f), "Hz");
  printf(", comps=%lu", (unsigned long)component_count);
  for (i = 0U; i < component_count; i++)
  {
    uint32_t freq_x10 = (uint32_t)(components[i].frequency_hz * 10.0f + 0.5f);
    uint32_t amp_x10 = (uint32_t)(components[i].amplitude_mv_peak * 10.0f + 0.5f);
    printf(", H%lu:", (unsigned long)components[i].harmonic);
    Print_Fixed1(freq_x10, "Hz");
    printf("/");
    Print_Fixed1(amp_x10, "mVpk");
  }
  printf("\r\n");

#if DACAI_ENABLE
  Dacai_ShowMeasurement(&measurement, buf, len, mean_count);
#endif
  Host_SendMeasurement(&measurement,
                       ((float)avg_count * (float)ADC_REF_MV) / (float)ADC_FULL_SCALE_COUNT,
                       status_flags);
}

static void DSP_FftInPlace(float *real, float *imag, uint32_t n)
{
  uint32_t i;
  uint32_t j = 0U;
  uint32_t length;

  for (i = 1U; i < n; i++)
  {
    uint32_t bit = n >> 1U;
    while ((j & bit) != 0U)
    {
      j ^= bit;
      bit >>= 1U;
    }
    j ^= bit;
    if (i < j)
    {
      float tr = real[i];
      float ti = imag[i];
      real[i] = real[j];
      imag[i] = imag[j];
      real[j] = tr;
      imag[j] = ti;
    }
  }

  for (length = 2U; length <= n; length <<= 1U)
  {
    float angle = -2.0f * (float)M_PI / (float)length;
    float wlen_r = cosf(angle);
    float wlen_i = sinf(angle);
    uint32_t block;

    for (block = 0U; block < n; block += length)
    {
      float wr = 1.0f;
      float wi = 0.0f;
      uint32_t half = length >> 1U;

      for (i = 0U; i < half; i++)
      {
        uint32_t even = block + i;
        uint32_t odd = even + half;
        float vr = real[odd] * wr - imag[odd] * wi;
        float vi = real[odd] * wi + imag[odd] * wr;
        float ur = real[even];
        float ui = imag[even];
        float next_wr;

        real[even] = ur + vr;
        imag[even] = ui + vi;
        real[odd] = ur - vr;
        imag[odd] = ui - vi;

        next_wr = wr * wlen_r - wi * wlen_i;
        wi = wr * wlen_i + wi * wlen_r;
        wr = next_wr;
      }
    }
  }
}

static float DSP_FftAmplitude(uint32_t bin, float coherent_sum)
{
  float magnitude = sqrtf(dsp_real[bin] * dsp_real[bin] + dsp_imag[bin] * dsp_imag[bin]);
  return (2.0f * magnitude) / coherent_sum;
}

static float DSP_RefinePeakFrequency(uint32_t bin, float sample_rate_hz, uint32_t n)
{
  float a0;
  float a1;
  float a2;
  float denominator;
  float delta = 0.0f;

  if (bin < 2U || (bin + 1U) >= (n / 2U))
  {
    return (float)bin * sample_rate_hz / (float)n;
  }

  a0 = sqrtf(dsp_real[bin - 1U] * dsp_real[bin - 1U] + dsp_imag[bin - 1U] * dsp_imag[bin - 1U]);
  a1 = sqrtf(dsp_real[bin] * dsp_real[bin] + dsp_imag[bin] * dsp_imag[bin]);
  a2 = sqrtf(dsp_real[bin + 1U] * dsp_real[bin + 1U] + dsp_imag[bin + 1U] * dsp_imag[bin + 1U]);
  a0 = logf((a0 > 1.0e-12f) ? a0 : 1.0e-12f);
  a1 = logf((a1 > 1.0e-12f) ? a1 : 1.0e-12f);
  a2 = logf((a2 > 1.0e-12f) ? a2 : 1.0e-12f);

  denominator = a0 - 2.0f * a1 + a2;
  if (fabsf(denominator) > 1.0e-9f)
  {
    delta = 0.5f * (a0 - a2) / denominator;
    if (delta > 0.5f)
    {
      delta = 0.5f;
    }
    if (delta < -0.5f)
    {
      delta = -0.5f;
    }
  }

  return ((float)bin + delta) * sample_rate_hz / (float)n;
}

static DspComponent_t DSP_MeasureComponent(const uint16_t *buf, uint32_t len, float mean_count,
                                           uint16_t harmonic, float frequency_hz, float sample_rate_hz)
{
  uint32_t i;
  DspComponent_t component;
  float omega = 2.0f * (float)M_PI * frequency_hz / sample_rate_hz;
  float cos_step = cosf(omega);
  float sin_step = sinf(omega);
  float cos_n = 1.0f;
  float sin_n = 0.0f;
  float sum_r = 0.0f;
  float sum_i = 0.0f;
  float sum_w = 0.0f;
  float gain = PGA_CurrentGainFloat() * FRONTEND_FIXED_GAIN;

  component.harmonic = harmonic;
  component.frequency_hz = frequency_hz;
  component.amplitude_mv_peak = 0.0f;
  component.phase_rad = 0.0f;

  for (i = 0U; i < len; i++)
  {
    float window = 0.5f - 0.5f * cosf(2.0f * (float)M_PI * (float)i / (float)(len - 1U));
    float value_mv = (((float)buf[i] - mean_count) * (float)ADC_REF_MV) /
                     ((float)ADC_FULL_SCALE_COUNT * gain);
    float next_cos;

    sum_r += value_mv * window * cos_n;
    sum_i -= value_mv * window * sin_n;
    sum_w += window;

    next_cos = cos_n * cos_step - sin_n * sin_step;
    sin_n = sin_n * cos_step + cos_n * sin_step;
    cos_n = next_cos;

    if ((i & 255U) == 255U)
    {
      float norm = 1.0f / sqrtf(cos_n * cos_n + sin_n * sin_n);
      cos_n *= norm;
      sin_n *= norm;
    }
  }

  component.amplitude_mv_peak = 2.0f * sqrtf(sum_r * sum_r + sum_i * sum_i) / sum_w;
  component.phase_rad = atan2f(sum_i, sum_r);
  return component;
}

static float DSP_AmplitudeCorrection(float frequency_hz)
{
  if (frequency_hz < 300000.0f)
  {
    return 1.0f;
  }

  if (pga_current_gain == 8U)
  {
    return (frequency_hz >= 450000.0f) ? 0.954f : 0.970f;
  }

  if (pga_current_gain == 32U)
  {
    return (frequency_hz >= 450000.0f) ? 1.087f : 1.055f;
  }

  return 1.0f;
}

static void DSP_PrintReconstructedStats(const DspComponent_t *components, uint8_t component_count,
                                        float *vpp_rec_mv, float *rms_cmp_mv)
{
  uint32_t i;
  uint32_t p;
  float square_sum = 0.0f;
  float wave_min = 1.0e30f;
  float wave_max = -1.0e30f;
  float rms_mv;
  float vpp_mv;

  if (component_count == 0U)
  {
    *vpp_rec_mv = 0.0f;
    *rms_cmp_mv = 0.0f;
    return;
  }

  for (i = 0U; i < component_count; i++)
  {
    square_sum += components[i].amplitude_mv_peak * components[i].amplitude_mv_peak;
  }
  rms_mv = sqrtf(square_sum * 0.5f);

  for (p = 0U; p < 4096U; p++)
  {
    float phase_cycles = (float)p / 4096.0f;
    float value_mv = 0.0f;

    for (i = 0U; i < component_count; i++)
    {
      value_mv += components[i].amplitude_mv_peak *
                  cosf((2.0f * (float)M_PI * (float)components[i].harmonic * phase_cycles) +
                       components[i].phase_rad);
    }

    if (value_mv < wave_min)
    {
      wave_min = value_mv;
    }
    if (value_mv > wave_max)
    {
      wave_max = value_mv;
    }
  }

  vpp_mv = wave_max - wave_min;
  *vpp_rec_mv = vpp_mv;
  *rms_cmp_mv = rms_mv;
  printf("RECON: Vpp_rec=");
  Print_Fixed1((uint32_t)(vpp_mv * 10.0f + 0.5f), "mV");
  printf(", RMS_cmp=");
  Print_Fixed1((uint32_t)(rms_mv * 10.0f + 0.5f), "mV");
  printf("\r\n");
}

static void KEY_Init(void)
{
  GPIO_InitTypeDef gpio = {0};

  __HAL_RCC_GPIOD_CLK_ENABLE();
  gpio.Pin = GPIO_PIN_15;
  gpio.Mode = GPIO_MODE_INPUT;
  gpio.Pull = GPIO_PULLUP;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &gpio);
}

static void KEY_Scan(void)
{
  static GPIO_PinState last_state = GPIO_PIN_SET;
  static uint32_t last_tick = 0U;
  GPIO_PinState state = HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_15);
  uint32_t now = HAL_GetTick();

  if ((last_state == GPIO_PIN_SET) && (state == GPIO_PIN_RESET) && ((now - last_tick) > 150U))
  {
    if (graph_mode == GRAPH_MODE_SPECTRUM)
    {
      graph_mode = GRAPH_MODE_WAVE_1T;
    }
    else if (graph_mode == GRAPH_MODE_WAVE_1T)
    {
      graph_mode = GRAPH_MODE_WAVE_3T;
    }
    else
    {
      graph_mode = GRAPH_MODE_SPECTRUM;
    }
    dacai_force_graph_update = 1U;
    dacai_last_update_ms = 0U;
    dacai_last_graph_update_ms = 0U;
    last_tick = now;
  }

  last_state = state;
}

static void Dacai_PutU8(uint8_t *frame, uint16_t *length, uint8_t value)
{
  if (*length < DACAI_FRAME_MAX_LEN)
  {
    frame[(*length)++] = value;
  }
}

static void Dacai_PutU16(uint8_t *frame, uint16_t *length, uint16_t value)
{
  Dacai_PutU8(frame, length, (uint8_t)(value >> 8U));
  Dacai_PutU8(frame, length, (uint8_t)value);
}

static void Dacai_PutU32(uint8_t *frame, uint16_t *length, uint32_t value)
{
  Dacai_PutU8(frame, length, (uint8_t)(value >> 24U));
  Dacai_PutU8(frame, length, (uint8_t)(value >> 16U));
  Dacai_PutU8(frame, length, (uint8_t)(value >> 8U));
  Dacai_PutU8(frame, length, (uint8_t)value);
}

static uint16_t Dacai_RingNext(uint16_t value, uint16_t size)
{
  return (uint16_t)((value + 1U) & (size - 1U));
}

static uint16_t Dacai_TxFreeBytes(void)
{
  uint16_t used = (uint16_t)((dacai_tx_head - dacai_tx_tail) & (DACAI_TX_RING_SIZE - 1U));
  return (uint16_t)(DACAI_TX_RING_SIZE - 1U - used);
}

static uint8_t Dacai_TxEnqueue(const uint8_t *data, uint16_t length)
{
  uint16_t head;

  if (data == NULL || length == 0U || Dacai_TxFreeBytes() < length)
  {
    return 0U;
  }

  head = dacai_tx_head;
  for (uint16_t i = 0U; i < length; i++)
  {
    dacai_tx_ring[head] = data[i];
    head = Dacai_RingNext(head, DACAI_TX_RING_SIZE);
  }
  __DMB();
  dacai_tx_head = head;
  USART1->CR1 |= USART_CR1_TXEIE_TXFNFIE;
  return 1U;
}

static void Dacai_ServiceTx(void)
{
  uint16_t head = dacai_tx_head;
  uint16_t tail = dacai_tx_tail;
  uint32_t now = HAL_GetTick();

  if (head == tail)
  {
    dacai_tx_watch_tail = tail;
    dacai_tx_watch_ms = now;
    USART1->CR1 &= ~USART_CR1_TXEIE_TXFNFIE;
    return;
  }

  if ((USART1->CR1 & USART_CR1_TXEIE_TXFNFIE) == 0U)
  {
    USART1->CR1 |= USART_CR1_TXEIE_TXFNFIE;
  }

  /* TX 卡死看门狗已移除：原逻辑在帧发送途中复位 TX 队列，会把
     [0xB3 0x00]...[0xB3 0x01] 更新序列从中间截断，屏幕停留在
     "自动上报关闭"状态 -> 触摸按键不再上报（卡死不响应）。
     参考 hmi_screen.c：TX 由中断自排空，队列满则 tx_enqueue 丢弃
     本次更新（安全）。此处仅保留 TXEIE 兜底重使能，不再中途复位。 */
}

static uint8_t Dacai_RxPop(uint8_t *value)
{
  uint16_t tail;

  if (value == NULL || dacai_rx_tail == dacai_rx_head)
  {
    return 0U;
  }

  tail = dacai_rx_tail;
  *value = dacai_rx_ring[tail];
  dacai_rx_tail = Dacai_RingNext(tail, DACAI_RX_RING_SIZE);
  return 1U;
}

static void Dacai_SendFrame(const uint8_t *payload, uint16_t payload_length)
{
  uint8_t frame[DACAI_FRAME_MAX_LEN];
  uint16_t length = 0U;

  if (payload_length > (DACAI_FRAME_MAX_LEN - 5U))
  {
    return;
  }

  Dacai_PutU8(frame, &length, 0xEEU);
  for (uint16_t i = 0U; i < payload_length; i++)
  {
    Dacai_PutU8(frame, &length, payload[i]);
  }
  Dacai_PutU8(frame, &length, 0xFFU);
  Dacai_PutU8(frame, &length, 0xFCU);
  Dacai_PutU8(frame, &length, 0xFFU);
  Dacai_PutU8(frame, &length, 0xFFU);

  (void)Dacai_TxEnqueue(frame, length);
}

static void Dacai_Init(void)
{
  dacai_rx_head = 0U;
  dacai_rx_tail = 0U;
  dacai_tx_head = 0U;
  dacai_tx_tail = 0U;
  dacai_tx_watch_tail = 0U;
  dacai_tx_watch_ms = HAL_GetTick();
  dacai_rx_frame_len = 0U;
  dacai_rx_tail_state = 0U;
  dacai_current_page = DACAI_PAGE_MAIN;
  dacai_display_started = 0U;
  dacai_last_update_ms = 0U;
  dacai_last_graph_update_ms = 0U;
  dacai_last_graph_mode = (GraphMode_t)255;
  dacai_force_graph_update = 1U;

  USART1->ICR = USART_ICR_PECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_ORECF;
  USART1->CR1 |= USART_CR1_RXNEIE_RXFNEIE;
  HAL_NVIC_SetPriority(USART1_IRQn, 5U, 0U);
  HAL_NVIC_EnableIRQ(USART1_IRQn);

  Dacai_SendHandshake();
  Dacai_SendGetScreen();
}

static void Dacai_SendHandshake(void)
{
  const uint8_t payload[] = {0x04U};
  Dacai_SendFrame(payload, (uint16_t)sizeof(payload));
}

static void Dacai_SendGetScreen(void)
{
  const uint8_t payload[] = {0xB1U, 0x01U};
  Dacai_SendFrame(payload, (uint16_t)sizeof(payload));
}

static void Dacai_SendScreenUpdateEnable(uint8_t enable)
{
  const uint8_t payload[] = {0xB3U, enable ? 0x01U : 0x00U};
  Dacai_SendFrame(payload, (uint16_t)sizeof(payload));
}

static void Dacai_HandleFrame(const uint8_t *frame, uint16_t length)
{
  uint16_t page;
  uint16_t control;
  uint8_t type;
  uint8_t button_value = 1U;
  uint32_t now;

  if (frame == NULL || length < 6U || frame[0] != 0xEEU)
  {
    return;
  }

  if (frame[1] == DACAI_NOTIFY_HANDSHAKE)
  {
    Dacai_SendGetScreen();
    return;
  }

  if (frame[1] != 0xB1U || length < 9U)
  {
    return;
  }

  if (frame[2] == DACAI_CTRL_SCREEN)
  {
    dacai_current_page = (uint8_t)(((uint16_t)frame[3] << 8U) | frame[4]);
    dacai_last_update_ms = 0U;
    dacai_force_graph_update = 1U;
    return;
  }

  if (frame[2] != DACAI_CTRL_MSG_DATA || length < 12U)
  {
    return;
  }

  page = ((uint16_t)frame[3] << 8U) | frame[4];
  control = ((uint16_t)frame[5] << 8U) | frame[6];
  type = frame[7];
  if (length > 12U)
  {
    button_value = frame[8];
  }
  if (page != DACAI_PAGE_MAIN)
  {
    return;
  }

  if (control != DACAI_ID_START &&
      control != DACAI_ID_ONE_CYCLE &&
      control != DACAI_ID_THREE_CYCLE)
  {
    return;
  }

  (void)type;
  (void)button_value;

  now = HAL_GetTick();
  if (control == dacai_last_button_control &&
      (now - dacai_last_button_ms) < 250U)
  {
    return;
  }
  dacai_last_button_control = control;
  dacai_last_button_ms = now;

  if (control == DACAI_ID_START)
  {
    dacai_display_started = 1U;
    dacai_force_graph_update = 1U;
    dacai_last_update_ms = 0U;
    dacai_last_graph_update_ms = 0U;
    dacai_last_graph_mode = (GraphMode_t)255;
    dacai_last_spectrum_axis_khz = 0U;
    dacai_last_spectrum_signature = 0U;
    dacai_boot_visible = 0U;
    Dacai_SendTextString(DACAI_PAGE_MAIN, DACAI_ID_STATUS, "START");
    Dacai_SendButtonValue(DACAI_PAGE_MAIN, DACAI_ID_START, 1U);
    Dacai_SendButtonValue(DACAI_PAGE_MAIN, DACAI_ID_ONE_CYCLE,
                          (graph_mode == GRAPH_MODE_WAVE_1T) ? 1U : 0U);
    Dacai_SendButtonValue(DACAI_PAGE_MAIN, DACAI_ID_THREE_CYCLE,
                          (graph_mode == GRAPH_MODE_WAVE_3T) ? 1U : 0U);
    Dacai_SendScreenUpdateEnable(1U);
  }
  else if (control == DACAI_ID_ONE_CYCLE)
  {
    if (graph_mode == GRAPH_MODE_WAVE_1T)
    {
      return;
    }
    graph_mode = GRAPH_MODE_WAVE_1T;
    dacai_force_graph_update = 1U;
    dacai_last_update_ms = 0U;
    dacai_last_graph_update_ms = 0U;
    Dacai_SendButtonValue(DACAI_PAGE_MAIN, DACAI_ID_ONE_CYCLE, 1U);
    Dacai_SendButtonValue(DACAI_PAGE_MAIN, DACAI_ID_THREE_CYCLE, 0U);
    Dacai_SendScreenUpdateEnable(1U);
  }
  else if (control == DACAI_ID_THREE_CYCLE)
  {
    if (graph_mode == GRAPH_MODE_WAVE_3T)
    {
      return;
    }
    graph_mode = GRAPH_MODE_WAVE_3T;
    dacai_force_graph_update = 1U;
    dacai_last_update_ms = 0U;
    dacai_last_graph_update_ms = 0U;
    Dacai_SendButtonValue(DACAI_PAGE_MAIN, DACAI_ID_ONE_CYCLE, 0U);
    Dacai_SendButtonValue(DACAI_PAGE_MAIN, DACAI_ID_THREE_CYCLE, 1U);
    Dacai_SendScreenUpdateEnable(1U);
  }
}

static void Dacai_ProcessRxByte(uint8_t value)
{
  if (dacai_rx_frame_len == 0U)
  {
    if (value != 0xEEU)
    {
      return;
    }
    dacai_rx_frame[0] = value;
    dacai_rx_frame_len = 1U;
    dacai_rx_tail_state = value;
    return;
  }

  if (dacai_rx_frame_len >= DACAI_RX_FRAME_MAX_LEN)
  {
    dacai_rx_frame_len = 0U;
    dacai_rx_tail_state = 0U;
    if (value == 0xEEU)
    {
      dacai_rx_frame[0] = value;
      dacai_rx_frame_len = 1U;
      dacai_rx_tail_state = value;
    }
    return;
  }

  dacai_rx_frame[dacai_rx_frame_len++] = value;
  dacai_rx_tail_state = (dacai_rx_tail_state << 8U) | value;
  if (dacai_rx_tail_state == DACAI_FRAME_TAIL_STATE)
  {
    Dacai_HandleFrame(dacai_rx_frame, dacai_rx_frame_len);
    dacai_rx_frame_len = 0U;
    dacai_rx_tail_state = 0U;
  }
}

static void Dacai_ProcessRx(void)
{
  uint8_t value;
  while (Dacai_RxPop(&value) != 0U)
  {
    Dacai_ProcessRxByte(value);
  }
}

void Dacai_UartIrqHandler(void)
{
  uint32_t status = USART1->ISR;

  if ((status & USART_ISR_RXNE_RXFNE) != 0U)
  {
    uint8_t value = (uint8_t)USART1->RDR;
    uint16_t next = Dacai_RingNext(dacai_rx_head, DACAI_RX_RING_SIZE);
    if (next != dacai_rx_tail)
    {
      dacai_rx_ring[dacai_rx_head] = value;
      dacai_rx_head = next;
    }
  }

  if ((status & (USART_ISR_PE | USART_ISR_FE | USART_ISR_NE | USART_ISR_ORE)) != 0U)
  {
    USART1->ICR = USART_ICR_PECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_ORECF;
  }

  if (((status & USART_ISR_TXE_TXFNF) != 0U) &&
      ((USART1->CR1 & USART_CR1_TXEIE_TXFNFIE) != 0U))
  {
    uint16_t tail = dacai_tx_tail;
    if (tail != dacai_tx_head)
    {
      USART1->TDR = dacai_tx_ring[tail];
      dacai_tx_tail = Dacai_RingNext(tail, DACAI_TX_RING_SIZE);
    }
    else
    {
      USART1->CR1 &= ~USART_CR1_TXEIE_TXFNFIE;
    }
  }
}

static void Dacai_SendTextFloat(uint16_t page, uint16_t control, float value, uint8_t precision)
{
  uint8_t payload[16];
  uint16_t length = 0U;
  union
  {
    float f;
    uint32_t u;
  } converted;

  if (!isfinite(value))
  {
    value = 0.0f;
  }
  converted.f = value;

  Dacai_PutU8(payload, &length, 0xB1U);
  Dacai_PutU8(payload, &length, 0x07U);
  Dacai_PutU16(payload, &length, page);
  Dacai_PutU16(payload, &length, control);
  Dacai_PutU8(payload, &length, 0x02U);
  Dacai_PutU8(payload, &length, (uint8_t)((precision & 0x0FU) | 0x80U));
  Dacai_PutU32(payload, &length, converted.u);
  Dacai_SendFrame(payload, length);
}

static void Dacai_SendTextString(uint16_t page, uint16_t control, const char *text)
{
  uint8_t payload[DACAI_FRAME_MAX_LEN - 5U];
  uint16_t length = 0U;

  if (text == NULL)
  {
    text = "";
  }

  Dacai_PutU8(payload, &length, 0xB1U);
  Dacai_PutU8(payload, &length, 0x10U);
  Dacai_PutU16(payload, &length, page);
  Dacai_PutU16(payload, &length, control);
  while (*text != '\0' && length < (uint16_t)(sizeof(payload) - 1U))
  {
    Dacai_PutU8(payload, &length, (uint8_t)*text);
    text++;
  }
  Dacai_PutU8(payload, &length, 0x00U);
  Dacai_SendFrame(payload, length);
}

static void Dacai_SendButtonValue(uint16_t page, uint16_t control, uint8_t value)
{
  uint8_t payload[10];
  uint16_t length = 0U;

  Dacai_PutU8(payload, &length, 0xB1U);
  Dacai_PutU8(payload, &length, 0x10U);
  Dacai_PutU16(payload, &length, page);
  Dacai_PutU16(payload, &length, control);
  Dacai_PutU8(payload, &length, value ? 1U : 0U);
  Dacai_SendFrame(payload, length);
}

static void Dacai_SendGraphClear(uint16_t page, uint16_t control, uint8_t channel)
{
  uint8_t payload[8];
  uint16_t length = 0U;

  Dacai_PutU8(payload, &length, 0xB1U);
  Dacai_PutU8(payload, &length, 0x33U);
  Dacai_PutU16(payload, &length, page);
  Dacai_PutU16(payload, &length, control);
  Dacai_PutU8(payload, &length, channel);
  Dacai_SendFrame(payload, length);
}

static void Dacai_SendGraphData(uint16_t page, uint16_t control, uint8_t channel,
                                const uint8_t *data, uint16_t data_length)
{
  uint8_t payload[DACAI_FRAME_MAX_LEN - 5U];
  const uint16_t header_len = 9U;
  uint16_t offset = 0U;

  if (data == NULL || data_length > DACAI_SPECTRUM_POINTS)
  {
    return;
  }

  while (offset < data_length)
  {
    uint16_t length = 0U;
    uint16_t chunk_len = data_length - offset;
    uint16_t max_chunk = (uint16_t)(sizeof(payload) - header_len);

    if (chunk_len > max_chunk)
    {
      chunk_len = max_chunk;
    }

    Dacai_PutU8(payload, &length, 0xB1U);
    Dacai_PutU8(payload, &length, 0x32U);
    Dacai_PutU16(payload, &length, page);
    Dacai_PutU16(payload, &length, control);
    Dacai_PutU8(payload, &length, channel);
    Dacai_PutU16(payload, &length, chunk_len);
    for (uint16_t i = 0U; i < chunk_len; i++)
    {
      Dacai_PutU8(payload, &length, data[offset + i]);
    }
    Dacai_SendFrame(payload, length);
    offset = (uint16_t)(offset + chunk_len);
  }
}

static float Dacai_FindRisingZeroPhase(const DisplayMeasurement_t *measurement, float phase_ref)
{
  const uint16_t search_steps = 720U;
  float best_phase = -0.25f;
  float best_distance = 10.0f;
  float prev_phase = -0.50f;
  float prev_value = 0.0f;

  if (measurement == NULL || measurement->component_count == 0U)
  {
    return best_phase;
  }

  for (uint32_t c = 0U; c < measurement->component_count; c++)
  {
    float stable_phase = measurement->components[c].phase_rad -
                         ((float)measurement->components[c].harmonic * phase_ref);
    prev_value += measurement->components[c].amplitude_mv_peak *
                  cosf((2.0f * (float)M_PI * (float)measurement->components[c].harmonic * prev_phase) +
                       stable_phase);
  }

  for (uint16_t i = 1U; i <= search_steps; i++)
  {
    float phase = -0.50f + ((float)i / (float)search_steps);
    float value = 0.0f;

    for (uint32_t c = 0U; c < measurement->component_count; c++)
    {
      float stable_phase = measurement->components[c].phase_rad -
                           ((float)measurement->components[c].harmonic * phase_ref);
      value += measurement->components[c].amplitude_mv_peak *
               cosf((2.0f * (float)M_PI * (float)measurement->components[c].harmonic * phase) +
                    stable_phase);
    }

    if (prev_value <= 0.0f && value >= 0.0f)
    {
      float crossing = phase;
      float delta = value - prev_value;
      float distance;

      if (fabsf(delta) > 1.0e-6f)
      {
        crossing = prev_phase + ((0.0f - prev_value) / delta) * (phase - prev_phase);
      }

      distance = fabsf(crossing + 0.25f);
      if (distance < best_distance)
      {
        best_distance = distance;
        best_phase = crossing;
      }
    }

    prev_phase = phase;
    prev_value = value;
  }

  return best_phase;
}

static float Dacai_FindAbsoluteRisingZeroPhase(const DisplayMeasurement_t *measurement)
{
  const uint16_t search_steps = 720U;
  float prev_phase = 0.0f;
  float prev_value = 0.0f;

  if (measurement == NULL || measurement->component_count == 0U)
  {
    return 0.0f;
  }

  for (uint32_t c = 0U; c < measurement->component_count; c++)
  {
    prev_value += measurement->components[c].amplitude_mv_peak *
                  cosf(measurement->components[c].phase_rad);
  }

  for (uint16_t i = 1U; i <= search_steps; i++)
  {
    float phase = (float)i / (float)search_steps;
    float value = 0.0f;

    for (uint32_t c = 0U; c < measurement->component_count; c++)
    {
      value += measurement->components[c].amplitude_mv_peak *
               cosf((2.0f * (float)M_PI * (float)measurement->components[c].harmonic * phase) +
                    measurement->components[c].phase_rad);
    }

    if (prev_value <= 0.0f && value >= 0.0f)
    {
      float delta = value - prev_value;
      if (fabsf(delta) > 1.0e-6f)
      {
        return Dacai_WrapPhase01(prev_phase + ((0.0f - prev_value) / delta) * (phase - prev_phase));
      }
      return Dacai_WrapPhase01(phase);
    }

    prev_phase = phase;
    prev_value = value;
  }

  if (measurement->components[0].amplitude_mv_peak > 0.5f)
  {
    return Dacai_WrapPhase01((-0.25f) - (measurement->components[0].phase_rad / (2.0f * (float)M_PI)));
  }
  return 0.0f;
}

static float Dacai_WrapPhase01(float phase_cycles)
{
  float wrapped = phase_cycles - floorf(phase_cycles);
  if (wrapped < 0.0f)
  {
    wrapped += 1.0f;
  }
  return wrapped;
}

static void Dacai_PrepareWaveform(const DisplayMeasurement_t *measurement, uint8_t cycles,
                                  const uint16_t *buf, uint32_t len, float mean_count)
{
  float phase_ref = 0.0f;
  float phase_offset = -0.25f;
  float display_cycles = (cycles == 3U) ? 3.0f : 1.0f;
  float scale_mv = measurement->vpp_rec_mv * 0.55f;

  (void)buf;
  (void)len;
  (void)mean_count;

  if (measurement->component_count > 0U)
  {
    phase_ref = measurement->components[0].phase_rad / (float)measurement->components[0].harmonic;
  }
  if (scale_mv < 1.0f)
  {
    scale_mv = 1.0f;
  }
  phase_offset = Dacai_FindRisingZeroPhase(measurement, phase_ref);

  for (uint16_t i = 0U; i < DACAI_WAVE_POINTS; i++)
  {
    float phase_cycles = (((float)i / (float)(DACAI_WAVE_POINTS - 1U)) * display_cycles) + phase_offset;
    float value_mv = 0.0f;
    int32_t plotted;

    for (uint32_t c = 0U; c < measurement->component_count; c++)
    {
      float stable_phase = measurement->components[c].phase_rad -
                           ((float)measurement->components[c].harmonic * phase_ref);
      value_mv += measurement->components[c].amplitude_mv_peak *
                  cosf((2.0f * (float)M_PI * (float)measurement->components[c].harmonic * phase_cycles) +
                       stable_phase);
    }

    plotted = (int32_t)((float)DACAI_WAVE_ZERO_VALUE +
                        (value_mv / scale_mv) * (float)DACAI_WAVE_AMPLITUDE_VALUE);
    if (plotted < 0)
    {
      plotted = 0;
    }
    if (plotted > DACAI_GRAPH_MAX_VALUE)
    {
      plotted = DACAI_GRAPH_MAX_VALUE;
    }
    dacai_wave_points[i] = (uint8_t)plotted;
  }
}

static uint16_t Dacai_SelectSpectrumAxisKHz(const DisplayMeasurement_t *measurement)
{
  float max_freq_hz = 0.0f;
  float min_amp_mv = 0.0f;

  if (measurement != NULL)
  {
    if (measurement->component_count > 0U)
    {
      min_amp_mv = measurement->components[0].amplitude_mv_peak * 0.025f;
      if (min_amp_mv < 1.5f)
      {
        min_amp_mv = 1.5f;
      }
    }
    for (uint32_t i = 0U; i < measurement->component_count; i++)
    {
      float component_freq_hz = measurement->f0_hz * (float)measurement->components[i].harmonic;
      if (measurement->components[i].amplitude_mv_peak < min_amp_mv)
      {
        continue;
      }
      if (component_freq_hz > max_freq_hz)
      {
        max_freq_hz = component_freq_hz;
      }
    }
  }

  if (max_freq_hz <= 50000.0f)
  {
    return 50U;
  }
  if (max_freq_hz <= 100000.0f)
  {
    return 100U;
  }
  if (max_freq_hz <= 200000.0f)
  {
    return 200U;
  }
  return 500U;
}

static void Dacai_SendSpectrumTicks(uint16_t axis_khz)
{
  static const uint16_t tick_ids[6] = {
      DACAI_ID_FREQ_TICK0, DACAI_ID_FREQ_TICK1, DACAI_ID_FREQ_TICK2,
      DACAI_ID_FREQ_TICK3, DACAI_ID_FREQ_TICK4, DACAI_ID_FREQ_TICK5};
  char text[8];

  for (uint8_t i = 0U; i < 6U; i++)
  {
    (void)snprintf(text, sizeof(text), "%u", (unsigned int)((axis_khz * i) / 5U));
    Dacai_SendTextString(DACAI_PAGE_MAIN, tick_ids[i], text);
  }
  Dacai_SendTextString(DACAI_PAGE_MAIN, DACAI_ID_FREQ_TICK_UNIT, "kHz");
}

static uint32_t Dacai_SpectrumSignature(const DisplayMeasurement_t *measurement)
{
  uint32_t signature = 2166136261UL;

  if (measurement == NULL)
  {
    return 0U;
  }

  signature ^= measurement->component_count;
  signature *= 16777619UL;
  for (uint32_t i = 0U; i < measurement->component_count; i++)
  {
    uint32_t amp_x5mv = (uint32_t)((measurement->components[i].amplitude_mv_peak / 5.0f) + 0.5f);
    uint32_t freq_khz = (uint32_t)((measurement->components[i].frequency_hz / 1000.0f) + 0.5f);

    signature ^= (uint32_t)measurement->components[i].harmonic;
    signature *= 16777619UL;
    signature ^= amp_x5mv;
    signature *= 16777619UL;
    signature ^= freq_khz;
    signature *= 16777619UL;
  }

  return signature;
}

static void Dacai_PrepareSpectrum(const DisplayMeasurement_t *measurement, uint16_t axis_khz)
{
  float max_amp = 1.0f;
  float axis_hz = (float)axis_khz * 1000.0f;
  float min_amp_mv = 0.0f;

  if (axis_hz < 1000.0f)
  {
    axis_hz = DACAI_SPECTRUM_AXIS_HZ;
  }

  memset(dacai_spectrum_points, 0, sizeof(dacai_spectrum_points));
  if (measurement->component_count > 0U)
  {
    min_amp_mv = measurement->components[0].amplitude_mv_peak * 0.025f;
    if (min_amp_mv < 1.5f)
    {
      min_amp_mv = 1.5f;
    }
  }

  for (uint32_t i = 0U; i < measurement->component_count; i++)
  {
    if (measurement->components[i].amplitude_mv_peak < min_amp_mv)
    {
      continue;
    }
    if (measurement->components[i].amplitude_mv_peak > max_amp)
    {
      max_amp = measurement->components[i].amplitude_mv_peak;
    }
  }

  for (uint32_t i = 0U; i < measurement->component_count; i++)
  {
    float freq_hz = measurement->f0_hz * (float)measurement->components[i].harmonic;
    uint32_t x;
    uint32_t y;

    if (measurement->components[i].amplitude_mv_peak < min_amp_mv)
    {
      continue;
    }
    if (freq_hz < 0.0f)
    {
      freq_hz = 0.0f;
    }
    if (freq_hz > axis_hz)
    {
      freq_hz = axis_hz;
    }

    x = (uint32_t)((freq_hz * (float)(DACAI_SPECTRUM_POINTS - 1U) / axis_hz) + 0.5f);
    y = (uint32_t)((measurement->components[i].amplitude_mv_peak *
                    (float)DACAI_GRAPH_MAX_VALUE / max_amp) + 0.5f);
    if (y > DACAI_GRAPH_MAX_VALUE)
    {
      y = DACAI_GRAPH_MAX_VALUE;
    }
    if (x < DACAI_SPECTRUM_POINTS)
    {
      if (y > dacai_spectrum_points[x])
      {
        dacai_spectrum_points[x] = (uint8_t)y;
      }
    }
  }
}

static void Dacai_ShowBootForced(void)
{
  dacai_last_update_ms = HAL_GetTick();
  dacai_display_started = 0U;
  dacai_force_graph_update = 1U;
  dacai_boot_visible = 1U;
  dacai_last_graph_update_ms = 0U;
  dacai_last_spectrum_axis_khz = 0U;
  dacai_last_spectrum_signature = 0U;
  dacai_last_button_control = 0U;
  dacai_last_button_ms = 0U;
  memset(dacai_wave_points, DACAI_WAVE_ZERO_VALUE, sizeof(dacai_wave_points));
  memset(dacai_spectrum_points, 0, sizeof(dacai_spectrum_points));
  Dacai_SendTextFloat(DACAI_PAGE_MAIN, DACAI_ID_VPP, 0.0f, 1U);
  Dacai_SendTextFloat(DACAI_PAGE_MAIN, DACAI_ID_RMS, 0.0f, 1U);
  Dacai_SendTextString(DACAI_PAGE_MAIN, DACAI_ID_MODE, "ua");
  Dacai_SendTextString(DACAI_PAGE_MAIN, DACAI_ID_STATUS, "WAIT");
  Dacai_SendTextString(DACAI_PAGE_MAIN, DACAI_ID_SAMPLE, "");
  Dacai_SendTextString(DACAI_PAGE_MAIN, DACAI_ID_PEAKS, "");
  Dacai_SendButtonValue(DACAI_PAGE_MAIN, DACAI_ID_START, 0U);
  Dacai_SendButtonValue(DACAI_PAGE_MAIN, DACAI_ID_ONE_CYCLE,
                        (graph_mode == GRAPH_MODE_WAVE_1T) ? 1U : 0U);
  Dacai_SendButtonValue(DACAI_PAGE_MAIN, DACAI_ID_THREE_CYCLE,
                        (graph_mode == GRAPH_MODE_WAVE_3T) ? 1U : 0U);
  Dacai_SendSpectrumTicks(500U);
  Dacai_SendGraphClear(DACAI_PAGE_MAIN, DACAI_ID_WAVEFORM, DACAI_GRAPH_CHANNEL);
  Dacai_SendGraphClear(DACAI_PAGE_MAIN, DACAI_ID_SPECTRUM, DACAI_GRAPH_CHANNEL);
  Dacai_SendScreenUpdateEnable(1U);
}

static void Dacai_ShowBoot(void)
{
  uint32_t now = HAL_GetTick();

  if (dacai_boot_visible != 0U)
  {
    return;
  }

  if (dacai_last_update_ms != 0U &&
      (now - dacai_last_update_ms) < DACAI_UPDATE_INTERVAL_MS)
  {
    return;
  }

  Dacai_ShowBootForced();
}

static void Dacai_ShowMeasurement(const DisplayMeasurement_t *measurement,
                                  const uint16_t *buf, uint32_t len, float mean_count)
{
  uint32_t now = HAL_GetTick();
  uint8_t cycles = (graph_mode == GRAPH_MODE_WAVE_3T) ? 3U : 1U;
  uint16_t spectrum_axis_khz;
  uint8_t spectrum_axis_changed;
  uint32_t spectrum_signature;
  uint8_t spectrum_signature_changed;
  uint8_t graph_due;
  char peaks_text[96];
  uint16_t peaks_len = 0U;
  uint8_t shown_count = 0U;

  if (measurement == NULL)
  {
    return;
  }
  if (dacai_display_started == 0U)
  {
    return;
  }
  if (dacai_current_page != DACAI_PAGE_MAIN)
  {
    return;
  }
  if (dacai_last_update_ms != 0U &&
      (now - dacai_last_update_ms) < DACAI_UPDATE_INTERVAL_MS)
  {
    return;
  }
  spectrum_axis_khz = Dacai_SelectSpectrumAxisKHz(measurement);
  spectrum_axis_changed = (spectrum_axis_khz != dacai_last_spectrum_axis_khz) ? 1U : 0U;
  spectrum_signature = Dacai_SpectrumSignature(measurement);
  spectrum_signature_changed = (spectrum_signature != dacai_last_spectrum_signature) ? 1U : 0U;
  graph_due = (dacai_force_graph_update != 0U || graph_mode != dacai_last_graph_mode ||
               spectrum_axis_changed != 0U ||
               spectrum_signature_changed != 0U ||
               (now - dacai_last_graph_update_ms) >= DACAI_GRAPH_UPDATE_INTERVAL_MS) ? 1U : 0U;
  if (Dacai_TxFreeBytes() < DACAI_TEXT_UPDATE_BYTES)
  {
    return;
  }

  dacai_boot_visible = 0U;

  Dacai_SendTextFloat(DACAI_PAGE_MAIN, DACAI_ID_VPP, measurement->vpp_rec_mv, 1U);
  Dacai_SendTextFloat(DACAI_PAGE_MAIN, DACAI_ID_RMS, measurement->rms_cmp_mv, 1U);
  Dacai_SendTextString(DACAI_PAGE_MAIN, DACAI_ID_MODE, "ua");
  Dacai_SendTextString(DACAI_PAGE_MAIN, DACAI_ID_STATUS, "OK");
  Dacai_SendTextString(DACAI_PAGE_MAIN, DACAI_ID_SAMPLE, "");

  peaks_text[0] = '\0';
  for (uint8_t i = 0U; i < measurement->component_count; i++)
  {
    if (shown_count >= 3U)
    {
      break;
    }
    float display_freq_khz = measurement->components[i].frequency_hz / 1000.0f;
    if (display_freq_khz <= 0.0f)
    {
      display_freq_khz = (measurement->f0_hz * (float)measurement->components[i].harmonic) / 1000.0f;
    }
    int written = snprintf(&peaks_text[peaks_len], sizeof(peaks_text) - peaks_len,
                           "%s%.1fkHz, %.1fmV",
                           (peaks_len == 0U) ? "" : "\r\n",
                           display_freq_khz,
                           measurement->components[i].amplitude_mv_peak);
    if (written <= 0)
    {
      break;
    }
    if ((uint32_t)written >= (sizeof(peaks_text) - peaks_len))
    {
      peaks_len = (uint16_t)(sizeof(peaks_text) - 1U);
      break;
    }
    peaks_len = (uint16_t)(peaks_len + (uint16_t)written);
    shown_count++;
  }
  Dacai_SendTextString(DACAI_PAGE_MAIN, DACAI_ID_PEAKS,
                       (peaks_len == 0U) ? "" : peaks_text);

  if (spectrum_axis_changed != 0U)
  {
    Dacai_SendSpectrumTicks(spectrum_axis_khz);
  }

  if (graph_due != 0U && Dacai_TxFreeBytes() >= DACAI_GRAPH_UPDATE_BYTES)
  {
    Dacai_PrepareWaveform(measurement, cycles, buf, len, mean_count);
    Dacai_PrepareSpectrum(measurement, spectrum_axis_khz);
    Dacai_SendGraphClear(DACAI_PAGE_MAIN, DACAI_ID_WAVEFORM, DACAI_GRAPH_CHANNEL);
    Dacai_SendGraphData(DACAI_PAGE_MAIN, DACAI_ID_WAVEFORM, DACAI_GRAPH_CHANNEL,
                        dacai_wave_points, DACAI_WAVE_POINTS);
    Dacai_SendGraphClear(DACAI_PAGE_MAIN, DACAI_ID_SPECTRUM, DACAI_GRAPH_CHANNEL);
    Dacai_SendGraphData(DACAI_PAGE_MAIN, DACAI_ID_SPECTRUM, DACAI_GRAPH_CHANNEL,
                        dacai_spectrum_points, DACAI_SPECTRUM_POINTS);
    dacai_last_graph_update_ms = now;
    dacai_last_graph_mode = graph_mode;
    dacai_last_spectrum_axis_khz = spectrum_axis_khz;
    dacai_last_spectrum_signature = spectrum_signature;
    dacai_force_graph_update = 0U;
  }

  dacai_last_update_ms = now;
}

static void Host_SendMeasurement(const DisplayMeasurement_t *measurement, float dc_mv, uint32_t status_flags)
{
#if HOST_BINARY_ENABLE
  HostPayloadWriter_t writer;
  uint32_t i;
  uint8_t periods = (graph_mode == GRAPH_MODE_WAVE_3T) ? 3U : 1U;
  uint32_t payload_crc;
  uint32_t header_offset = 0U;
  float waveform_span_us = 0.0f;
  float phase_ref = 0.0f;

  if (measurement->f0_hz > 1.0f)
  {
    waveform_span_us = ((float)periods * 1000000.0f) / measurement->f0_hz;
  }

  if (measurement->component_count > 0U)
  {
    phase_ref = measurement->components[0].phase_rad / (float)measurement->components[0].harmonic;
  }

  writer.data = &host_frame[24U];
  writer.length = 0U;

  Host_WriteFloat(&writer, (float)ADC_SAMPLE_RATE_HZ);
  Host_WriteFloat(&writer, measurement->f0_hz);
  Host_WriteFloat(&writer, measurement->vpp_rec_mv);
  Host_WriteFloat(&writer, measurement->rms_cmp_mv);
  Host_WriteFloat(&writer, dc_mv);
  Host_WriteFloat(&writer, DSP_MAX_FREQ_HZ);
  Host_WriteFloat(&writer, DSP_MAX_FREQ_HZ);
  Host_WriteFloat(&writer, waveform_span_us);

  Host_WriteU8(&writer, measurement->gain);
  Host_WriteU8(&writer, periods);
  Host_WriteU8(&writer, measurement->component_count);
  Host_WriteU8(&writer, 0U);
  Host_WriteU16(&writer, HOST_WAVEFORM_COUNT);
  Host_WriteU16(&writer, HOST_SPECTRUM_COUNT);
  Host_WriteU32(&writer, status_flags);

  for (i = 0U; i < DSP_MAX_COMPONENTS; i++)
  {
    if (i < measurement->component_count)
    {
      Host_WriteFloat(&writer, measurement->components[i].frequency_hz);
      Host_WriteFloat(&writer, measurement->components[i].amplitude_mv_peak);
      Host_WriteFloat(&writer, measurement->components[i].phase_rad * (180.0f / (float)M_PI));
    }
    else
    {
      Host_WriteFloat(&writer, 0.0f);
      Host_WriteFloat(&writer, 0.0f);
      Host_WriteFloat(&writer, 0.0f);
    }
  }

  for (i = 0U; i < HOST_WAVEFORM_COUNT; i++)
  {
    uint32_t c;
    float phase_cycles = ((float)i / (float)HOST_WAVEFORM_COUNT) * (float)periods;
    float value_mv = 0.0f;

    for (c = 0U; c < measurement->component_count; c++)
    {
      float stable_phase = measurement->components[c].phase_rad -
                           ((float)measurement->components[c].harmonic * phase_ref);
      value_mv += measurement->components[c].amplitude_mv_peak *
                  cosf((2.0f * (float)M_PI * (float)measurement->components[c].harmonic * phase_cycles) +
                       stable_phase);
    }

    Host_WriteI16(&writer, Host_MvToCentimvI16(value_mv));
  }

  for (i = 0U; i < HOST_SPECTRUM_COUNT; i++)
  {
    uint32_t c;
    float amp_mv = 0.0f;

    for (c = 0U; c < measurement->component_count; c++)
    {
      uint32_t index = (uint32_t)((measurement->components[c].frequency_hz *
                                  (float)HOST_SPECTRUM_COUNT / DSP_MAX_FREQ_HZ) + 0.5f);
      if (index >= HOST_SPECTRUM_COUNT)
      {
        index = HOST_SPECTRUM_COUNT - 1U;
      }
      if (index == i)
      {
        amp_mv = measurement->components[c].amplitude_mv_peak;
        break;
      }
    }

    Host_WriteU16(&writer, Host_MvToCentimvU16(amp_mv));
  }

  payload_crc = Host_Crc32(&host_frame[24U], HOST_PAYLOAD_SIZE);

  memcpy(&host_frame[header_offset], "G474", 4U);
  header_offset += 4U;
  host_frame[header_offset++] = HOST_PROTOCOL_VERSION;
  host_frame[header_offset++] = HOST_PACKET_MEASUREMENT;
  host_frame[header_offset++] = 0U;
  host_frame[header_offset++] = 0U;
  memcpy(&host_frame[header_offset], &host_sequence, 4U);
  header_offset += 4U;
  i = HOST_PAYLOAD_SIZE;
  memcpy(&host_frame[header_offset], &i, 4U);
  header_offset += 4U;
  i = HAL_GetTick();
  memcpy(&host_frame[header_offset], &i, 4U);
  header_offset += 4U;
  memcpy(&host_frame[header_offset], &payload_crc, 4U);

  (void)HAL_UART_Transmit(&huart1, host_frame, HOST_FRAME_SIZE, 500U);
  host_sequence++;
#else
  (void)measurement;
  (void)dc_mv;
  (void)status_flags;
#endif
}

static uint32_t Host_Crc32(const uint8_t *data, uint32_t length)
{
  uint32_t crc = 0xFFFFFFFFUL;
  uint32_t i;
  uint8_t bit;

  for (i = 0U; i < length; i++)
  {
    crc ^= data[i];
    for (bit = 0U; bit < 8U; bit++)
    {
      if ((crc & 1UL) != 0UL)
      {
        crc = (crc >> 1U) ^ 0xEDB88320UL;
      }
      else
      {
        crc >>= 1U;
      }
    }
  }

  return crc ^ 0xFFFFFFFFUL;
}

static void Host_WriteU8(HostPayloadWriter_t *writer, uint8_t value)
{
  writer->data[writer->length++] = value;
}

static void Host_WriteU16(HostPayloadWriter_t *writer, uint16_t value)
{
  memcpy(&writer->data[writer->length], &value, sizeof(value));
  writer->length += sizeof(value);
}

static void Host_WriteU32(HostPayloadWriter_t *writer, uint32_t value)
{
  memcpy(&writer->data[writer->length], &value, sizeof(value));
  writer->length += sizeof(value);
}

static void Host_WriteFloat(HostPayloadWriter_t *writer, float value)
{
  memcpy(&writer->data[writer->length], &value, sizeof(value));
  writer->length += sizeof(value);
}

static void Host_WriteI16(HostPayloadWriter_t *writer, int16_t value)
{
  memcpy(&writer->data[writer->length], &value, sizeof(value));
  writer->length += sizeof(value);
}

static int16_t Host_MvToCentimvI16(float mv)
{
  float scaled = mv * 100.0f;

  if (scaled > 32767.0f)
  {
    return 32767;
  }
  if (scaled < -32768.0f)
  {
    return -32768;
  }

  return (int16_t)((scaled >= 0.0f) ? (scaled + 0.5f) : (scaled - 0.5f));
}

static uint16_t Host_MvToCentimvU16(float mv)
{
  float scaled = mv * 100.0f;

  if (scaled <= 0.0f)
  {
    return 0U;
  }
  if (scaled > 65535.0f)
  {
    return 65535U;
  }

  return (uint16_t)(scaled + 0.5f);
}

static uint32_t FloatToU32(float value)
{
  if (value <= 0.0f)
  {
    return 0U;
  }
  return (uint32_t)(value + 0.5f);
}

static void Print_Fixed1(uint32_t value_x10, const char *unit)
{
  printf("%lu.%lu%s",
         (unsigned long)(value_x10 / 10U),
         (unsigned long)(value_x10 % 10U),
         unit);
}

static uint32_t isqrt_u64(uint64_t x)
{
  uint64_t op = x;
  uint64_t res = 0;
  uint64_t one = 1ULL << 62;

  while (one > op)
  {
    one >>= 2;
  }

  while (one != 0)
  {
    if (op >= res + one)
    {
      op -= res + one;
      res = (res >> 1) + one;
    }
    else
    {
      res >>= 1;
    }
    one >>= 2;
  }

  return (uint32_t)res;
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance == ADC1)
  {
    adc_done = 1;
  }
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













