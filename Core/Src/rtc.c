/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    rtc.c
  * @brief   This file provides code for the configuration
  *          of the RTC instances.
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
#include "rtc.h"

/* USER CODE BEGIN 0 */
#define RTC_INIT_BKP_MAGIC 0x32F2U

/**
 * Measure the internal LSI RC oscillator against the 25 MHz HSE crystal using
 * STM32F407's internal TIM5_CH4 -> LSI capture route. Returns measured LSI Hz
 * (or 32000 Hz fallback on timeout).
 */
static uint32_t rtc_measure_lsi_hz(void)
{
  RCC_ClkInitTypeDef clk = {0};
  uint32_t lat = 0U;
  HAL_RCC_GetClockConfig(&clk, &lat);
  uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
  uint32_t tim5Clk = (clk.APB1CLKDivider == RCC_HCLK_DIV1) ? pclk1 : (2U * pclk1);

  __HAL_RCC_TIM5_CLK_ENABLE();
  TIM5->CR1   = 0U;
  TIM5->PSC   = 0U;
  TIM5->ARR   = 0xFFFFFFFFU;
  TIM5->OR    = TIM_TIM5_LSI; /* Route internal LSI to TIM5_CH4 */
  /* CC4S = 01 (TI4 input), IC4PSC = 11 (/8 prescaler -> 1 capture every 8 LSI cycles) */
  TIM5->CCMR2 = TIM_CCMR2_CC4S_0 | (3U << TIM_CCMR2_IC4PSC_Pos);
  TIM5->CCER  = TIM_CCER_CC4E;
  TIM5->EGR   = TIM_EGR_UG;
  TIM5->SR    = 0U;
  TIM5->CR1   = TIM_CR1_CEN;

  uint32_t caps[6];
  uint32_t got = 0U;
  uint32_t timeout = 2000000U;
  while (got < 6U && timeout-- > 0U) {
    if ((TIM5->SR & TIM_SR_CC4IF) != 0U) {
      caps[got++] = TIM5->CCR4;
    }
  }

  TIM5->CR1 = 0U;
  TIM5->CCER = 0U;
  TIM5->OR = 0U;

  if (got == 6U) {
    /* Average across 4 intervals = 32 LSI cycles (~1 ms) */
    uint32_t diff = caps[5] - caps[1];
    if (diff > 1000U) {
      uint32_t lsiHz = (uint32_t)(((uint64_t)tim5Clk * 32ULL + (uint64_t)(diff / 2U)) / (uint64_t)diff);
      if (lsiHz >= 15000U && lsiHz <= 50000U) {
        return lsiHz;
      }
    }
  }
  return 32000U;
}
/* USER CODE END 0 */

RTC_HandleTypeDef hrtc;

/* RTC init function */
void MX_RTC_Init(void)
{
  RTC_TimeTypeDef sTime = {0};
  RTC_DateTypeDef sDate = {0};

  uint32_t lsiHz = rtc_measure_lsi_hz();
  uint32_t asynchDiv = 128U;
  uint32_t synchDiv = (lsiHz + (asynchDiv / 2U)) / asynchDiv;
  if (synchDiv < 100U)  { synchDiv = 100U; }
  if (synchDiv > 32767U) { synchDiv = 32767U; }

  /** Initialize RTC Only (updates PRER without resetting Time/Date registers) */
  hrtc.Instance = RTC;
  hrtc.Init.HourFormat = RTC_HOURFORMAT_24;
  hrtc.Init.AsynchPrediv = asynchDiv - 1U;
  hrtc.Init.SynchPrediv = synchDiv - 1U;
  hrtc.Init.OutPut = RTC_OUTPUT_DISABLE;
  hrtc.Init.OutPutPolarity = RTC_OUTPUT_POLARITY_HIGH;
  hrtc.Init.OutPutType = RTC_OUTPUT_TYPE_OPENDRAIN;
  if (HAL_RTC_Init(&hrtc) != HAL_OK)
  {
    Error_Handler();
  }

  /* Apply STM32F4 smooth calibration (0.9537 ppm steps) to cancel residual prescaler rounding */
  int64_t targetHz = (int64_t)asynchDiv * (int64_t)synchDiv;
  int64_t errHz = (int64_t)lsiHz - targetHz;
  /* Positive errHz means LSI is faster than target -> mask pulses (CALM). Negative -> insert pulses (CALP). */
  int64_t calSteps = (errHz * 1048576LL) / targetHz;
  if (calSteps > 0) {
    if (calSteps > 511) { calSteps = 511; }
    HAL_RTCEx_SetSmoothCalib(&hrtc, RTC_SMOOTHCALIB_PERIOD_32SEC, RTC_SMOOTHCALIB_PLUSPULSES_RESET, (uint32_t)calSteps);
  } else if (calSteps < 0) {
    int64_t calm = 512 + calSteps;
    if (calm < 0)   { calm = 0; }
    if (calm > 511) { calm = 511; }
    HAL_RTCEx_SetSmoothCalib(&hrtc, RTC_SMOOTHCALIB_PERIOD_32SEC, RTC_SMOOTHCALIB_PLUSPULSES_SET, (uint32_t)calm);
  } else {
    HAL_RTCEx_SetSmoothCalib(&hrtc, RTC_SMOOTHCALIB_PERIOD_32SEC, RTC_SMOOTHCALIB_PLUSPULSES_RESET, 0U);
  }

  /* USER CODE BEGIN Check_RTC_BKUP */
  HAL_PWR_EnableBkUpAccess();
  if (HAL_RTCEx_BKUPRead(&hrtc, RTC_BKP_DR1) == RTC_INIT_BKP_MAGIC) {
    HAL_RTC_WaitForSynchro(&hrtc);
    return;
  }
  /* USER CODE END Check_RTC_BKUP */

  /** Initialize RTC and set the Time and Date
  */
  sTime.Hours = 0x0;
  sTime.Minutes = 0x0;
  sTime.Seconds = 0x0;
  sTime.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
  sTime.StoreOperation = RTC_STOREOPERATION_RESET;
  if (HAL_RTC_SetTime(&hrtc, &sTime, RTC_FORMAT_BCD) != HAL_OK)
  {
    Error_Handler();
  }
  sDate.WeekDay = RTC_WEEKDAY_MONDAY;
  sDate.Month = RTC_MONTH_JANUARY;
  sDate.Date = 0x1;
  sDate.Year = 0x0;

  if (HAL_RTC_SetDate(&hrtc, &sDate, RTC_FORMAT_BCD) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN RTC_Init 2 */
  HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR1, RTC_INIT_BKP_MAGIC);
  /* USER CODE END RTC_Init 2 */

}

void HAL_RTC_MspInit(RTC_HandleTypeDef* rtcHandle)
{

  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};
  if(rtcHandle->Instance==RTC)
  {
  /* USER CODE BEGIN RTC_MspInit 0 */

  /* USER CODE END RTC_MspInit 0 */

  /** Initializes the peripherals clock
  */
    PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_RTC;
    PeriphClkInitStruct.RTCClockSelection = RCC_RTCCLKSOURCE_LSI;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
    {
      Error_Handler();
    }

    /* RTC clock enable */
    __HAL_RCC_RTC_ENABLE();
  /* USER CODE BEGIN RTC_MspInit 1 */

  /* USER CODE END RTC_MspInit 1 */
  }
}

void HAL_RTC_MspDeInit(RTC_HandleTypeDef* rtcHandle)
{

  if(rtcHandle->Instance==RTC)
  {
  /* USER CODE BEGIN RTC_MspDeInit 0 */

  /* USER CODE END RTC_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_RTC_DISABLE();
  /* USER CODE BEGIN RTC_MspDeInit 1 */

  /* USER CODE END RTC_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

