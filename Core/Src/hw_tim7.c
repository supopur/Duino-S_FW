// Shared lazy-initialized TIM7 (1 MHz / 1 us) hardware timer dispatcher.

#include "hw_tim7.h"
#include "ch455g.h"
#include "us_clock.h"

static bool                    g_tim7_initialized = false;
static bool                    g_dwt_initialized = false;
static volatile HwTim7StepFn_t g_tim7_stepFn = NULL;
static UsClock_t               g_us_clock;

void HW_DWT_EnsureInit(void)
{
    if (g_dwt_initialized) {
        return;
    }
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    UsClock_Init(&g_us_clock, DWT->CYCCNT, HAL_GetTick());
    g_dwt_initialized = true;
}

uint32_t HW_DWT_Micros(void)
{
    if (!g_dwt_initialized) {
        HW_DWT_EnsureInit();
    }
    uint32_t mhz = SystemCoreClock / 1000000U;
    if (mhz == 0U) { mhz = 168U; }
    // Short critical section: tasks and ISRs share the accumulator.
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint32_t us = UsClock_Advance(&g_us_clock, DWT->CYCCNT, HAL_GetTick(), mhz);
    __set_PRIMASK(primask);
    return us;
}

void HW_DWT_DelayUs(uint32_t us)
{
    if (!g_dwt_initialized) {
        HW_DWT_EnsureInit();
    }
    uint32_t mhz = SystemCoreClock / 1000000U;
    if (mhz == 0U) { mhz = 168U; }
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * mhz;
    while ((DWT->CYCCNT - start) < ticks) {
        __NOP();
    }
}

void HW_TIM7_EnsureInit(void)
{
    if (g_tim7_initialized) {
        return;
    }
    __HAL_RCC_TIM7_CLK_ENABLE();

    uint32_t apb1TimClk = 2U * HAL_RCC_GetPCLK1Freq();
    uint32_t psc = (apb1TimClk / 1000000U);
    if (psc > 0U) { psc -= 1U; }

    TIM7->CR1  = TIM_CR1_OPM | TIM_CR1_URS;
    TIM7->PSC  = (uint16_t)psc; // Dynamic 1 MHz (1 us) in both 168 MHz USB and 150 MHz ETH modes
    TIM7->ARR  = 10U;
    TIM7->EGR  = TIM_EGR_UG;
    TIM7->SR   = 0U;
    TIM7->DIER = TIM_DIER_UIE;

    HAL_NVIC_SetPriority(TIM7_IRQn, 1U, 0U);
    HAL_NVIC_EnableIRQ(TIM7_IRQn);

    g_tim7_initialized = true;
}

void HW_TIM7_DeInit(void)
{
    if (!g_tim7_initialized) {
        return;
    }
    TIM7->CR1  &= ~TIM_CR1_CEN;
    TIM7->DIER &= ~TIM_DIER_UIE;
    TIM7->SR    = 0U;
    HAL_NVIC_DisableIRQ(TIM7_IRQn);
    __HAL_RCC_TIM7_CLK_DISABLE();
    g_tim7_stepFn      = NULL;
    g_tim7_initialized = false;
}

void HW_TIM7_ScheduleUs(uint32_t delayUs, HwTim7StepFn_t fn)
{
    if (!g_tim7_initialized) {
        HW_TIM7_EnsureInit();
    }
    if (delayUs < 2U) {
        delayUs = 2U;
    } else if (delayUs > 65535U) {
        delayUs = 65535U;
    }
    TIM7->CR1 &= ~TIM_CR1_CEN;
    g_tim7_stepFn = fn;
    TIM7->CNT  = 0U;
    TIM7->ARR  = (uint16_t)(delayUs - 1U);
    TIM7->EGR  = TIM_EGR_UG;
    TIM7->SR   = 0U;
    TIM7->CR1 |= TIM_CR1_CEN;
}

void HW_TIM7_Cancel(void)
{
    if (g_tim7_initialized) {
        TIM7->CR1 &= ~TIM_CR1_CEN;
        TIM7->SR   = 0U;
    }
    g_tim7_stepFn = NULL;
}

bool HW_TIM7_IsBusy(void)
{
    return g_tim7_stepFn != NULL;
}

void HW_TIM7_OnIrq(void)
{
    if ((TIM7->SR & TIM_SR_UIF) == 0U) {
        return;
    }
    TIM7->SR = 0U;
    HwTim7StepFn_t fn = g_tim7_stepFn;
    if (fn == NULL) {
        return;
    }
    uint32_t nextUs = fn();
    if (nextUs > 0U) {
        if (nextUs < 2U) {
            nextUs = 2U;
        } else if (nextUs > 65535U) {
            nextUs = 65535U;
        }
        TIM7->CNT  = 0U;
        TIM7->ARR  = (uint16_t)(nextUs - 1U);
        TIM7->EGR  = TIM_EGR_UG;
        TIM7->SR   = 0U;
        TIM7->CR1 |= TIM_CR1_CEN;
    } else {
        g_tim7_stepFn = NULL;
        // TIM7 is free again: send display frames queued while a DS18B20 transaction ran.
        CH455G_PumpQueue();
    }
}
