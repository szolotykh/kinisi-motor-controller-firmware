#pragma once

#include "stm32f4xx_hal.h"

// STM32F405 timer inputs run at twice PCLK when the APB prescaler divides HCLK.
static inline uint32_t hw_timer_input_clock_hz(const TIM_TypeDef *timer)
{
    RCC_ClkInitTypeDef clocks = {0};
    uint32_t latency;
    HAL_RCC_GetClockConfig(&clocks, &latency);

    if (timer == TIM1 || timer == TIM8 || timer == TIM9 || timer == TIM10 || timer == TIM11) {
        uint32_t pclk = HAL_RCC_GetPCLK2Freq();
        return clocks.APB2CLKDivider == RCC_HCLK_DIV1 ? pclk : pclk * 2U;
    }
    if (timer == TIM2 || timer == TIM3 || timer == TIM4 || timer == TIM5 || timer == TIM6 ||
        timer == TIM7 || timer == TIM12 || timer == TIM13 || timer == TIM14) {
        uint32_t pclk = HAL_RCC_GetPCLK1Freq();
        return clocks.APB1CLKDivider == RCC_HCLK_DIV1 ? pclk : pclk * 2U;
    }
    return 0U;
}
