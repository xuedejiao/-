/**
 ******************************************************************************
 * @file    stm32f10x_conf.h
 * @brief   标准外设库配置文件。
 *
 * 本工程只使用 GPIO、RCC、TIM、USART 和 NVIC 五个部分，
 * 因此这里只包含实际用到的驱动头文件。
 ******************************************************************************
 */

#ifndef __STM32F10x_CONF_H
#define __STM32F10x_CONF_H

#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_tim.h"
#include "stm32f10x_usart.h"
#include "misc.h"

/* 当前不启用参数检查，断言统一展开为空操作。 */
#define assert_param(expr) ((void)0)

#endif /* __STM32F10x_CONF_H */