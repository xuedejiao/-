/**
 ******************************************************************************
 * @file    servo.c
 * @brief   使用 PA0（TIM2_CH1）输出 50 Hz PWM 控制 SG90 180 度位置舵机。
 *
 * 控制原理：
 *   系统时钟为 72 MHz，TIM2 预分频 72 后得到 1 MHz 计数频率。
 *   一个计数代表 1 微秒，计数周期设为 20000，因此 PWM 周期为 20 毫秒，
 *   对应舵机常用的 50 Hz 控制信号。
 *
 *   180 度舵机没有持续旋转速度档位：
 *     500 微秒左右  -> 0 度
 *     1500 微秒左右 -> 90 度
 *     2500 微秒左右 -> 180 度
 *   改变脉宽就是改变目标角度，舵机到位后会保持该角度。
 ******************************************************************************
 */

#include "servo.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_tim.h"

/* TIM2 计数频率：72 MHz / 72 = 1 MHz。 */
#define SERVO_TIMER_PRESCALER       72U

/* 周期计数 20000 次：20000 微秒 = 20 毫秒，即 50 Hz。 */
#define SERVO_TIMER_PERIOD          20000U

/* 90 度中位对应的脉宽，单位为微秒。 */
#define SERVO_CENTER_PULSE_US       1500U

/* 保存最近一次设置的目标角度。 */
static uint8_t s_current_angle = SERVO_CENTER_ANGLE;

/* 初始化 PA0 的 TIM2_CH1 PWM 输出。 */
void servo_init(void)
{
    GPIO_InitTypeDef gpio_init;
    TIM_TimeBaseInitTypeDef time_base;
    TIM_OCInitTypeDef output_compare;

    /* TIM2 在 APB1 总线上，PA0 在 GPIOA 上，先打开对应时钟。 */
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    /* PA0 配置为复用推挽输出，由 TIM2_CH1 直接产生 PWM。 */
    GPIO_StructInit(&gpio_init);
    gpio_init.GPIO_Pin = GPIO_Pin_0;
    gpio_init.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio_init.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio_init);

    /* TIM2 使用内部时钟，向上计数，每 1 微秒计一次数。 */
    TIM_TimeBaseStructInit(&time_base);
    time_base.TIM_Prescaler = SERVO_TIMER_PRESCALER - 1U;
    time_base.TIM_Period = SERVO_TIMER_PERIOD - 1U;
    time_base.TIM_ClockDivision = TIM_CKD_DIV1;
    time_base.TIM_CounterMode = TIM_CounterMode_Up;
    time_base.TIM_RepetitionCounter = 0U;
    TIM_TimeBaseInit(TIM2, &time_base);

    /* 通道 1 配置为 PWM1 模式，上电先输出 90 度中位信号。 */
    TIM_OCStructInit(&output_compare);
    output_compare.TIM_OCMode = TIM_OCMode_PWM1;
    output_compare.TIM_OCPolarity = TIM_OCPolarity_High;
    output_compare.TIM_OutputState = TIM_OutputState_Enable;
    output_compare.TIM_Pulse = SERVO_CENTER_PULSE_US;
    TIM_OC1Init(TIM2, &output_compare);

    /* 开启比较值和周期预装载，避免修改参数时产生异常脉冲。 */
    TIM_OC1PreloadConfig(TIM2, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM2, ENABLE);

    /* 启动定时器，并让舵机上电后先回到中位。 */
    TIM_Cmd(TIM2, ENABLE);
    servo_set_angle(SERVO_CENTER_ANGLE);
}

/* 直接设置 PWM 高电平脉宽。 */
void servo_set_pulse_us(uint16_t pulse_us)
{
    if (pulse_us < SERVO_MIN_PULSE_US)
    {
        pulse_us = SERVO_MIN_PULSE_US;
    }
    if (pulse_us > SERVO_MAX_PULSE_US)
    {
        pulse_us = SERVO_MAX_PULSE_US;
    }

    TIM_SetCompare1(TIM2, pulse_us);
}

/* 把 0~180 度目标角度换算成 PWM 脉宽。 */
void servo_set_angle(uint8_t angle_degree)
{
    int32_t pulse_us;

    if (angle_degree < SERVO_MIN_ANGLE)
    {
        angle_degree = SERVO_MIN_ANGLE;
    }
    if (angle_degree > SERVO_MAX_ANGLE)
    {
        angle_degree = SERVO_MAX_ANGLE;
    }

    /*
     * 0 度对应 500 微秒，180 度对应 2500 微秒；
     * 每增加 1 度，脉宽增加约 11.11 微秒。
     */
    pulse_us = (int32_t)SERVO_MIN_PULSE_US
             + ((int32_t)angle_degree
                * ((int32_t)SERVO_MAX_PULSE_US - (int32_t)SERVO_MIN_PULSE_US))
               / (int32_t)SERVO_MAX_ANGLE;

    servo_set_pulse_us((uint16_t)pulse_us);
    s_current_angle = angle_degree;
}

/* 返回最近一次设置的目标角度。 */
uint8_t servo_get_angle(void)
{
    return s_current_angle;
}
