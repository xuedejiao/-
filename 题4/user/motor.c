/**
 ******************************************************************************
 * @file    motor.c
 * @brief   使用 PA6（TIM3_CH1）输出 PWM，并用 PA4、PA5 控制电机方向。
 *
 * PWM 参数：
 *   系统时钟 72 MHz，TIM3 预分频 72 后得到 1 MHz 计数频率；
 *   周期设置为 1000 个计数，因此 PWM 频率为 1 kHz，
 *   比较值 0~1000 分别对应占空比 0%~100%。
 *
 * 方向真值表（适用于常见 TB6612FNG、L298N 双输入驱动）：
 *   IN1=1，IN2=0 -> 正转
 *   IN1=0，IN2=1 -> 反转
 *   IN1=0，IN2=0 -> 停止（惯性滑行）
 ******************************************************************************
 */

#include "motor.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_tim.h"

/* TIM3 计数频率：72 MHz / 72 = 1 MHz。 */
#define MOTOR_TIMER_PRESCALER       72U

/* 计数 1000 次为一个周期，因此 PWM 频率为 1 kHz。 */
#define MOTOR_TIMER_PERIOD          1000U

/* 方向控制引脚：PA4 为 IN1，PA5 为 IN2。 */
#define MOTOR_IN1_PORT              GPIOA
#define MOTOR_IN1_PIN               GPIO_Pin_4
#define MOTOR_IN2_PORT              GPIOA
#define MOTOR_IN2_PIN               GPIO_Pin_5

/* 保存最近一次设置的速度百分比和 PWM 比较值。 */
static int16_t s_current_speed = 0;
static uint16_t s_current_compare = 0U;

/* 设置方向引脚。 */
static void motor_set_direction(uint8_t forward)
{
    if (forward != 0U)
    {
        GPIO_SetBits(MOTOR_IN1_PORT, MOTOR_IN1_PIN);
        GPIO_ResetBits(MOTOR_IN2_PORT, MOTOR_IN2_PIN);
    }
    else
    {
        GPIO_ResetBits(MOTOR_IN1_PORT, MOTOR_IN1_PIN);
        GPIO_SetBits(MOTOR_IN2_PORT, MOTOR_IN2_PIN);
    }
}

/* 让两个方向引脚都为低电平，电机停止。 */
static void motor_set_coast(void)
{
    GPIO_ResetBits(MOTOR_IN1_PORT, MOTOR_IN1_PIN);
    GPIO_ResetBits(MOTOR_IN2_PORT, MOTOR_IN2_PIN);
}

/* 初始化 PA6 的 TIM3_CH1 PWM 输出和 PA4、PA5 方向输出。 */
void motor_init(void)
{
    GPIO_InitTypeDef gpio_init;
    TIM_TimeBaseInitTypeDef time_base;
    TIM_OCInitTypeDef output_compare;

    /* TIM3 在 APB1 总线上，电机控制引脚都在 GPIOA 上。 */
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    /* PA4、PA5 配置为普通推挽输出，用来控制 H 桥方向。 */
    GPIO_StructInit(&gpio_init);
    gpio_init.GPIO_Pin = MOTOR_IN1_PIN | MOTOR_IN2_PIN;
    gpio_init.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio_init.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio_init);
    motor_set_coast();

    /* PA6 配置为复用推挽输出，由 TIM3_CH1 输出 PWM。 */
    gpio_init.GPIO_Pin = GPIO_Pin_6;
    gpio_init.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &gpio_init);

    /* TIM3 每 1 微秒计一次数，计数 1000 次为一个 1 kHz 周期。 */
    TIM_TimeBaseStructInit(&time_base);
    time_base.TIM_Prescaler = MOTOR_TIMER_PRESCALER - 1U;
    time_base.TIM_Period = MOTOR_TIMER_PERIOD - 1U;
    time_base.TIM_ClockDivision = TIM_CKD_DIV1;
    time_base.TIM_CounterMode = TIM_CounterMode_Up;
    time_base.TIM_RepetitionCounter = 0U;
    TIM_TimeBaseInit(TIM3, &time_base);

    /* 通道 1 使用 PWM1 模式，初始比较值为 0，占空比为 0%。 */
    TIM_OCStructInit(&output_compare);
    output_compare.TIM_OCMode = TIM_OCMode_PWM1;
    output_compare.TIM_OCPolarity = TIM_OCPolarity_High;
    output_compare.TIM_OutputState = TIM_OutputState_Enable;
    output_compare.TIM_Pulse = 0U;
    TIM_OC1Init(TIM3, &output_compare);

    /* 开启预装载，修改占空比时等下一个周期生效。 */
    TIM_OC1PreloadConfig(TIM3, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM3, ENABLE);
    TIM_Cmd(TIM3, ENABLE);

    motor_set_speed(0);
}

/* 设置电机速度：正数正转，负数反转，0 停止。 */
void motor_set_speed(int16_t speed_percent)
{
    uint16_t compare_value;
    int16_t magnitude;

    if (speed_percent > 100)
    {
        speed_percent = 100;
    }
    else if (speed_percent < -100)
    {
        speed_percent = -100;
    }

    /* 先关掉 PWM，再切换方向，避免换向瞬间出现大占空比反向冲击。 */
    TIM_SetCompare1(TIM3, 0U);

    if (speed_percent > 0)
    {
        magnitude = speed_percent;
        compare_value = (uint16_t)((uint16_t)magnitude * MOTOR_TIMER_PERIOD / 100U);
        motor_set_direction(1U);
        TIM_SetCompare1(TIM3, compare_value);
    }
    else if (speed_percent < 0)
    {
        magnitude = (int16_t)(-speed_percent);
        compare_value = (uint16_t)((uint16_t)magnitude * MOTOR_TIMER_PERIOD / 100U);
        motor_set_direction(0U);
        TIM_SetCompare1(TIM3, compare_value);
    }
    else
    {
        compare_value = 0U;
        motor_set_coast();
        TIM_SetCompare1(TIM3, 0U);
    }

    s_current_speed = speed_percent;
    s_current_compare = compare_value;
}

/* 返回最近一次设置的速度百分比。 */
int16_t motor_get_speed(void)
{
    return s_current_speed;
}

/* 返回当前 PWM 比较值。 */
uint16_t motor_get_compare(void)
{
    return s_current_compare;
}
