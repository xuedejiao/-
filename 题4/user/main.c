/**
 ******************************************************************************
 * @file    main.c
 * @brief   题4：直流电机速度与方向控制演示。
 *
 * 默认硬件连接（适用于常见双输入 H 桥驱动模块）：
 *   PWM/ENA -> PA6（TIM3_CH1，1 kHz）
 *   IN1     -> PA4
 *   IN2     -> PA5
 *   GND     -> 与开发板共地
 *   电机电源 -> 独立电源，不能从 STM32 引脚直接供电
 *   串口    -> USART1，PA9/PA10，115200，8N1
 *
 * 程序上电后自动循环演示：
 *   停止 -> 正转 25% -> 50% -> 75% -> 100%
 *        -> 停止 -> 反转 25% -> 50% -> 75% -> 100% -> 循环
 * 每一步都会通过串口打印速度、方向和 PWM 比较值。
 * 当前没有电机时，串口仍能正常显示控制过程，PA6 也会输出对应 PWM。
 ******************************************************************************
 */

#include "motor.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_usart.h"

/* 一组速度演示步骤。 */
typedef struct
{
    int8_t speed_percent;       /* 正数正转、负数反转、0 停止 */
    uint16_t duration_ms;       /* 该速度保持的时间 */
} MotorDemoStep_t;

/* 正反转各四档速度，中间插入停止，形成完整循环。 */
static const MotorDemoStep_t s_demo_steps[] =
{
    {   0, 1000U},
    {  25, 2000U},
    {  50, 2000U},
    {  75, 2000U},
    { 100, 2000U},
    {   0, 1000U},
    { -25, 2000U},
    { -50, 2000U},
    { -75, 2000U},
    {-100, 2000U}
};

/* 1 毫秒系统节拍计数，由 SysTick 中断累加。 */
static volatile uint32_t s_tick_ms = 0U;

/* 当前演示到第几步。 */
static uint8_t s_demo_index = 0U;
static uint32_t s_last_change_ms = 0U;

/* 1 毫秒 SysTick 中断服务函数。 */
void SysTick_Handler(void)
{
    s_tick_ms++;
}

/* 配置 SysTick 每 1 毫秒产生一次中断。 */
static void systick_init(void)
{
    if (SysTick_Config(SystemCoreClock / 1000U) != 0U)
    {
        while (1)
        {
        }
    }
}

/* 初始化 USART1 为 115200、8 位数据、无校验、1 位停止位。 */
static void usart1_init(void)
{
    GPIO_InitTypeDef gpio_init;
    USART_InitTypeDef usart_init;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

    /* PA9 作为 USART1_TX，使用复用推挽输出。 */
    GPIO_StructInit(&gpio_init);
    gpio_init.GPIO_Pin = GPIO_Pin_9;
    gpio_init.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio_init.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio_init);

    /* PA10 作为 USART1_RX，使用浮空输入。 */
    gpio_init.GPIO_Pin = GPIO_Pin_10;
    gpio_init.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &gpio_init);

    USART_StructInit(&usart_init);
    usart_init.USART_BaudRate = 115200U;
    usart_init.USART_WordLength = USART_WordLength_8b;
    usart_init.USART_StopBits = USART_StopBits_1;
    usart_init.USART_Parity = USART_Parity_No;
    usart_init.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart_init.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &usart_init);
    USART_Cmd(USART1, ENABLE);
}

/* 通过串口发送一个字符。 */
static void serial_send_char(char ch)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET)
    {
    }
    USART_SendData(USART1, (uint16_t)(uint8_t)ch);
}

/* 通过串口发送字符串。 */
static void serial_send_string(const char *text)
{
    while (*text != '\0')
    {
        serial_send_char(*text);
        text++;
    }
}

/* 通过串口发送无符号十进制整数。 */
static void serial_send_uint32(uint32_t value)
{
    char digits[10];
    uint8_t count = 0U;

    if (value == 0U)
    {
        serial_send_char('0');
        return;
    }

    while (value > 0U)
    {
        digits[count] = (char)('0' + (value % 10U));
        value /= 10U;
        count++;
    }

    while (count > 0U)
    {
        count--;
        serial_send_char(digits[count]);
    }
}

/* 通过串口发送带正负号的有符号整数。 */
static void serial_send_int32(int32_t value)
{
    if (value < 0)
    {
        serial_send_char('-');
        value = -value;
    }
    else
    {
        serial_send_char('+');
    }

    serial_send_uint32((uint32_t)value);
}

/* 应用一个演示步骤，并打印当前电机控制状态。 */
static void demo_apply_step(uint8_t index)
{
    int16_t speed;
    const char *direction_text;

    speed = (int16_t)s_demo_steps[index].speed_percent;
    motor_set_speed(speed);

    if (speed > 0)
    {
        direction_text = "FORWARD";
    }
    else if (speed < 0)
    {
        direction_text = "REVERSE";
    }
    else
    {
        direction_text = "STOP";
    }

    serial_send_string("\r\n[DEMO] step=");
    serial_send_uint32((uint32_t)index + 1U);
    serial_send_string("/");
    serial_send_uint32((uint32_t)(sizeof(s_demo_steps) / sizeof(s_demo_steps[0])));
    serial_send_string(" direction=");
    serial_send_string(direction_text);
    serial_send_string(" speed=");
    serial_send_int32((int32_t)speed);
    serial_send_string("% pwm=");
    serial_send_uint32((uint32_t)motor_get_compare());
    serial_send_string("/1000 (1 kHz)\r\n");
}

/* 每隔设定的时间切换到下一步，循环演示不同速度和方向。 */
static void demo_update(void)
{
    uint32_t now;
    uint8_t step_count;

    now = s_tick_ms;
    if ((now - s_last_change_ms) <
        (uint32_t)s_demo_steps[s_demo_index].duration_ms)
    {
        return;
    }

    s_last_change_ms = now;
    step_count = (uint8_t)(sizeof(s_demo_steps) / sizeof(s_demo_steps[0]));
    s_demo_index++;
    if (s_demo_index >= step_count)
    {
        s_demo_index = 0U;
    }

    demo_apply_step(s_demo_index);
}

int main(void)
{
    /* 先初始化电机控制引脚，保证上电默认停止。 */
    motor_init();
    usart1_init();
    systick_init();

    serial_send_string("\r\n[BOOT] Task4 DC motor speed control ready\r\n");
    serial_send_string("[CONFIG] PWM=PA6/TIM3_CH1 1kHz IN1=PA4 IN2=PA5 USART1=115200 8N1\r\n");
    serial_send_string("[INFO] Open-loop PWM speed control; no encoder feedback\r\n");

    s_demo_index = 0U;
    s_last_change_ms = s_tick_ms;
    demo_apply_step(s_demo_index);

    while (1)
    {
        demo_update();
    }
}
