/**
 ******************************************************************************
 * @file    remote.c
 * @brief   使用 PB9 + TIM4_CH4 输入捕获解包红外遥控数据。
 *
 * 解码思路：
 *   1. TIM4 按 1 MHz 计数，因此计数器每增加 1 就代表 1 微秒。
 *   2. 上升沿到来时把计数器清零，并改成捕获下降沿。
 *   3. 下降沿到来时读取 CCR4，得到刚才高电平持续的微秒数。
 *   4. 4.5 ms 左右的高电平是引导码；随后 32 个脉冲中，
 *      约 560 us 表示 0，约 1680 us 表示 1。
 *   5. 收满 32 位后，对地址码、命令码及其反码做校验。
 ******************************************************************************
 */

#include "remote.h"
#include "misc.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_tim.h"

/* 定时器计数频率：72 MHz / 72 = 1 MHz，即 1 us 计一次数。 */
#define REMOTE_TIMER_PRESCALER          72U
#define REMOTE_TIMER_PERIOD_US          10000U

/* 正点原子遥控器的典型脉宽及允许误差范围，单位为微秒。 */
#define REMOTE_GUIDE_MIN_US             4200U
#define REMOTE_GUIDE_MAX_US             4700U
#define REMOTE_ZERO_MIN_US              300U
#define REMOTE_ZERO_MAX_US              800U
#define REMOTE_ONE_MIN_US               1400U
#define REMOTE_ONE_MAX_US               1800U

/* 以下变量会被定时器中断和主循环共同访问，所以必须加 volatile。 */
static volatile uint8_t  s_synced;          /* 是否已经收到引导码 */
static volatile uint8_t  s_have_rising;     /* 是否已经捕获到本次上升沿 */
static volatile uint8_t  s_bit_count;       /* 当前帧已经收到的位数 */
static volatile uint32_t s_shift_data;      /* 正在拼接的 32 位数据 */
static volatile uint8_t  s_frame_ready;     /* 是否有一帧等待主循环读取 */
static volatile uint32_t s_pending_raw;     /* 等待主循环读取的原始数据 */

/* 初始化红外接收引脚、定时器输入捕获和中断。 */
void remote_init(void)
{
    GPIO_InitTypeDef gpio_init;
    TIM_TimeBaseInitTypeDef time_base;
    TIM_ICInitTypeDef input_capture;
    NVIC_InitTypeDef nvic_init;

    /* PB9 和 TIM4 分别挂在 APB2、APB1 总线上，先打开时钟。 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);

    /* 接收头空闲时为高电平，因此配置成上拉输入。 */
    GPIO_StructInit(&gpio_init);
    gpio_init.GPIO_Pin = REMOTE_IN_GPIO_PIN;
    gpio_init.GPIO_Mode = GPIO_Mode_IPU;
    gpio_init.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(REMOTE_IN_GPIO_PORT, &gpio_init);

    /* TIM4 时基：计数频率 1 MHz，溢出周期约 10 ms。 */
    TIM_TimeBaseStructInit(&time_base);
    time_base.TIM_Period = REMOTE_TIMER_PERIOD_US;
    time_base.TIM_Prescaler = REMOTE_TIMER_PRESCALER - 1U;
    time_base.TIM_ClockDivision = TIM_CKD_DIV1;
    time_base.TIM_CounterMode = TIM_CounterMode_Up;
    time_base.TIM_RepetitionCounter = 0U;
    TIM_TimeBaseInit(TIM4, &time_base);

    /* CH4 直接连接到 PB9，不分频，初始先等待上升沿。 */
    TIM_ICStructInit(&input_capture);
    input_capture.TIM_Channel = TIM_Channel_4;
    input_capture.TIM_ICPolarity = TIM_ICPolarity_Rising;
    input_capture.TIM_ICSelection = TIM_ICSelection_DirectTI;
    input_capture.TIM_ICPrescaler = TIM_ICPSC_DIV1;
    input_capture.TIM_ICFilter = 0U;
    TIM_ICInit(TIM4, &input_capture);

    /* 清掉初始化时可能产生的标志，再允许更新中断和捕获中断。 */
    TIM_ClearFlag(TIM4, TIM_FLAG_Update | TIM_FLAG_CC4);
    TIM_ITConfig(TIM4, TIM_IT_Update | TIM_IT_CC4, ENABLE);

    /* TIM4 使用 1 号抢占优先级、2 号子优先级。 */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    nvic_init.NVIC_IRQChannel = TIM4_IRQn;
    nvic_init.NVIC_IRQChannelPreemptionPriority = 1U;
    nvic_init.NVIC_IRQChannelSubPriority = 2U;
    nvic_init.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic_init);

    TIM_Cmd(TIM4, ENABLE);
}

/* TIM4 中断：处理 10 ms 溢出超时以及每一次捕获边沿。 */
void TIM4_IRQHandler(void)
{
    uint16_t high_time_us;

    /*
     * 正常一帧中，相邻两个上升沿的间隔不超过约 9 ms。
     * 如果超过 10 ms 还没有下一次上升沿，说明一帧已经结束或中途断开，
     * 这时清掉半帧状态，保证下一次按键可以重新从引导码开始解码。
     */
    if (TIM_GetITStatus(TIM4, TIM_IT_Update) != RESET)
    {
        s_synced = 0U;
        s_have_rising = 0U;
        s_bit_count = 0U;
        s_shift_data = 0U;

        /* 清掉捕获极性，下一次从上升沿重新开始。 */
        TIM4->CCER &= ~TIM_CCER_CC4P;
        TIM_ClearITPendingBit(TIM4, TIM_IT_Update);
    }

    if (TIM_GetITStatus(TIM4, TIM_IT_CC4) != RESET)
    {
        if (GPIO_ReadInputDataBit(REMOTE_IN_GPIO_PORT, REMOTE_IN_GPIO_PIN) != Bit_RESET)
        {
            /* 当前是上升沿：把计数器清零，并改成捕获下降沿。 */
            TIM4->CCER |= TIM_CCER_CC4P;
            TIM4->CNT = 0U;
            s_have_rising = 1U;
        }
        else
        {
            /* 当前是下降沿：读取本次高电平的持续微秒数。 */
            high_time_us = TIM_GetCapture4(TIM4);
            TIM4->CCER &= ~TIM_CCER_CC4P;       /* 下一次改回捕获上升沿 */

            if (s_have_rising != 0U)
            {
                if (s_synced == 0U)
                {
                    /* 未同步时只认引导码，其他干扰脉宽一律忽略。 */
                    if ((high_time_us >= REMOTE_GUIDE_MIN_US) &&
                        (high_time_us <= REMOTE_GUIDE_MAX_US))
                    {
                        s_synced = 1U;
                        s_bit_count = 0U;
                        s_shift_data = 0U;
                    }
                }
                else
                {
                    if ((high_time_us >= REMOTE_ZERO_MIN_US) &&
                        (high_time_us <= REMOTE_ZERO_MAX_US))
                    {
                        /* 约 560 us：数据位 0。数据从高位补入，所以右移。 */
                        s_shift_data >>= 1;
                        s_bit_count++;
                    }
                    else if ((high_time_us >= REMOTE_ONE_MIN_US) &&
                             (high_time_us <= REMOTE_ONE_MAX_US))
                    {
                        /* 约 1680 us：数据位 1。 */
                        s_shift_data = (s_shift_data >> 1) | 0x80000000UL;
                        s_bit_count++;
                    }
                    else
                    {
                        /* 脉宽不符合协议，丢弃这一帧。 */
                        s_synced = 0U;
                        s_bit_count = 0U;
                        s_shift_data = 0U;
                    }

                    /* 32 位全部到齐，把数据交给主循环。 */
                    if (s_bit_count >= 32U)
                    {
                        s_pending_raw = s_shift_data;
                        s_frame_ready = 1U;
                        s_synced = 0U;
                        s_bit_count = 0U;
                        s_shift_data = 0U;
                    }
                }
            }

            s_have_rising = 0U;
        }

        TIM_ClearITPendingBit(TIM4, TIM_IT_CC4);
    }
}

/* 主循环调用：读取并校验一帧数据。 */
uint8_t remote_get_frame(RemoteFrame_t *frame)
{
    uint32_t primask;
    uint32_t raw;
    uint8_t address;
    uint8_t address_inv;
    uint8_t command;
    uint8_t command_inv;

    if (frame == 0)
    {
        return 0U;
    }

    /* 关中断后复制并清除完成标志，避免复制过程中被新的中断打断。 */
    primask = __get_PRIMASK();
    __disable_irq();

    if (s_frame_ready == 0U)
    {
        __set_PRIMASK(primask);
        return 0U;
    }

    raw = s_pending_raw;
    s_frame_ready = 0U;
    __set_PRIMASK(primask);

    /* 按协议拆分出四个字节。 */
    address = (uint8_t)(raw & 0xFFU);
    address_inv = (uint8_t)((raw >> 8) & 0xFFU);
    command = (uint8_t)((raw >> 16) & 0xFFU);
    command_inv = (uint8_t)((raw >> 24) & 0xFFU);

    frame->raw_data = raw;
    frame->address = address;
    frame->address_inv = address_inv;
    frame->command = command;
    frame->command_inv = command_inv;

    /* 反码与原码每一位都应相反，异或结果应为 0xFF。 */
    frame->address_valid = (uint8_t)(((address ^ address_inv) & 0xFFU) == 0xFFU);
    frame->command_valid = (uint8_t)(((command ^ command_inv) & 0xFFU) == 0xFFU);
    frame->target_matched = (uint8_t)((frame->address_valid != 0U) &&
                                      (address == REMOTE_TARGET_ADDRESS));
    frame->valid = (uint8_t)((frame->address_valid != 0U) &&
                             (frame->command_valid != 0U) &&
                             (frame->target_matched != 0U));

    return 1U;
}

/* 命令码到按键名称的对应表，数值来自正点原子官方例程。 */
const char *remote_key_name(uint8_t command)
{
    switch (command)
    {
        case 69: return "POWER";
        case 70: return "UP";
        case 64: return "PLAY";
        case 71: return "ALIENTEK";
        case 67: return "RIGHT";
        case 68: return "LEFT";
        case 7:  return "VOL-";
        case 21: return "DOWN";
        case 9:  return "VOL+";
        case 22: return "1";
        case 25: return "2";
        case 13: return "3";
        case 12: return "4";
        case 24: return "5";
        case 94: return "6";
        case 8:  return "7";
        case 28: return "8";
        case 90: return "9";
        case 66: return "0";
        case 74: return "DELETE";
        default: return "UNKNOWN";
    }
}
