/**
 ******************************************************************************
 * @file    main.c
 * @brief   题5：红外遥控器控制 SG90 180 度位置舵机。
 *
 * 硬件连接：
 *   - 板载红外接收头输出：PB9（TIM4_CH4）
 *   - SG90 180 度舵机信号线：PA0（TIM2_CH1）
 *   - 板载 USB 转串口：USART1，PA9/PA10，115200，8N1
 *   - 舵机电源：独立 5V 电源，负极与开发板共地
 *
 * 按键对应关系：
 *   数字键 0 -> 回到 90 度中位
 *   数字键 1 -> 慢速转到 40 度
 *   数字键 2 -> 快速转到 15 度
 *   数字键 3 -> 慢速转到 140 度
 *   数字键 4 -> 快速转到 165 度
 *   数字键 5 -> 40~140 度慢速往返扫动
 *   数字键 6 -> 15~165 度快速往返扫动
 *
 * 说明：
 *   180 度位置舵机的 PWM 决定的是目标角度，不是持续转速。
 *   慢速动作由程序每次改变 1 度或若干度、并间隔一小段时间实现；
 *   快速动作直接写入较远的目标角度，由舵机以自身最快速度到位。
 ******************************************************************************
 */

#include "remote.h"
#include "servo.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_usart.h"

/* 舵机运动状态。 */
#define MOTION_MODE_IDLE            0U
#define MOTION_MODE_MOVE            1U
#define MOTION_MODE_SWEEP           2U

/* 遥控按键对应的动作类型。 */
typedef enum
{
    SERVO_ACTION_HOME = 0,
    SERVO_ACTION_MOVE_SLOW,
    SERVO_ACTION_MOVE_FAST,
    SERVO_ACTION_SWEEP
} ServoAction_t;

/* 一个遥控按键与舵机动作的对应项。 */
typedef struct
{
    uint8_t command;
    ServoAction_t action;
    uint8_t low_angle;
    uint8_t high_angle;
    uint8_t step_degrees;
    uint16_t step_interval_ms;
    const char *action_name;
} RemoteServoKey_t;

/* 舵机当前的运动参数。 */
typedef struct
{
    uint8_t mode;
    uint8_t current_angle;
    uint8_t target_angle;
    uint8_t low_angle;
    uint8_t high_angle;
    uint8_t step_degrees;
    uint16_t step_interval_ms;
    int8_t sweep_direction;
    uint32_t last_step_ms;
} MotionState_t;

/*
 * 根据正点原子遥控器的实测键值建立动作映射表。
 * 角度越大只表示 PWM 脉宽越大，实际左右方向由舵机安装方向决定。
 */
static const RemoteServoKey_t s_key_map[] =
{
    {66U, SERVO_ACTION_HOME,       90U,  90U, 0U,  0U, "HOME_90"},
    {22U, SERVO_ACTION_MOVE_SLOW,  40U,  40U, 1U, 25U, "ANGLE_40_SLOW"},
    {25U, SERVO_ACTION_MOVE_FAST,  15U,  15U, 0U,  0U, "ANGLE_15_FAST"},
    {13U, SERVO_ACTION_MOVE_SLOW, 140U, 140U, 1U, 25U, "ANGLE_140_SLOW"},
    {12U, SERVO_ACTION_MOVE_FAST, 165U, 165U, 0U,  0U, "ANGLE_165_FAST"},
    {24U, SERVO_ACTION_SWEEP,      40U, 140U, 1U, 25U, "SWEEP_40_140_SLOW"},
    {94U, SERVO_ACTION_SWEEP,      15U, 165U, 5U, 20U, "SWEEP_15_165_FAST"}
};

/* 1 毫秒系统节拍计数，由 SysTick 中断累加。 */
static volatile uint32_t s_tick_ms = 0U;

/* 当前舵机运动状态。 */
static MotionState_t s_motion;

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

/* 通过串口发送一个以 '\0' 结尾的字符串。 */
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

/* 通过串口发送两位十六进制数。 */
static void serial_send_hex8(uint8_t value)
{
    static const char hex_chars[] = "0123456789ABCDEF";
    serial_send_char(hex_chars[(value >> 4) & 0x0FU]);
    serial_send_char(hex_chars[value & 0x0FU]);
}

/* 通过串口发送八位十六进制数。 */
static void serial_send_hex32(uint32_t value)
{
    int8_t shift;
    static const char hex_chars[] = "0123456789ABCDEF";

    for (shift = 28; shift >= 0; shift -= 4)
    {
        serial_send_char(hex_chars[(value >> shift) & 0x0FU]);
    }
}

/* 用当前系统时间重新开始计时。 */
static void motion_reset_timer(void)
{
    s_motion.last_step_ms = s_tick_ms;
}

/* 直接设置角度并停止此前的移动或扫动。 */
static void motion_jump_to(uint8_t angle_degree)
{
    servo_set_angle(angle_degree);
    s_motion.current_angle = servo_get_angle();
    s_motion.mode = MOTION_MODE_IDLE;
}

/* 启动定点移动：step 为 0 时直接快速到位，否则分步慢速移动。 */
static void motion_start_move(uint8_t target_angle,
                              uint8_t step_degrees,
                              uint16_t step_interval_ms)
{
    s_motion.target_angle = target_angle;

    if ((step_degrees == 0U) || (step_interval_ms == 0U))
    {
        motion_jump_to(target_angle);
        return;
    }

    s_motion.step_degrees = step_degrees;
    s_motion.step_interval_ms = step_interval_ms;
    motion_reset_timer();

    if (s_motion.current_angle == target_angle)
    {
        s_motion.mode = MOTION_MODE_IDLE;
    }
    else
    {
        s_motion.mode = MOTION_MODE_MOVE;
    }
}

/* 启动指定角度区间的连续往返扫动。 */
static void motion_start_sweep(uint8_t low_angle,
                               uint8_t high_angle,
                               uint8_t step_degrees,
                               uint16_t step_interval_ms)
{
    uint8_t angle;

    if (low_angle > high_angle)
    {
        angle = low_angle;
        low_angle = high_angle;
        high_angle = angle;
    }

    if ((low_angle == high_angle) ||
        (step_degrees == 0U) ||
        (step_interval_ms == 0U))
    {
        motion_jump_to(low_angle);
        return;
    }

    angle = s_motion.current_angle;
    if (angle < low_angle)
    {
        angle = low_angle;
        servo_set_angle(angle);
    }
    else if (angle > high_angle)
    {
        angle = high_angle;
        servo_set_angle(angle);
    }

    s_motion.current_angle = angle;
    s_motion.low_angle = low_angle;
    s_motion.high_angle = high_angle;
    s_motion.step_degrees = step_degrees;
    s_motion.step_interval_ms = step_interval_ms;
    s_motion.sweep_direction = (angle >= high_angle) ? -1 : 1;
    s_motion.mode = MOTION_MODE_SWEEP;
    motion_reset_timer();
}

/* 按照按键映射表执行动作。 */
static void motion_apply_key(const RemoteServoKey_t *entry)
{
    switch (entry->action)
    {
        case SERVO_ACTION_HOME:
            motion_jump_to(entry->low_angle);
            break;

        case SERVO_ACTION_MOVE_SLOW:
            motion_start_move(entry->low_angle,
                              entry->step_degrees,
                              entry->step_interval_ms);
            break;

        case SERVO_ACTION_MOVE_FAST:
            motion_jump_to(entry->low_angle);
            break;

        case SERVO_ACTION_SWEEP:
            motion_start_sweep(entry->low_angle,
                               entry->high_angle,
                               entry->step_degrees,
                               entry->step_interval_ms);
            break;

        default:
            break;
    }
}

/*
 * 主循环反复调用，用 SysTick 时间推进慢速移动和往返扫动。
 * 本函数不阻塞，因此扫动过程中收到新按键可以立即切换动作。
 */
static void motion_update(void)
{
    uint32_t now;
    uint16_t next_angle;

    if (s_motion.mode == MOTION_MODE_IDLE)
    {
        return;
    }

    now = s_tick_ms;
    if ((now - s_motion.last_step_ms) < (uint32_t)s_motion.step_interval_ms)
    {
        return;
    }
    s_motion.last_step_ms = now;

    if (s_motion.mode == MOTION_MODE_MOVE)
    {
        if (s_motion.current_angle < s_motion.target_angle)
        {
            next_angle = (uint16_t)s_motion.current_angle + s_motion.step_degrees;
            if (next_angle > s_motion.target_angle)
            {
                next_angle = s_motion.target_angle;
            }
        }
        else
        {
            next_angle = s_motion.current_angle;
            if (next_angle > s_motion.step_degrees)
            {
                next_angle -= s_motion.step_degrees;
            }
            else
            {
                next_angle = 0U;
            }

            if (next_angle < s_motion.target_angle)
            {
                next_angle = s_motion.target_angle;
            }
        }

        servo_set_angle((uint8_t)next_angle);
        s_motion.current_angle = (uint8_t)next_angle;

        if (s_motion.current_angle == s_motion.target_angle)
        {
            s_motion.mode = MOTION_MODE_IDLE;
        }
        return;
    }

    if (s_motion.mode == MOTION_MODE_SWEEP)
    {
        next_angle = s_motion.current_angle;

        if (s_motion.sweep_direction > 0)
        {
            next_angle += s_motion.step_degrees;
            if (next_angle >= s_motion.high_angle)
            {
                next_angle = s_motion.high_angle;
                s_motion.sweep_direction = -1;
            }
        }
        else
        {
            if (next_angle >= ((uint16_t)s_motion.low_angle + s_motion.step_degrees))
            {
                next_angle -= s_motion.step_degrees;
            }
            else
            {
                next_angle = s_motion.low_angle;
            }

            if (next_angle <= s_motion.low_angle)
            {
                next_angle = s_motion.low_angle;
                s_motion.sweep_direction = 1;
            }
        }

        servo_set_angle((uint8_t)next_angle);
        s_motion.current_angle = (uint8_t)next_angle;
    }
}

/* 查找按键对应的动作，找到时返回表项指针，否则返回空指针。 */
static const RemoteServoKey_t *find_key_entry(uint8_t command)
{
    uint8_t index;
    uint8_t count = (uint8_t)(sizeof(s_key_map) / sizeof(s_key_map[0]));

    for (index = 0U; index < count; index++)
    {
        if (s_key_map[index].command == command)
        {
            return &s_key_map[index];
        }
    }
    return 0;
}

/* 处理一帧红外数据：有效按键就切换舵机动作，并通过串口报告结果。 */
static void handle_remote_frame(const RemoteFrame_t *frame)
{
    const char *key_name;
    const RemoteServoKey_t *entry;

    if (frame->valid == 0U)
    {
        serial_send_string("\r\n[REJECT] raw=0x");
        serial_send_hex32(frame->raw_data);
        serial_send_string(" address_ok=");
        serial_send_string((frame->address_valid != 0U) ? "1" : "0");
        serial_send_string(" command_ok=");
        serial_send_string((frame->command_valid != 0U) ? "1" : "0");
        serial_send_string(" target_ok=");
        serial_send_string((frame->target_matched != 0U) ? "1" : "0");
        serial_send_string("\r\n");
        return;
    }

    key_name = remote_key_name(frame->command);
    entry = find_key_entry(frame->command);

    if (entry != 0)
    {
        motion_apply_key(entry);

        serial_send_string("\r\n[KEY] name=");
        serial_send_string(key_name);
        serial_send_string(" command=0x");
        serial_send_hex8(frame->command);
        serial_send_string(" (");
        serial_send_uint32((uint32_t)frame->command);
        serial_send_string(") -> action=");
        serial_send_string(entry->action_name);
        serial_send_string(" angle=");
        serial_send_uint32((uint32_t)entry->low_angle);

        if (entry->low_angle != entry->high_angle)
        {
            serial_send_string("..");
            serial_send_uint32((uint32_t)entry->high_angle);
        }

        serial_send_string("\r\n");
    }
    else
    {
        serial_send_string("\r\n[KEY] name=");
        serial_send_string(key_name);
        serial_send_string(" command=0x");
        serial_send_hex8(frame->command);
        serial_send_string(" ignored: only keys 0-6 control the servo\r\n");
    }
}

int main(void)
{
    RemoteFrame_t frame;

    /* 舵机先输出 90 度中位信号，再启动串口、红外接收和 1 毫秒节拍。 */
    servo_init();
    usart1_init();
    remote_init();

    s_motion.mode = MOTION_MODE_IDLE;
    s_motion.current_angle = servo_get_angle();
    s_motion.target_angle = servo_get_angle();
    s_motion.sweep_direction = 1;
    motion_reset_timer();
    systick_init();

    serial_send_string("\r\n[BOOT] Task5 IR remote 180-degree servo angle control ready\r\n");
    serial_send_string("[CONFIG] IR=PB9/TIM4_CH4 SERVO=PA0/TIM2_CH1 USART1=115200 8N1\r\n");
    serial_send_string("[KEYMAP] 0=HOME90 1=ANGLE40_SLOW 2=ANGLE15_FAST 3=ANGLE140_SLOW 4=ANGLE165_FAST 5=SWEEP40-140_SLOW 6=SWEEP15-165_FAST\r\n");
    serial_send_string("[WAIT] Aim the ALIENTEK IR remote at the receiver\r\n");

    while (1)
    {
        if (remote_get_frame(&frame) != 0U)
        {
            handle_remote_frame(&frame);
        }

        motion_update();
    }
}
