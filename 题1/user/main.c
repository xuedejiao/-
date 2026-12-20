/**
 ******************************************************************************
 * @file    main.c
 * @brief   题1：红外遥控协议解包演示程序。
 *
 * 使用硬件：
 *   - 正点原子战舰 STM32F103ZE 开发板
 *   - 板载红外接收头（输出接 PB9 / TIM4_CH4）
 *   - 板载 USB 转串口（USART1：PA9 / PA10，115200，8N1）
 *
 * 运行现象：
 *   用配套红外遥控器对准板载接收头按键，电脑串口助手会显示：
 *   - 收到的 32 位原始数据
 *   - 地址码、地址反码、命令码、命令反码
 *   - 校验是否通过
 *   - 识别出的按键名称
 *
 * 串口输出故意使用英文和数字，避免不同串口助手的中文编码不一致。
 ******************************************************************************
 */

#include "remote.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_usart.h"

/* 初始化 USART1：PA9 发送、PA10 接收，波特率 115200。 */
static void usart1_init(void)
{
    GPIO_InitTypeDef gpio_init;
    USART_InitTypeDef usart_init;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

    /* PA9 复用为 USART1_TX，使用复用推挽输出。 */
    GPIO_StructInit(&gpio_init);
    gpio_init.GPIO_Pin = GPIO_Pin_9;
    gpio_init.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio_init.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio_init);

    /* PA10 复用为 USART1_RX，使用浮空输入。 */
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
        /* 等待发送数据寄存器空。 */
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

/* 发送两位十六进制数，例如 0x0A。 */
static void serial_send_hex8(uint8_t value)
{
    static const char hex_chars[] = "0123456789ABCDEF";
    serial_send_char(hex_chars[(value >> 4) & 0x0FU]);
    serial_send_char(hex_chars[value & 0x0FU]);
}

/* 发送八位十六进制数，例如 0x00FF12A6。 */
static void serial_send_hex32(uint32_t value)
{
    int8_t shift;

    for (shift = 28; shift >= 0; shift -= 4)
    {
        static const char hex_chars[] = "0123456789ABCDEF";
        uint8_t digit = (uint8_t)((value >> shift) & 0x0FU);
        serial_send_char(hex_chars[digit]);
    }
}

/* 发送无符号十进制整数。 */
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

/* 把解包结果打印到串口，方便观察和记录数据。 */
static void print_remote_frame(const RemoteFrame_t *frame)
{
    serial_send_string("\r\n[FRAME] raw=0x");
    serial_send_hex32(frame->raw_data);
    serial_send_string(" address=0x");
    serial_send_hex8(frame->address);
    serial_send_string(" address_inv=0x");
    serial_send_hex8(frame->address_inv);
    serial_send_string(" command=0x");
    serial_send_hex8(frame->command);
    serial_send_string(" (");
    serial_send_uint32((uint32_t)frame->command);
    serial_send_string(") command_inv=0x");
    serial_send_hex8(frame->command_inv);

    serial_send_string("\r\n[CHECK] address=");
    serial_send_string((frame->address_valid != 0U) ? "OK" : "FAIL");
    serial_send_string(" command=");
    serial_send_string((frame->command_valid != 0U) ? "OK" : "FAIL");
    serial_send_string(" target=");
    serial_send_string((frame->target_matched != 0U) ? "OK" : "FAIL");

    if (frame->valid != 0U)
    {
        serial_send_string("\r\n[KEY] name=");
        serial_send_string(remote_key_name(frame->command));
        serial_send_string("\r\n");
    }
    else if ((frame->address_valid == 0U) || (frame->command_valid == 0U))
    {
        serial_send_string("\r\n[RESULT] rejected: complement check failed\r\n");
    }
    else
    {
        serial_send_string("\r\n[RESULT] rejected: remote address does not match target 0x");
        serial_send_hex8(REMOTE_TARGET_ADDRESS);
        serial_send_string("\r\n");
    }
}

int main(void)
{
    RemoteFrame_t frame;

    usart1_init();
    remote_init();

    serial_send_string("\r\n[BOOT] STM32F103ZE IR remote decoder ready\r\n");
    serial_send_string("[CONFIG] PB9/TIM4_CH4, USART1 115200 8N1, target address 0x");
    serial_send_hex8(REMOTE_TARGET_ADDRESS);
    serial_send_string("\r\n[WAIT] Press the ALIENTEK IR remote toward the receiver\r\n");

    while (1)
    {
        if (remote_get_frame(&frame) != 0U)
        {
            print_remote_frame(&frame);
        }
    }
}
