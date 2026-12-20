/**
 ******************************************************************************
 * @file    remote.h
 * @brief   红外遥控协议解包接口。
 *
 * 硬件连接：
 *   板载红外接收头输出 -> PB9（TIM4_CH4，不需要重映射）。
 *
 * 解码对象：
 *   正点原子配套红外遥控器，采用 NEC 类 32 位格式。
 *   数据排列为：[地址码][地址反码][命令码][命令反码]。
 ******************************************************************************
 */

#ifndef __REMOTE_H
#define __REMOTE_H

#include "stm32f10x.h"

/* 红外接收头所在的 GPIO 和定时器输入捕获通道。 */
#define REMOTE_IN_GPIO_PORT             GPIOB
#define REMOTE_IN_GPIO_PIN              GPIO_Pin_9

/*
 * 只接受地址码等于该值的遥控器。
 * 正点原子配套遥控器的地址码是 0x00；
 * 如果串口打印出其他地址码，可把这里改成实际打印的地址。
 */
#define REMOTE_TARGET_ADDRESS           0x00U

/* 一帧完整解包结果。 */
typedef struct
{
    uint32_t raw_data;          /* 收到的原始 32 位数据 */
    uint8_t address;            /* 地址码 */
    uint8_t address_inv;        /* 地址反码 */
    uint8_t command;            /* 命令码（也就是键值） */
    uint8_t command_inv;        /* 命令反码 */

    uint8_t address_valid;      /* 地址码和地址反码是否互补 */
    uint8_t command_valid;      /* 命令码和命令反码是否互补 */
    uint8_t target_matched;     /* 地址是否等于本组遥控器地址 */
    uint8_t valid;              /* 地址、命令、目标地址三项是否全部通过 */
} RemoteFrame_t;

/* 初始化 PB9 和 TIM4_CH4 输入捕获，并开启接收中断。 */
void remote_init(void);

/*
 * 读取一帧已经接收完成的 32 位数据。
 * 返回值：1 表示读到新数据，0 表示暂时没有新数据。
 */
uint8_t remote_get_frame(RemoteFrame_t *frame);

/* 把正点原子配套遥控器的命令码转换成按键名称。 */
const char *remote_key_name(uint8_t command);

#endif /* __REMOTE_H */
