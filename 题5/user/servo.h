/**
 ******************************************************************************
 * @file    servo.h
 * @brief   180 度位置舵机 PWM 控制接口。
 *
 * 硬件连接：
 *   舵机信号线 -> PA0（TIM2_CH1）。
 *   舵机电源使用独立 5V 电源，舵机电源负极必须与开发板共地。
 *
 * 控制说明：
 *   180 度舵机的 PWM 脉宽决定目标角度，不能像 360 度舵机那样
 *   用脉宽直接设置持续转速。常用对应关系为：
 *     500 微秒 -> 0 度
 *     1500 微秒 -> 90 度
 *     2500 微秒 -> 180 度
 ******************************************************************************
 */

#ifndef __SERVO_H
#define __SERVO_H

#include "stm32f10x.h"

/* SG90 180 度位置舵机允许的 PWM 脉宽范围，单位为微秒。 */
#define SERVO_MIN_PULSE_US          500U
#define SERVO_MAX_PULSE_US          2500U

/* 舵机停止供电前的安全角度范围。 */
#define SERVO_MIN_ANGLE             0U
#define SERVO_MAX_ANGLE             180U

/* 舵机上电和复位时使用的中位角度。 */
#define SERVO_CENTER_ANGLE          90U

/* 初始化 TIM2_CH1，输出 50 Hz PWM，并先让舵机回到 90 度中位。 */
void servo_init(void);

/* 直接设置 PWM 高电平脉宽，范围 500~2500 微秒。 */
void servo_set_pulse_us(uint16_t pulse_us);

/* 设置目标角度，范围 0~180 度，超出范围时自动限制到边界。 */
void servo_set_angle(uint8_t angle_degree);

/* 返回最近一次设置的目标角度。 */
uint8_t servo_get_angle(void);

#endif /* __SERVO_H */
