#include "stm32f10x.h"
#include <stdlib.h>  
#include <stdio.h>   
char rx_buf[16];
uint8_t rx_index = 0;
volatile uint8_t rx_flag = 0;

void Servo_PWM_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
    TIM_OCInitTypeDef TIM_OCInitStructure;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    ////////////////////////////////////
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    ////////////////////////////////////
    TIM_InternalClockConfig(TIM2);
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInitStructure.TIM_Period = 20000 - 1;
    TIM_TimeBaseInitStructure.TIM_Prescaler = 72 - 1;
    TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM2, &TIM_TimeBaseInitStructure);
    TIM_OCStructInit(&TIM_OCInitStructure);
    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse = 1500; 
    TIM_OC1Init(TIM2, &TIM_OCInitStructure);
    TIM_Cmd(TIM2, ENABLE);
}
////////////////////////////////////////////////////
void Servo_SetAngle(int angle)
{
    uint16_t pulse;
    if (angle < 10)  angle = 10;
    if (angle > 170) angle = 170;
    pulse = (uint16_t)(500.0f + angle * 2000.0f / 180.0f);
    TIM_SetCompare1(TIM2, pulse);
}

/////////////////////////////////////////////////////////////
void USART1_Init(uint32_t baudrate)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1 | RCC_APB2Periph_GPIOA, ENABLE);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate = baudrate;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART1, &USART_InitStructure);
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
    USART_ITConfig(USART1, USART_IT_IDLE, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    USART_Cmd(USART1, ENABLE);
}

////////////////////////////////////////////////
void USART1_SendByte(uint8_t byte)
{
    USART_SendData(USART1, byte);
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
}

//////////////////////////////////////////////
void USART1_SendString(const char *str)
{
    while (*str != '\0')
    {
        USART1_SendByte((uint8_t)(*str++));
    }
}

// //////////////////////////////////////////////
void USART1_IRQHandler(void)
{
    uint8_t ch;
    volatile uint16_t clear_idle;

  
    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        ch = (uint8_t)USART_ReceiveData(USART1);

        if (rx_flag == 0)
        {
            if (ch >= '0' && ch <= '9') 
            {
                if (rx_index < sizeof(rx_buf) - 1)
                {
                    rx_buf[rx_index++] = (char)ch;
                }
                else
                {
                    rx_index = 0; 
                }
            }
        }
        USART_ClearITPendingBit(USART1, USART_IT_RXNE);
    }
    if (USART_GetITStatus(USART1, USART_IT_IDLE) != RESET)
    {
        clear_idle = USART1->SR;
        clear_idle = USART1->DR;
        (void)clear_idle;
        if (rx_index > 0 && rx_flag == 0)
        {
            rx_buf[rx_index] = '\0';
            rx_index = 0;
            rx_flag = 1;
        }
    }
}

///////////////////////////////////////////////////////////
int main(void)
{
    int target_angle;
    char reply[40];

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    Servo_PWM_Init();
    USART1_Init(115200);

    USART1_SendString("System Ready! Send angle (10-170).\r\n");

    while (1)
    {
        if (rx_flag == 1)
        {
            target_angle = atoi(rx_buf);
            if (target_angle < 10)  target_angle = 10;
            if (target_angle > 170) target_angle = 170;
            Servo_SetAngle(target_angle);
            sprintf(reply, "Servo moved to: %d deg\r\n", target_angle);
            USART1_SendString(reply);

            rx_flag = 0;
        }
    }
}