 #include "stm32f10x.h"
 #include<stdio.h>
 void senddata(USART_TypeDef*USARTx,uint8_t*ARR,uint16_t size);
int main()
{
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO,ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB,ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1,ENABLE);
///////////////
	GPIO_InitTypeDef PB6={0};
	PB6.GPIO_Mode=GPIO_Mode_AF_PP;
	PB6.GPIO_Pin=GPIO_Pin_6;
	PB6.GPIO_Speed=GPIO_Speed_2MHz;
	GPIO_Init(GPIOB,&PB6);
	GPIO_InitTypeDef PB7={0};
	PB7.GPIO_Mode=GPIO_Mode_IPU;
	PB7.GPIO_Pin=GPIO_Pin_7;
	GPIO_Init(GPIOB,&PB7);
	///////////
	USART_InitTypeDef usart={0};
	GPIO_PinRemapConfig(GPIO_Remap_USART1,ENABLE);
	usart.USART_BaudRate = 115200;
	usart.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
	usart.USART_WordLength=USART_WordLength_8b;
	usart.USART_StopBits=USART_StopBits_1;
  usart.USART_Parity=USART_Parity_No;
	USART_Init(USART1,&usart);
	USART_Cmd(USART1,ENABLE);
	printf("USART1 init 1111\r\n");
	/////////////////////////
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
	USART_ITConfig(USART1,USART_IT_RXNE,ENABLE);
	NVIC_InitTypeDef aa={0};
	aa.NVIC_IRQChannel=USART1_IRQn;
	aa.NVIC_IRQChannelPreemptionPriority=0;
	aa.NVIC_IRQChannelSubPriority=0;
	aa.NVIC_IRQChannelCmd=ENABLE;
	NVIC_Init(&aa);
	
	while(1){}
}
/////////////////
void senddata(USART_TypeDef*USARTx,uint8_t*ARR,uint16_t size)
	{
		for(uint32_t i=0;i<size;i++)
		{
			while(USART_GetFlagStatus(USARTx,USART_FLAG_TXE)==RESET);
			USART_SendData(USARTx,ARR[i]);
		}
			while(USART_GetFlagStatus(USARTx,USART_FLAG_TC)==RESET);
				}
//////////////////////
	void USART1_IRQHandler(void)    
{
	if(USART_GetFlagStatus(USART1,USART_FLAG_RXNE)==SET)
	{
		USART_ClearFlag(USART1,USART_FLAG_RXNE);
	printf("aaa");
	}
	
	
}
///////////////////////
int fputc(int ch,FILE*f)
{
	while(USART_GetFlagStatus(USART1,USART_FLAG_TXE)==RESET);
	USART_SendData(USART1,ch);
	return ch;
}