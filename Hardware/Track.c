#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#define Track_DAT	GPIO_Pin_4
#define Track_SCL	GPIO_Pin_5
uint8_t TrackN;

void Track_Init(void)
{
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,ENABLE);
	
	GPIO_InitTypeDef GPIOStructure;
	GPIOStructure.GPIO_Mode = GPIO_Mode_IPU;     
	GPIOStructure.GPIO_Pin = Track_DAT;
	GPIOStructure.GPIO_Speed = GPIO_Speed_50MHz;   //50MHz是端口的输出速度，对按键没多大影响
	GPIO_Init(GPIOA,&GPIOStructure);
	
	GPIOStructure.GPIO_Mode = GPIO_Mode_Out_PP;     
	GPIOStructure.GPIO_Pin = Track_SCL;
	GPIOStructure.GPIO_Speed = GPIO_Speed_50MHz;   //50MHz是端口的输出速度，对按键没多大影响
	GPIO_Init(GPIOA,&GPIOStructure);
}

uint8_t Track_Read_bit(void)
{
	uint8_t bit = 0;
	GPIO_ResetBits(GPIOA,Track_SCL);
	bit = GPIO_ReadInputDataBit(GPIOA,Track_DAT);
	GPIO_SetBits(GPIOA,Track_SCL);
	Delay_us(6);
	return bit;
}

void Read_Track_DATA(uint8_t* arr)
{
	uint8_t n = 0;
	uint8_t strackarr[8] = {0};
	for(n=0;n<8;n++)
	{
		strackarr[n] = Track_Read_bit();
	}
	TrackN = strackarr[7]+strackarr[6]*2+strackarr[5]*4+strackarr[4]*8+strackarr[3]*16+strackarr[2]*32
		+strackarr[1]*64+strackarr[0]*128;
	*arr = TrackN;
}

float Track_Err(uint16_t car_state)
{
	float Err = 0;
	switch(TrackN)
	{
		case 0xe7:	//1110 0111
			Err = 0;
			break;
		case 0xcf:	//1100 1111
			Err = 7.7;
			break;
		case 0x9f:	//1001 1111
			Err = 10.7;
			break;
		case 0x3f:	//0011 1111
			Err = 13.7;
			break;
		case 0xf3:	//1111 0011
			Err = -7.7;
			break;
		case 0xf9:	//1111 1001
			Err = -10.7;
			break;
		case 0xfc:
			Err = -13.7;
			break;
		
		case 0xef:	//1110 1111
			Err = 5.2;
			break;
		case 0xdf:	//1101 1111
			Err = 6.7;
			break;
		case 0xbf:	//1011 1111
			Err = 9.2;
			break;
		case 0x7f:	//0111 1111
			Err = 10.7;
			break;
		case 0xf7:	//1111 0111
			Err = -5.2;
			break;
		case 0xfb:	//1111 1011
			Err = -6.7;
			break;
		case 0xfd:	//1111 1101
			Err = -9.2;
			break;
		case 0xfe:	//1111 1110
			Err = -10.7;
			break;
		
//		case 0x8f:	//1000 1111
//			Err = 8.0;
//			break;
		case 0x1f:	//0001 1111
			Err = 8.7;
			break;
		case 0xf8:	//1111 1000
			Err = -8.7;
			break;
			
	}
	if(car_state == 0x1012 || car_state == 0x1013)
	{
		if(Err <= 0)
		Err = 0;
	}
	else if(car_state == 0x1022 || car_state == 0x1023)
	{
		if(Err >= 0)
		Err = 0;
	}
//	if(car_state == 0x1013)
//	{
//		Err = Err+5.0;
//	}
//	else if(car_state == 0x1023)
//	{
//		Err = Err - 5.0;
//	}
	return Err;
}
