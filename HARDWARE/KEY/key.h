#ifndef __KEY_H
#define __KEY_H	 
#include "sys.h"
//////////////////////////////////////////////////////////////////////////////////	 
//本程序只供学习使用，未经作者许可，不得用于其它任何用途
//ALIENTEK精英STM32开发板
//按键驱动代码	   
//正点原子@ALIENTEK
//技术论坛:www.openedv.com
//修改日期:2012/9/3
//版本：V1.0
//版权所有，盗版必究。
//Copyright(C) 广州市星翼电子科技有限公司 2009-2019
//All rights reserved									  
//////////////////////////////////////////////////////////////////////////////////   	 


//#define KEY0 PEin(4)   	//PE4
//#define KEY1 PEin(3)	//PE3 
//#define WK_UP PAin(0)	//PA0  WK_UP

#define KEY0  GPIO_ReadInputDataBit(GPIOE,GPIO_Pin_4)//读取按键0
#define KEY1  GPIO_ReadInputDataBit(GPIOE,GPIO_Pin_3)//读取按键1

/* ------------------------------------------------------------------
 * KEY_WKUP_EN：WK_UP（PA0）使能开关
 *   默认 0 = 关闭。原因：PA0 已分配给 TIM2_CH1 做空调风扇 PWM
 *   （PWM.c / Motor.c），两者抢同一个引脚，WK_UP 实际不可能工作。
 *   若把风扇 PWM 改到别的脚（如 PA1 / TIM2_CH2），把这里改成 1 即可。
 * ------------------------------------------------------------------ */
#define KEY_WKUP_EN   0

#if KEY_WKUP_EN
#define WK_UP   GPIO_ReadInputDataBit(GPIOA,GPIO_Pin_0)//读取按键3(WK_UP) 
#endif

 
#define KEY0_PRES 	1	//KEY0按下
#define KEY1_PRES	  2	//KEY1按下
#if KEY_WKUP_EN
#define WKUP_PRES   3	//KEY_UP按下(即WK_UP/KEY_UP)
#endif


void KEY_Init(void);//IO初始化
u8 KEY_Scan(u8);  	//按键扫描函数					    
#endif
