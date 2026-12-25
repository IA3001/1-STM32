#ifndef __LED_H
#define __LED_H	 
#include "sys.h"
//////////////////////////////////////////////////////////////////////////////////	 
//本程序只供学习使用，未经作者许可，不得用于其它任何用途
//ALIENTEK战舰STM32开发板
//LED驱动代码	   
//正点原子@ALIENTEK
//技术论坛:www.openedv.com
//修改日期:2012/9/2
//版本：V1.0
//版权所有，盗版必究。
//Copyright(C) 广州市星翼电子科技有限公司 2009-2019
//All rights reserved									  
////////////////////////////////////////////////////////////////////////////////// 


void LED_Init(void);//初始化

void fun1(u8 lampOn);//大灯PA5：只控车灯，与引擎carON无关
void Front_Lamp(u8 frog);//前除雾
void AC_Lamp(u8 AC);//AC灯
void foot_Lamp(u8 foot);//吹面吹足
void Engine_Lamp(u8 on);	//引擎指示灯：1=亮 0=灭（默认与原车灯 PA5/PC5 共用）

void fenwei_Lamp(void);		//非阻塞：每调用一次前进一格，由 TIM3 中断 83ms 驱动


void LED1_ON(void);
void LED2_ON(void);
void LED3_ON(void);
void LED4_ON(void);
void LED5_ON(void);

void LED1_OFF(void);
void LED2_OFF(void);
void LED3_OFF(void);
void LED4_OFF(void);
void LED5_OFF(void);

		 				    
#endif
