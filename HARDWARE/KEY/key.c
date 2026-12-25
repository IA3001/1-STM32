#include "stm32f10x.h"
#include "key.h"
#include "sys.h" 
#include "delay.h"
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
// 2026-11-03 修改（问题1）：
//   PA0 同时被本文件当作 WK_UP 下拉输入、又被 PWM.c 当作 TIM2_CH1 复用输出，
//   main() 里 KEY_Init 在前、Motor_Init 在后，PA0 最终变成 PWM 输出，
//   导致 WK_UP 按键读到的是 PWM 电平（按键失效、还会误触发）。
//   → 现在默认不初始化 PA0，WK_UP 相关代码用 KEY_WKUP_EN 开关关掉。
//     若以后把风扇 PWM 挪到别的引脚，只要把 key.h 里的 KEY_WKUP_EN 改成 1 即可恢复。
								    
//按键初始化函数
void KEY_Init(void) //IO初始化
{ 
 	GPIO_InitTypeDef GPIO_InitStructure;
 
 	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA|RCC_APB2Periph_GPIOE,ENABLE);//使能PORTA,PORTE时钟

	GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_4|GPIO_Pin_3;//KEY0-KEY1
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU; //设置成上拉输入
 	GPIO_Init(GPIOE, &GPIO_InitStructure);//初始化GPIOE4,3

#if KEY_WKUP_EN
	//初始化 WK_UP-->GPIOA.0	  下拉输入
	GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_0;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPD; //PA0设置成输入，默认下拉	  
	GPIO_Init(GPIOA, &GPIO_InitStructure);//初始化GPIOA.0
#endif
}
//按键处理函数
//返回按键值
//mode:0,不支持连续按;1,支持连续按;
//0，没有任何按键按下
//1，KEY0按下
//2，KEY1按下
//3，KEY3按下 WK_UP（需 KEY_WKUP_EN = 1 才有）
//注意此函数有响应优先级,KEY0>KEY1>KEY_UP!!
u8 KEY_Scan(u8 mode)
{	 
	static u8 key_up=1;//按键按松开标志
	if(mode)key_up=1;  //支持连按		  
#if KEY_WKUP_EN
	if(key_up&&(KEY0==0||KEY1==0||WK_UP==1))
#else
	if(key_up&&(KEY0==0||KEY1==0))
#endif
	{
		delay_ms(10);//去抖动 
		key_up=0;
		if(KEY0==0)return KEY0_PRES;
		else if(KEY1==0)return KEY1_PRES;
#if KEY_WKUP_EN
		else if(WK_UP==1)return WKUP_PRES;
#endif
	}
#if KEY_WKUP_EN
	else if(KEY0==1&&KEY1==1&&WK_UP==0)key_up=1;
#else
	else if(KEY0==1&&KEY1==1)key_up=1;
#endif
 	return 0;// 无按键按下
}
