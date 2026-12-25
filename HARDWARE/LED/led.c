#include "led.h"
#include "delay.h"

/* 引擎指示灯 PC5 的驱动极性：
 *   1 = 高电平点亮（当前硬件实测，上电时 PC5 为高 -> 灯亮）
 *   0 = 低电平点亮（若以后换了灯板，把这里改 0 即可）
 * 注意：PC5 只由 Engine_Lamp() 操作，fun1() 已不再碰它。 */
#ifndef CAR_LAMP_ON_LEVEL
#define CAR_LAMP_ON_LEVEL  0
#endif

//////////////////////////////////////////////////////////////////////////////////	 
//本程序只供学习使用，未经作者许可，不得用于其它任何用途
//ALIENTEK精英STM32开发板
//LED驱动代码	   
//正点原子@ALIENTEK
//技术论坛:www.openedv.com
//修改日期:2012/9/2
//版本：V1.0
//版权所有，盗版必究。
//Copyright(C) 广州市星翼电子科技有限公司 2009-2019
//All rights reserved									  
////////////////////////////////////////////////////////////////////////////////// 	   

//初始化PB5和PE5为输出口.并使能这两个口的时钟		    
//LED IO初始化
// 2026-11-03 修改（问题4）：原来这里顺手把 PF5（HX711_SCK）和 PF10（无人使用）
//   也配成了推挽输出，属于替别的模块做主，已删除。
//   现在 PF5/PF6 归 HX711.c（Init_HX711pin）独占，PF10 不再初始化。
void LED_Init(void)
{
 
	 GPIO_InitTypeDef  GPIO_InitStructure;
		
	 RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA|RCC_APB2Periph_GPIOB|RCC_APB2Periph_GPIOF|RCC_APB2Periph_GPIOG|RCC_APB2Periph_GPIOC, ENABLE);	 //使能PA|PB端口时钟
		
	 GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5|GPIO_Pin_4;				 //PA45 端口配置
	 GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP; 		 //推挽输出
	 GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;		 //IO口速度为50MHz
	 GPIO_Init(GPIOA, &GPIO_InitStructure);					 //根据设定参数初始化GPIOA4|5
	 GPIO_SetBits(GPIOA,GPIO_Pin_5|GPIO_Pin_4);						 //PB.5 输出高
	
	 GPIO_InitStructure.GPIO_Pin =GPIO_Pin_1|GPIO_Pin_2;				 //PB1 端口配置
	 GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP; 		 //推挽输出
	 GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;		 //IO口速度为50MHz
	 GPIO_Init(GPIOB, &GPIO_InitStructure);					 //根据设定参数初始化GPIOB1
	 GPIO_SetBits(GPIOB,GPIO_Pin_1|GPIO_Pin_2);
	
	
	 GPIO_InitStructure.GPIO_Pin =GPIO_Pin_0|GPIO_Pin_1|GPIO_Pin_2|GPIO_Pin_3|GPIO_Pin_4|GPIO_Pin_11|GPIO_Pin_12|GPIO_Pin_13|GPIO_Pin_14|GPIO_Pin_15;				 //PE11 端口配置
	 GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP; 		 //推挽输出
	 GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;		 //IO口速度为50MHz
	 GPIO_Init(GPIOF, &GPIO_InitStructure);					 //根据设定参数初始化GPIOF11
	 GPIO_SetBits(GPIOF,GPIO_Pin_0|GPIO_Pin_1|GPIO_Pin_2|GPIO_Pin_3|GPIO_Pin_4|GPIO_Pin_11|GPIO_Pin_12|GPIO_Pin_13|GPIO_Pin_14|GPIO_Pin_15);
 
 
	 GPIO_InitStructure.GPIO_Pin =GPIO_Pin_2|GPIO_Pin_5;				 //PE11 端口配置
	 GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP; 		 //推挽输出
	 GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;		 //IO口速度为50MHz
	 GPIO_Init(GPIOC, &GPIO_InitStructure);					 //根据设定参数初始化GPIOF11
	 GPIO_SetBits(GPIOC,GPIO_Pin_2);       /* LED1 灭（低电平点亮） */
	 Engine_Lamp(0);                       /* 引擎灯 PC5 灭（高电平点亮，见下方宏） */
 
//	 GPIO_InitStructure.GPIO_Pin =GPIO_Pin_1;				 //PG1L.,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;;; 端口配置
//	 GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP; 		 //推挽输出
//	 GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;		 //IO口速度为50MHz
//	 GPIO_Init(GPIOG, &GPIO_InitStructure);					 //根据设定参数初始化GPIOG1
//	 GPIO_SetBits(GPIOG,GPIO_Pin_1);
	

}
 

void fun1(u8 lampOn)
{
  
	/* 大灯 PA5 专用（2026-12-16 解耦）：参数 lampOn 只代表车灯，与引擎 carON 完全无关；极性：0=开灯(PA5低)，1=关灯(PA5高)。 */
	/* 历史：PC5 已划给引擎指示灯（Engine_Lamp），这里只留 PA5 车灯。 */
	if (lampOn==1)
	{
		GPIO_SetBits(GPIOA,GPIO_Pin_5); 
	}
	else
	{
		GPIO_ResetBits(GPIOA,GPIO_Pin_5); 
	}
}

/* --------------------------------------------------------------------------
 * 引擎指示灯（PC5）
 *   只操作 PC5，和 fun1() 的 PA5 车灯彻底分开 —— 原来两盏灯挤在 fun1 里，
 *   Light ON/OFF 与引擎开关互相覆盖，PC5 就会「不管 egnSt 怎么变都亮」。
 *   极性由 CAR_LAMP_ON_LEVEL 决定（1=高亮，当前硬件实测）。
 * -------------------------------------------------------------------------- */
void Engine_Lamp(u8 on)
{
	on = on ? 1 : 0;
#if CAR_LAMP_ON_LEVEL
	/* 实测：PC5 输出高时灯亮，输出低时灯灭 */
	if (on) GPIO_SetBits(GPIOC,GPIO_Pin_5);
	else    GPIO_ResetBits(GPIOC,GPIO_Pin_5);
#else
	if (on) GPIO_ResetBits(GPIOC,GPIO_Pin_5);
	else    GPIO_SetBits(GPIOC,GPIO_Pin_5);
#endif
}

void Front_Lamp(u8 frog)
{
	if (frog==1)
		GPIO_SetBits(GPIOB,GPIO_Pin_1); 
	else
		GPIO_ResetBits(GPIOB,GPIO_Pin_1); 
	 
}
void AC_Lamp(u8 AC)
{
	if (AC==1)
		GPIO_SetBits(GPIOB,GPIO_Pin_2); 
	else
		GPIO_ResetBits(GPIOB,GPIO_Pin_2); 
	 
}
void foot_Lamp(u8 foot)
{
	if (foot==1)
		GPIO_SetBits(GPIOF,GPIO_Pin_11); 
	else
		GPIO_ResetBits(GPIOF,GPIO_Pin_11); 
	 
}



void LED1_ON(void)
{
	
	GPIO_ResetBits(GPIOC,GPIO_Pin_2); 
}
void LED2_ON(void)
{
	
	GPIO_ResetBits(GPIOF,GPIO_Pin_12); 
}

void LED3_ON(void)
{
	
	GPIO_ResetBits(GPIOF,GPIO_Pin_15); 
}
void LED4_ON(void)
{
	
	GPIO_ResetBits(GPIOF,GPIO_Pin_14); 
}
void LED5_ON(void)
{
	
	GPIO_ResetBits(GPIOF,GPIO_Pin_13); 
	
}


void LED6_ON(void)
{
	
	GPIO_ResetBits(GPIOF,GPIO_Pin_0); 
}
void LED7_ON(void)
{
	
	GPIO_ResetBits(GPIOF,GPIO_Pin_1); 
}

void LED8_ON(void)
{
	
	GPIO_ResetBits(GPIOF,GPIO_Pin_2);  
}
void LED9_ON(void)
{
	
	GPIO_ResetBits(GPIOF,GPIO_Pin_3); 
}
void LED10_ON(void)
{
	
	GPIO_ResetBits(GPIOF,GPIO_Pin_4); 
	
}


void LED1_OFF(void)
{
	
	GPIO_SetBits(GPIOC,GPIO_Pin_2); 
}

void LED2_OFF(void)
{
	GPIO_SetBits(GPIOF,GPIO_Pin_12); 
}
void LED3_OFF(void)
{
	
	GPIO_SetBits(GPIOF,GPIO_Pin_15); 
}
void LED4_OFF(void)
{
	
	GPIO_SetBits(GPIOF,GPIO_Pin_14); 
}
void LED5_OFF(void)
{
	GPIO_SetBits(GPIOF,GPIO_Pin_13); 
	
}

void LED6_OFF(void)
{
	
	GPIO_SetBits(GPIOF,GPIO_Pin_0); 
}

void LED7_OFF(void)
{
	
	GPIO_SetBits(GPIOF,GPIO_Pin_1); 
}
void LED8_OFF(void)
{
	
	
	GPIO_SetBits(GPIOF,GPIO_Pin_2); 
}
void LED9_OFF(void)
{
	
	GPIO_SetBits(GPIOF,GPIO_Pin_3); 
}
void LED10_OFF(void)
{
	GPIO_SetBits(GPIOF,GPIO_Pin_4); 
	
}


/* --------------------------------------------------------------------------
 * 氛围灯流水（方位灯/分位灯）
 * 2026-11-03 修改（问题3）：原来是 12 段 delay_ms(100) 的阻塞写法，
 *   被 TIM3 更新中断调用时会把 CPU 卡在这里 1.2 秒 —— 串口丢包、CAN 漏帧、
 *   MQTT 心跳错乱、PWM 波形被拉长，全是它害的。
 *   现在改成“每调用一次只前进一格”的状态机，函数内不含任何延时，
 *   放进中断里执行只需要几微秒。
 *   调用节奏由定时器决定：TIM3 83ms/次（见 main.c），12 格 ≈ 1 秒一圈。
 * -------------------------------------------------------------------------- */
void fenwei_Lamp(void)
{
	static u8 step = 0;		//当前流水步（0~11）
	
	/* 先全灭，再点亮本步要亮的两颗，保证任意时刻最多两颗亮 */
	LED1_OFF(); LED2_OFF(); LED3_OFF(); LED4_OFF(); LED5_OFF();
	LED6_OFF(); LED7_OFF(); LED8_OFF(); LED9_OFF(); LED10_OFF();
	
	switch(step)
	{
		case 0:  LED1_ON(); LED6_ON();  break;	//1 ← 6
		case 1:  LED2_ON(); LED7_ON();  break;	//2 ← 7
		case 2:  LED3_ON(); LED8_ON();  break;	//3 ← 8
		case 3:  LED4_ON(); LED9_ON();  break;	//4 ← 9
		case 4:  LED5_ON(); LED10_ON(); break;	//5 ← 10
		case 5:                         break;	//全灭（停留一格）
		case 6:  LED5_ON(); LED10_ON(); break;	//回程 5 ← 10
		case 7:  LED4_ON(); LED9_ON();  break;
		case 8:  LED3_ON(); LED8_ON();  break;
		case 9:  LED2_ON(); LED7_ON();  break;
		case 10: LED1_ON(); LED6_ON();  break;
		default:                        break;	//收尾全灭
	}
	
	step++;
	if(step >= 12) step = 0;		//循环
}
