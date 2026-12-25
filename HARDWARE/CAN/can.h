#ifndef __CAN_H
#define __CAN_H	 
#include "sys.h"	    
 //////////////////////////////////////////////////////////////////////////////////	 
//本程序只供学习使用，未经作者许可，不得用于其它任何用途
//ALIENTEK战舰STM32开发板
//CAN驱动 代码	   
//正点原子@ALIENTEK
//技术论坛:www.openedv.com
//修改日期:2012/9/11
//版本：V1.0
//版权所有，盗版必究。
//Copyright(C) 广州市星翼电子科技有限公司 2009-2019
//All rights reserved									  
//////////////////////////////////////////////////////////////////////////////////

/* CAN 收帧方式：
 *   1 = RX0 中断 + 影子缓存（推荐）
 *       主循环一轮 40 多 ms，而总线 100ms 就来 20 多帧、硬件 FIFO 只有 3 格。
 *       查询方式每轮只读 1 帧，追不上就被覆盖 —— 0x0324 时有时无就是这个原因。
 *   0 = 老的查询方式，仅用于对照实验。 */
#define CAN_RX0_INT_ENABLE	1		//0,不使能;1,使能.

/* 影子缓存槽位数（ID 表在 can.c 里，改表记得同步这个宏） */
	#define CAN_SHADOW_NUM		12	/* 2026-12-16 增补 0x72A/0x72B/0x72F：车门/灯光/空调 */
										 							 				    
u8 CAN_Mode_Init(u8 tsjw,u8 tbs2,u8 tbs1,u16 brp,u8 mode);//CAN初始化
 
u8 Can_Send_Msg(u8* msg,u8 len,u32 StdId);						//发送数据

u8 Can_Receive_Msg(u8 *buf,u32 *StdId);							//接收数据
extern volatile u32 can72aCnt;	/* 诊断：中断收到的 0x72A 帧计数 */
extern volatile u32 canIrqTotal;
extern volatile u32 canUnknownTotal;
extern volatile u32 canLastRawId;

#if CAN_RX0_INT_ENABLE
u8 Can_GetShadow(u8 idx, u32 *id, u8 *buf);					//取影子缓存的最新一帧
#endif
#endif

















