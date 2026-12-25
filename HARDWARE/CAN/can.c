#include "can.h"
#include "led.h"
#include "delay.h"
#include "usart.h"
//////////////////////////////////////////////////////////////////////////////////	 
//本程序只供学习使用，未经作者许可，不得用于其它任何用途
//ALIENTEK精英STM32开发板
//CAN驱动 代码	   
//正点原子@ALIENTEK
//技术论坛:www.openedv.com
//修改日期:2012/9/11
//版本：V1.0
//版权所有，盗版必究。
//Copyright(C) 广州市星翼电子科技有限公司 2009-2019
//All rights reserved									  
//////////////////////////////////////////////////////////////////////////////////
//CAN初始化
//tsjw:重新同步跳跃时间单元.范围:CAN_SJW_1tq~ CAN_SJW_4tq
//tbs2:时间段2的时间单元.   范围:CAN_BS2_1tq~CAN_BS2_8tq;
//tbs1:时间段1的时间单元.   范围:CAN_BS1_1tq ~CAN_BS1_16tq
//brp :波特率分频器.范围:1~1024;  tq=(brp)*tpclk1
//波特率=Fpclk1/((tbs1+1+tbs2+1+1)*brp);
//mode:CAN_Mode_Normal,普通模式;CAN_Mode_LoopBack,回环模式;
//Fpclk1的时钟在初始化的时候设置为36M,如果设置CAN_Mode_Init(CAN_SJW_1tq,CAN_BS2_8tq,CAN_BS1_9tq,4,CAN_Mode_LoopBack);
//则波特率为:36M/((8+9+1)*4)=500Kbps
//返回值:0,初始化OK;
//    其他,初始化失败;


u8 CAN_Mode_Init(u8 tsjw,u8 tbs2,u8 tbs1,u16 brp,u8 mode)
{

	  GPIO_InitTypeDef GPIO_InitStructure; 
	  CAN_InitTypeDef        CAN_InitStructure;
 	  CAN_FilterInitTypeDef  CAN_FilterInitStructure;
#if CAN_RX0_INT_ENABLE 
   	NVIC_InitTypeDef  NVIC_InitStructure;
#endif

	  RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);//使能PORTA时钟	                   											 

  	RCC_APB1PeriphClockCmd(RCC_APB1Periph_CAN1, ENABLE);//使能CAN1时钟	

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;	//复用推挽
    GPIO_Init(GPIOA, &GPIO_InitStructure);		//初始化IO
   
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;//上拉输入
    GPIO_Init(GPIOA, &GPIO_InitStructure);//初始化IO
	  
 	//CAN单元设置
 	  CAN_InitStructure.CAN_TTCM=DISABLE;						 //非时间触发通信模式  //
 	  CAN_InitStructure.CAN_ABOM=DISABLE;						 //软件自动离线管理	 //
  	CAN_InitStructure.CAN_AWUM=DISABLE;						 //睡眠模式通过软件唤醒(清除CAN->MCR的SLEEP位)//
  	CAN_InitStructure.CAN_NART=ENABLE;						 	//禁止报文自动传送 //
  	CAN_InitStructure.CAN_RFLM=DISABLE;						 //报文不锁定,新的覆盖旧的 // 
  	CAN_InitStructure.CAN_TXFP=DISABLE;						 //优先级由报文标识符决定 //
  	CAN_InitStructure.CAN_Mode= mode;	         //模式设置： mode:0,普通模式;1,回环模式; //
  	//设置波特率
  	CAN_InitStructure.CAN_SJW=tsjw;				//重新同步跳跃宽度(Tsjw)为tsjw+1个时间单位  CAN_SJW_1tq	 CAN_SJW_2tq CAN_SJW_3tq CAN_SJW_4tq
  	CAN_InitStructure.CAN_BS1=tbs1; //Tbs1=tbs1+1个时间单位CAN_BS1_1tq ~CAN_BS1_16tq
  	CAN_InitStructure.CAN_BS2=tbs2;//Tbs2=tbs2+1个时间单位CAN_BS2_1tq ~	CAN_BS2_8tq
  	CAN_InitStructure.CAN_Prescaler=brp;            //分频系数(Fdiv)为brp+1	//
  	CAN_Init(CAN1, &CAN_InitStructure);            // 初始化CAN1 

 	  CAN_FilterInitStructure.CAN_FilterNumber=0;	  //过滤器0
   	CAN_FilterInitStructure.CAN_FilterMode=CAN_FilterMode_IdMask; 
  	CAN_FilterInitStructure.CAN_FilterScale=CAN_FilterScale_32bit; //32位 
  	CAN_FilterInitStructure.CAN_FilterIdHigh=0x0000;////32位ID
  	CAN_FilterInitStructure.CAN_FilterIdLow=0x0000;
  	CAN_FilterInitStructure.CAN_FilterMaskIdHigh=0x0000;//32位MASK
  	CAN_FilterInitStructure.CAN_FilterMaskIdLow=0x0000;
  	CAN_FilterInitStructure.CAN_FilterFIFOAssignment=CAN_Filter_FIFO0;//过滤器0关联到FIFO0
 	  CAN_FilterInitStructure.CAN_FilterActivation=ENABLE; //激活过滤器0

  	CAN_FilterInit(&CAN_FilterInitStructure);//滤波器初始化
#if CAN_RX0_INT_ENABLE
	
	  CAN_ITConfig(CAN1,CAN_IT_FMP0,ENABLE);//FIFO0消息挂号中断允许.		    
  
  	NVIC_InitStructure.NVIC_IRQChannel = USB_LP_CAN1_RX0_IRQn;
  	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;     // 主优先级为1
  	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;            // 次优先级为0
  	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
  	NVIC_Init(&NVIC_InitStructure);
#endif
	return 0;
}   
 
#if CAN_RX0_INT_ENABLE	//使能RX0中断
/*==============================================================
 * CAN 接收影子缓存
 *   主循环一轮 40 多 ms，总线上 100ms 就来 20 多帧，硬件 FIFO 只有 3 格。
 *   查询方式（每轮 Can_Receive_Msg 读 1 帧）根本追不上，夹在批次中间的
 *   0x0324 就是这样被新帧覆盖掉的 —— 不是上位机漏发。
 *   改成：中断里按 ID 存一份「最新一帧」，主循环每轮只问「有没有新值」。
 *   帧率再高也不丢状态，也不占主循环时间。
 *==============================================================*/
static const u32 canShadowIdTab[CAN_SHADOW_NUM] =
{
	0x324,	/* ON 挡唤醒（引擎开关） */
	0x560,	/* 动力电池剩余电量 SOC   */  /* 2026-11-19 增补：原来表里没有 0x560，
												 * 中断把 FIFO 读空后 0x0560 全被丢弃，
												 * energy 永远不更新 -> btrNum 恒为 0 */
	0x727,	/* 车速 / 平均能耗        */
	0x728,	/* 车辆控制信号           */
	0x72C,	/* 动力驱动指令           */
	0x725,	/* 整车工况 / 能量流      */
	0x726,	/* 总里程                 */
	0x401,	/* 通信状态               */
	0x672,	/* 空调状态（车机回传）   */
	0x72A,	/* 车身门窗控制（开门/关门语音）   */
	0x72B,	/* 灯光控制（大灯语音）             */
	0x72F,	/* 空调控制（解析后回 0x672）       */
};
volatile u32 can72aCnt = 0;	/* 诊断：中断收到的 0x72A 帧计数 */
volatile u32 canIrqTotal = 0;	/* 诊断：CAN RX0 中断收到的总帧数 */
volatile u32 canUnknownTotal = 0;	/* 诊断：收到但未列入影子表的标准帧数 */
volatile u32 canLastRawId = 0;	/* 诊断：最近收到的原始标准帧 ID */

static u8 canShadowDlc[CAN_SHADOW_NUM];
static u8 canShadowBuf[CAN_SHADOW_NUM][8];
static volatile u8 canShadowNew[CAN_SHADOW_NUM];

//中断服务函数
void USB_LP_CAN1_RX0_IRQHandler(void)
{
	CanRxMsg RxMessage;
	u8 i, k;

	CAN_Receive(CAN1, CAN_FIFO0, &RxMessage);		/* 读走一帧，FIFO 腾一格 */
	canIrqTotal++;
	canLastRawId = RxMessage.StdId;

	if(RxMessage.IDE != CAN_Id_Standard) return;	/* 只认标准帧 */

	for(k = 0; k < CAN_SHADOW_NUM; k++)
	{
		if(canShadowIdTab[k] == RxMessage.StdId)
		{
			if(RxMessage.StdId == 0x72A) can72aCnt++;
			canShadowDlc[k] = RxMessage.DLC;
			for(i = 0; i < 8; i++) canShadowBuf[k][i] = RxMessage.Data[i];
			canShadowNew[k] = 1;					/* 标记：有新值待取 */
			break;
		}
	}
	if(k == CAN_SHADOW_NUM) canUnknownTotal++;
	/* 不在表里的 ID 仍计数，便于区分接线故障和 ID 配置不匹配 */
}

/* 取一个槽位的最新数据。返回 DLC(>0) = 有新数据，0 = 这一拍没更新。
 * 先清标志再拷贝：拷贝期间新来的帧会重新置 1，下一轮再取，状态不会丢。 */
u8 Can_GetShadow(u8 idx, u32 *id, u8 *buf)
{
	u8 i, dlc;

	if(idx >= CAN_SHADOW_NUM) return 0;
	if(!canShadowNew[idx])    return 0;

	canShadowNew[idx] = 0;
	*id  = canShadowIdTab[idx];
	dlc  = canShadowDlc[idx];
	for(i = 0; i < 8; i++) buf[i] = canShadowBuf[idx][i];
	return dlc ? dlc : 1;
}
#endif

//can发送一组数据(固定格式:ID为0X12,标准帧,数据帧)	
//len:数据长度(最大为8)				     
//msg:数据指针,最大为8个字节.
//返回值:0,成功;
//		 其他,失败;
u8 Can_Send_Msg(u8* msg,u8 len,u32 StdId)
{	
  u8 mbox;
  u16 i=0;
  CanTxMsg TxMessage;
  TxMessage.StdId=StdId;					 // 标准标识符 
  TxMessage.ExtId=0x12;				   // 设置扩展标示符 
  TxMessage.IDE=CAN_Id_Standard; // 标准帧
  TxMessage.RTR=CAN_RTR_Data;		 // 数据帧
  TxMessage.DLC=len;						// 要发送的数据长度
  for(i=0;i<len;i++)
  TxMessage.Data[i]=msg[i];			          
  mbox= CAN_Transmit(CAN1, &TxMessage);   
  i=0;
  while((CAN_TransmitStatus(CAN1, mbox)==CAN_TxStatus_Failed)&&(i<0XFFF))i++;	//等待发送结束
  if(i>=0XFFF)return 1;
  return 0;		

}
//can口接收数据查询
//buf:数据缓存区;	 
//返回值:0,无数据被收到;
//		 其他,接收的数据长度;
u8 Can_Receive_Msg(u8 *buf,u32 *StdId)
{		   		   
 	u32 i;
	CanRxMsg RxMessage;
    if( CAN_MessagePending(CAN1,CAN_FIFO0)==0)return 0;		//没有接收到数据,直接退出 
    CAN_Receive(CAN1, CAN_FIFO0, &RxMessage);//读取数据	
		*StdId = RxMessage.StdId;
    for(i=0;i<8;i++)
    buf[i]=RxMessage.Data[i];  
	return RxMessage.DLC;	
}














