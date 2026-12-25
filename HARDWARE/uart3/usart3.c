
#include "usart3.h"
#include "stm32f10x.h"
#include"stdarg.h"
#include "string.h"
#include "stdio.h"
#include "delay.h"

char USART3_RX_STA = 0;            //定义一个变量 0：表示接收未完成 1：表示接收完成
char USART3_RX_Flag =0;
unsigned int Usart3_RxCounter = 0;      //定义一个变量，记录串口3总共接收了多少字节的数据
extern char USART3_RX_BUF[USART3_RXBUFF_SIZE]; //保留旧缓冲定义（main.c 中），不再用于收数

extern char USART3_RX_BUF_BK[USART3_RXBUFF_SIZE]; //保留旧缓冲定义（main.c 中），不再用于收数
extern u16 Uart3_index;
extern u8 Serial0_RxFlag;

/* ============================================================================
 * 2026-11 改造：照搬 7-2(C8T6) 项目的可靠串口3方案
 *   旧方案问题：中断里把字节塞进 USART3_RX_BUF_BK[Uart3_index++]，
 *   并"每收一字节"就置 Serial0_RxFlag=1，主循环处理时机不确定，
 *   一包 MQTT 报文经常被拆成多段处理（碎片化），还会互相清缓冲。
 *
 *   新方案：中断只做一件事 —— 把字节写入环形缓冲区。
 *   主循环通过 usart3_ReadBuf() 成段取走，由 MQTT 层按报文长度
 *   完整拼包后再解析，从根上消灭碎片获取。
 * ==========================================================================*/

/* 环形缓冲区定义 */
u8 USART3_Rx_Ring[USART3_RXBUFF_SIZE];  // USART3接收环形缓冲区
volatile u16 USART3_Rx_Head = 0;        // 读指针（主循环取数位置）
volatile u16 USART3_Rx_Tail = 0;        // 写指针（中断写数位置）

/************************************
									*
	功能：串口3初始化  发送 接收	*
	参数：bound 波特率				*
									*
*************************************/
void usart3_Init(unsigned int bound)
{
    GPIO_InitTypeDef GPIO_InitStructure;     //定义一个设置GPIO功能的变量
	USART_InitTypeDef USART_InitStructure;   //定义一个设置串口功能的变量
	NVIC_InitTypeDef NVIC_InitStructure;     //如果使能接收功能，定义一个设置中断的变量

	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);    //设置中断向量分组

	RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE); //使能串口3时钟
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);  //使能GPIOB时钟
	USART_DeInit(USART3);                                  //串口3寄存器重新设置为默认值
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;              //PB10 TX
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;	       //复用推挽输出
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11;              //PB11 RX
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;  //上拉输入（照搬C8T6，抗干扰比浮空好）
    GPIO_Init(GPIOB, &GPIO_InitStructure);

	USART_InitStructure.USART_BaudRate = bound;                                 //波特率设置
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;                 //8个数据位
	USART_InitStructure.USART_StopBits = USART_StopBits_1;                      //1个停止位
	USART_InitStructure.USART_Parity = USART_Parity_No;                         //无奇偶校验位
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;	           //收发模式

    USART_Init(USART3, &USART_InitStructure);                                  //设置串口3

	USART_ClearFlag(USART3, USART_FLAG_RXNE);	              //清除接收标志位
	USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);            //开启接收中断
    NVIC_InitStructure.NVIC_IRQChannel = USART3_IRQn;         //设置串口3中断
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1; //抢占优先级1（照搬C8T6，收包优先级高于普通任务）
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;		  //子优先级0
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;			  //中断通道使能
	NVIC_Init(&NVIC_InitStructure);	                          //设置串口3中断

	USART_Cmd(USART3, ENABLE);
}

/****************************************************
													*
	功能：串口3打印函数								*
	参数：char* fmt,...  格式化输出字符串和参数		*
													*
*****************************************************/
__align(8) char USART3_TxBuff[USART3_TXBUFF_SIZE];

void usart3_printf(char* fmt, ...)
{
	unsigned int i, length;

	va_list ap;
	va_start(ap, fmt);
	vsprintf(USART3_TxBuff, fmt, ap);
	va_end(ap);

	length=strlen((const char*)USART3_TxBuff);
	while((USART3->SR&0X40) == 0);
	for(i = 0; i < length; i++)
	{
		USART3->DR = USART3_TxBuff[i];
		while((USART3->SR&0X40) == 0);
	}
}

/************************************
									*
	功能：串口3接收中断深入（环形缓冲版）*
									*
*************************************/
void USART3_IRQHandler(void)                	//串口3中断服务程序
{
	u8 Res;

	if(USART_GetITStatus(USART3, USART_IT_RXNE) != RESET)  //接收中断
	{
		Res = USART_ReceiveData(USART3);	//读取接收到的数据

		/* 只写环形缓冲区，不做任何标志位/主循环联动，
		 * 这是 C8T6 程序"成段获取不碎片化"的关键 */
		USART3_Rx_Ring[USART3_Rx_Tail] = Res;
		USART3_Rx_Tail = (USART3_Rx_Tail + 1) % USART3_RXBUFF_SIZE;

		USART_ClearITPendingBit(USART3, USART_IT_RXNE); //清除中断标志
	}
}

/**
  * @brief  从USART3环形缓冲区读取数据（成段取走，绝不丢序）
  * @param  buf: 存储读取数据的缓存
  * @param  max_len: 最大读取长度
  * @retval 实际读取长度
  */
u16 usart3_ReadBuf(u8 *buf, u16 max_len)
{
    u16 read_len = 0;
    if(buf == NULL || max_len == 0) return 0;
    // 当缓冲区不为空，且未达到最大读取长度时读取
    while (USART3_Rx_Head != USART3_Rx_Tail && read_len < max_len)
    {
        buf[read_len++] = USART3_Rx_Ring[USART3_Rx_Head];
        USART3_Rx_Head = (USART3_Rx_Head + 1) % USART3_RXBUFF_SIZE;
    }
    return read_len;
}

/**
  * @brief  清空USART3接收环形缓冲区
  * @note   关闭中断后清空，防止清空时收到新数据造成指针错位
  */
void usart3_ClearRxBuf(void)
{
    USART_ITConfig(USART3, USART_IT_RXNE, DISABLE); //临时关闭接收中断

    USART3_Rx_Head = 0;
    USART3_Rx_Tail = 0;
    memset(USART3_Rx_Ring, 0, USART3_RXBUFF_SIZE);

    USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);  //重新开启接收中断
}

/************************************
									*
	功能：串口3发送函数				*
	参数：data 要发送的数据			*
									*
*************************************/
void usart3_TxData(unsigned char *data)
{
	int	i;
	while((USART3->SR&0X40) == 0);
	for(i = 1; i <= (data[0] * 256 + data[1]); i++)
	{
		USART3->DR = data[i+1];
		while((USART3->SR&0X40) == 0);
	}
}

//串口3发送一个字节
void Usart3_SendByte(u8 val)
{
    /* 改造：去掉原来的 delay_ms(5)。
     * 原来发一个 MQTT 报文要 5ms x 报文长度，一条几百字节的
     * 上报就堵几秒，主循环其它任务全被拖死，也是容易掉线的诱因之一。
     * 现在只等 TXE/TCP 硬件标志，与 C8T6 行为一致。 */
    while (USART_GetFlagStatus(USART3, USART_FLAG_TXE) == RESET); //等发送缓冲空
    USART_SendData(USART3, val);
    while (USART_GetFlagStatus(USART3, USART_FLAG_TC) == RESET);	//等待发送完成
}
//串口3发送一个数据包
void Usart3_SendBuf(u8 *buf,u16 len)
{
    u16 i;
    for(i = 0; i < len; i++)
    {
        while (USART_GetFlagStatus(USART3, USART_FLAG_TXE) == RESET); //等发送缓冲空
        USART_SendData(USART3, buf[i]);
    }
    while (USART_GetFlagStatus(USART3, USART_FLAG_TC) == RESET);      //等最后一字节发完
}

//串口3发送一个字符串
void Usart3_SendString(u8 *str)
{
    if(str == NULL) return;
    Usart3_SendBuf(str, strlen((const char*)str));
}
