/* ==========================================================================
   本文件已废弃（2026-11-03），请勿再加入 Keil 工程
   --------------------------------------------------------------------------
   原因：
     1) 本文件与 TIMER3/timer3.c 里各有一份 TIM5_Init + TIM5_IRQHandler，
        两份同名实现，同时编译必然 "symbol multiply defined"；
     2) 工程真正用的是 timer3.c 那份，而 main() 里 TIM5_Init(9999,7199)
        被注释掉了，只留了一句 TIM_Cmd(TIM5, ENABLE) —— 但 TIM5 的 RCC 时钟
        只在 TIM5_Init 里打开，所以那句 TIM_Cmd 对没时钟的外设等于空操作，
        定时器永远不计数，中断永远不触发，属死代码；
     3) 定时上报已经由 main() 主循环的 timeCount 统一完成。
   下面整段用 #if 0 包住，万一手滑加进工程，也只会编译出一个空目标文件，
   不会和 timer3.c 撞车。要恢复 TIM5 请先删掉这行 #if 0 和末尾的 #endif。
   ========================================================================== */
#if 0
#include "timer5.h"
#include "led.h"
#include "main.h"
#include "mqtt.h"

/********************
①能定时器时钟。
RCC_APB1PeriphClockCmd();
②  初始化定时器，配置ARR,PSC。
TIM_TimeBaseInit();
③开启定时器中断，配置NVIC。
void TIM_ITConfig();
NVIC_Init();
④使能定时器。
TIM_Cmd();
⑥编写中断服务函数。
TIMx_IRQHandler();
*****************/
u8 heart=0;

void TIM5_Init(u16 arr,u16 psc)
{
	TIM_TimeBaseInitTypeDef  TIM_TimeBaseStructure;
	NVIC_InitTypeDef NVIC_InitStruct;
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM5, ENABLE); //时钟使能
	
	TIM_TimeBaseStructure.TIM_Period = arr; //设置在下一个更新事件装入活动的自动重装载寄存器周期的值	 计数到5000为500ms
	TIM_TimeBaseStructure.TIM_Prescaler =psc; //设置用来作为TIMx时钟频率除数的预分频值  10Khz的计数频率  
	TIM_TimeBaseStructure.TIM_ClockDivision = 0; //设置时钟分割:TDTS = Tck_tim
	TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;  //TIM向上计数模式
	TIM_TimeBaseInit(TIM5, &TIM_TimeBaseStructure); //根据TIM_TimeBaseInitStruct中指定的参数初始化TIMx的时间基数单位
 
	TIM_ITConfig(TIM5,TIM_IT_Update,ENABLE);
	
  NVIC_PriorityGroupConfig( NVIC_PriorityGroup_2);
	
	NVIC_InitStruct.NVIC_IRQChannel=TIM5_IRQn;
	NVIC_InitStruct.NVIC_IRQChannelCmd=ENABLE;
	NVIC_InitStruct.NVIC_IRQChannelPreemptionPriority=1;
	NVIC_InitStruct.NVIC_IRQChannelSubPriority=1;
  NVIC_Init(&NVIC_InitStruct);		
	
	

	TIM_Cmd(TIM5, ENABLE);  //使能TIMx外设
	
}

void TIM5_IRQHandler(void)   //TIM3中断
{
////	if(TIM_GetITStatus(TIM4,TIM_IT_Update)==SET)//溢出中断
////	{
////		usmart_dev.scan();	//执行usmart扫描	
////		TIM_SetCounter(TIM4,0);		//清空定时器的CNT
////		TIM_SetAutoreload(TIM4,100);//恢复原来的设置		    				   				     	    	
////	}				   
////	TIM_ClearITPendingBit(TIM4,TIM_IT_Update);  //清除中断标志位    
	
	if (TIM_GetITStatus(TIM5, TIM_IT_Update) != RESET) //检查指定的TIM中断发生与否:TIM 中断源 
		{
			
//			//LED_GPIO_Turn();
//			TIM_SetCounter(TIM5,0);		//清空定时器的CNT
//			//TIM_SetAutoreload(TIM5,100);//恢复原来的设置		  
//			//sprintf("%s","nfjdfk");
//      
			TIM_ClearITPendingBit(TIM5, TIM_IT_Update);  //清除TIMx的中断待处理位:TIM 中断源 
			
			heart++;
			if(heart>=10) //1分钟时间，发送一个心跳
			{
				heart=0;
				_mqtt.SendHeart();
			}
			
			
			GetSensorData();
			Setup_JSON_Tree_JX();	
			_mqtt.PublishData(MQTT_PUBLISH_TOPIC,A_JSON_Tree,0);
		}
}




#endif  /* 废弃文件，末尾守卫 */
