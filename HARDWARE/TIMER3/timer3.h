#ifndef __TIMER3_H__
#define __TIMER3_H__

#include "stm32f10X.h"

void TIM3_Init(u16 arr,u16 psc);

/* 2026-11-03：原 TIM5_Init 声明已删除（TIM5 从未真正初始化的死代码）。
   定时上报由 main() 主循环的 timeCount 统一负责。 */
#endif
