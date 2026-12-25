#ifndef __MAIN_H
#define __MAIN_H	 
#include "sys.h"

u8 parseCanValue(u8 *buf,u32 StdId);
void CarCtrl_Update(void);
void Beep_Start(u8 times);
void Beep_Task(void);
void MQTT_report(void);

#endif

