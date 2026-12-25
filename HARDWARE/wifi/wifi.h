#ifndef __WIFI_H
#define __WIFI_H

#include "sys.h"

/*连接服务器宏定义*/
#define TCP "TCP"
#define UDP "UDP"
#define IP  "172.18.227.186"   //wifi的ipv4地址
#define PORT 1883

/* 2026-11 改造：照搬 7-2 C8T6 项目接口，原来的 _net 函数指针结构体
 * 由 main.c 直接调用 WIFI_Init/WIFI_SendData/WIFI_ReadData 替代 */
int      WIFI_Init(void);                                    //AT应答式初始化：检测/关回显/连AP/TCP/透传
void     WIFI_SendData(uint8_t *data, uint16_t len);         //透传发送数据
uint16_t WIFI_ReadData(uint8_t *buf, uint16_t max_len);      //透传读取数据
void     WIFI_Deinit(void);                                  //退出透传/复位模块状态

#endif
