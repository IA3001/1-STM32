#ifndef __MQTT_H_
#define __MQTT_H_

#include "sys.h"
#include "stdio.h"

/* 2026-11 改造：照搬 7-2 C8T6 项目接口。
 * 原来的 _mqtt 函数指针结构体（Connect 不等 CONNACK、解析靠固定偏移）
 * 由下面这组直接函数替代，命令按报文长度完整拼包后一次性解析。 */

int      MQTT_Init(void);                    //连接华为云并订阅命令主题（0=成功）
int      MQTT_Publish(char *payload);        //属性上报（QoS0）
int      MQTT_SendPing(void);                //MQTT心跳 PINGREQ
int      MQTT_RecvCmd(char *topic_out, uint16_t topic_max,
                      char *payload_out, uint16_t payload_max); //拉取一条完整云命令
int      MQTT_SendCmdResp(char *request_id, char *result);      //命令响应

#endif
