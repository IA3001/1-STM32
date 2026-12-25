/*****************************************************************************************/
/*  文件名称：wifi.c                                                                     */
/*  功能描述：ESP8266 WIFI模块驱动（照搬 7-2 C8T6 项目可靠方案）                          */
/*            AT指令应答式初始化、TCP连接、透传，支持分包接收自动拼接                     */
/*  通信接口：USART3(PB10_TX/PB11_RX)                                                    */
/*  移植说明：原 ZET6 版本用 FindStr 死等 + 手工延时，AT 响应一旦分包就判定失败；          */
/*            本版本与 C8T6 完全一致：超时循环内持续拼接接收，看到期望串才算成功           */
/*****************************************************************************************/

#include "wifi.h"
#include "usart3.h"
#include "delay.h"
#include "string.h"
#include "stdio.h"

// ===================== WiFi 配置参数（沿用 ZET6 项目原热点） =====================
#define WIFI_SSID            "HONOR"                  // WiFi名称（热点名称）
#define WIFI_PWD             "12345678"          // WiFi密码
#define MQTT_BROKER_IP       "117.78.5.125"        // 华为云MQTT服务器IP
#define MQTT_BROKER_PORT     1883                  // MQTT标准端口

// ===================== 内部函数声明（不对外提供接口） =====================
static int  wifi_SendATCmd(char *cmd, char *resp, uint32_t timeout);  // 发送AT指令并等待响应
static void wifi_ClearRxBuffer(void);                                 // 清空串口3接收缓冲区

/**
  * @brief  WIFI模块初始化函数（入口函数）
  * @param  无
  * @retval 0-成功  -1-失败
  * @note   完成模块检测、关闭回显、设置模式、连接WiFi、建立TCP连接、进入透传
  */
int WIFI_Init(void)
{
    int ret = 0;
    char connect_cmd[64] = {0};   // 存储WiFi连接AT指令
    char tcp_cmd[64] = {0};       // 存储TCP连接AT指令

    /* 硬件复位ESP8266（本板 EN/复位脚在 PA4，原工程即有此操作，保留） */
    GPIO_ResetBits(GPIOA, GPIO_Pin_4);
    delay_ms(100);
    GPIO_SetBits(GPIOA, GPIO_Pin_4);
    delay_ms(500);

    WIFI_Deinit();                // 先退出可能残留的透传模式
    delay_ms(500);

    // 1. 发送AT测试指令，检查模块是否响应
    ret = wifi_SendATCmd("AT\r\n", "OK", 1000);
    if(ret != 0) {
        printf("WiFi module no response!\r\n");
        return -1;
    }

    // 2. 关闭AT指令回显（避免接收数据混乱，关键配置）
    ret = wifi_SendATCmd("ATE0\r\n", "OK", 1000);
    if(ret != 0) {
        printf("WiFi ATE0 failed!\r\n");
        return -1;
    }

    // 3. 设置WiFi模式为Station模式（客户端模式，连接路由器）
    ret = wifi_SendATCmd("AT+CWMODE=1\r\n", "OK", 2000);
    if(ret != 0) {
        printf("WiFi CWMODE failed!\r\n");
        return -1;
    }

    // 4. 设置单连接模式（仅建立一个TCP连接）
    ret = wifi_SendATCmd("AT+CIPMUX=0\r\n", "OK", 2000);
    if(ret != 0) {
        printf("WiFi CIPMUX failed!\r\n");
        return -1;
    }

    // 5. 先扫描周边热点，串口日志可确认 ESP8266 是否能看到目标 SSID
    //    CWLAP 扫描可能耗时较长，因此给 20 秒；无论扫描是否成功都继续尝试连接
    ret = wifi_SendATCmd("AT+CWLAP\r\n", "OK", 20000);
    if(ret != 0) {
        printf("WiFi scan did not finish; continue with join test.\r\n");
    }

    // 6. 组装WiFi连接指令并发送，等待获取IP
    snprintf(connect_cmd, sizeof(connect_cmd), "AT+CWJAP=\"%s\",\"%s\"\r\n", WIFI_SSID, WIFI_PWD);
    {
        int tries;
        for(tries = 0; tries < 4; tries++)
        {
            ret = wifi_SendATCmd(connect_cmd, "WIFI GOT IP", 15000);
            if(ret == 0) break;
            printf("WiFi join failed, retry %d/4 ...\r\n", tries + 1);
            delay_ms(1000);
        }
        if(ret != 0) {
            printf("WiFi join finally failed! Check: AP must be 2.4GHz, SSID/PWD correct.\r\n");
            return -1;
        }
    }

    delay_ms(1500);

    // 6. 组装TCP指令，连接MQTT服务器
    snprintf(tcp_cmd, sizeof(tcp_cmd), "AT+CIPSTART=\"TCP\",\"%s\",%d\r\n", MQTT_BROKER_IP, MQTT_BROKER_PORT);
    ret = wifi_SendATCmd(tcp_cmd, "CONNECT", 15000);
    if(ret != 0) {
        printf("WiFi TCP connect failed!\r\n");
        return -1;
    }

    // 7. 设置为透传模式（数据直接转发，无需指定长度）
    ret = wifi_SendATCmd("AT+CIPMODE=1\r\n", "OK", 2000);
    if(ret != 0) {
        printf("WiFi transparent mode failed!\r\n");
        return -1;
    }
    delay_ms(500);

    // 8. 进入透传发送状态
    ret = wifi_SendATCmd("AT+CIPSEND\r\n", ">", 3000);
    if(ret != 0) {
        printf("WiFi transparent send mode failed!\r\n");
        return -1;
    }

    printf("WiFi initialization successful for all!\r\n");
    return 0;
}

/**
  * @brief  WIFI发送数据（透传模式）
  */
void WIFI_SendData(uint8_t *data, uint16_t len)
{
    if(data == NULL || len == 0) return;
    Usart3_SendBuf(data, len);  // 通过串口3发送
}

/**
  * @brief  WIFI读取接收数据
  */
uint16_t WIFI_ReadData(uint8_t *buf, uint16_t max_len)
{
    if(buf == NULL || max_len == 0) return 0;
    return usart3_ReadBuf(buf, max_len);
}

/**
  * @brief  WIFI模块复位/退出透传模式
  * @note   发送 +++ 退出透传，恢复AT指令模式
  */
void WIFI_Deinit(void)
{
    delay_ms(100);
    Usart3_SendString((u8*)"+++");  // 退出透传模式
    delay_ms(100);
    wifi_ClearRxBuffer();           // 清空接收缓存
    wifi_SendATCmd("AT\r\n", "OK", 1000);
    wifi_SendATCmd("AT+CIPMODE=0\r\n", "OK", 2000);  // 关闭透传
}

/**
  * @brief  发送AT指令并等待指定响应（核心函数，与C8T6版本一致）
  * @param  cmd-AT指令内容  resp-期待响应字符串  timeout-超时时间(ms)
  * @retval 0-成功  -1-失败/超时
  * @note   支持分包接收、自动拼接、错误检测、TCP连接兼容处理
  */
static int wifi_SendATCmd(char *cmd, char *resp, uint32_t timeout)
{
    uint8_t rx_buf[512] = {0};  // 完整数据接收缓冲区
    uint16_t total_len = 0;     // 已接收总长度
    uint32_t wait = 0;          // 超时计时

    // 打印发送的指令（过滤换行符，方便调试）
    char temp_cmd[128];
    strncpy(temp_cmd, cmd, sizeof(temp_cmd)-1);
    temp_cmd[sizeof(temp_cmd)-1] = '\0';
    {
        int i;
        for(i=0; i<(int)strlen(temp_cmd); i++){
            if(temp_cmd[i]=='\r' || temp_cmd[i]=='\n'){
                temp_cmd[i] = '\0';
                break;
            }
        }
    }
    // CWJAP 指令带有热点密码，串口调试日志中将其隐藏
    if(strncmp(temp_cmd, "AT+CWJAP=", 9) == 0) {
        printf("\r\n[AT_SEND]-> AT+CWJAP=\"%s\",\"<hidden>\"  (Timeout:%dms)\r\n", WIFI_SSID, timeout);
    } else {
        printf("\r\n[AT_SEND]-> %s  (Timeout:%dms)\r\n", temp_cmd, timeout);
    }

    wifi_ClearRxBuffer();       // 清空缓存
    Usart3_SendString((u8*)cmd); // 发送AT指令

    // 等待响应
    while (wait < timeout)
    {
        uint8_t temp_buf[128];
        uint16_t rx_len = usart3_ReadBuf(temp_buf, sizeof(temp_buf)-1);

        if (rx_len > 0)
        {
            // 当前分包也补终止符；扫描列表较长时，最终 OK 可能已超出累计缓冲区
            temp_buf[rx_len] = '\0';

            // 拼接分包数据（解决串口数据分段接收问题）
            if(total_len + rx_len < sizeof(rx_buf)-1)
            {
                memcpy(&rx_buf[total_len], temp_buf, rx_len);
                total_len += rx_len;
                rx_buf[total_len] = '\0';
            }

            printf("[AT_RECV] <- %s\r\n", rx_buf);

            // 匹配累计数据或当前分包，兼容较长的 CWLAP 扫描结果
            if(strstr((char*)rx_buf, resp) != NULL || strstr((char*)temp_buf, resp) != NULL)
            {
                printf("[AT_OK] Match: %s\r\n", resp);
                wifi_ClearRxBuffer();
                return 0;
            }

            // 特殊处理：TCP连接同时支持 OK / CONNECT 两种响应
            if(strstr(resp, "CONNECT") != NULL && strstr((char*)rx_buf, "OK") != NULL)
            {
                printf("[AT_OK] TCP Connect Success!\r\n");
                wifi_ClearRxBuffer();
                return 0;
            }

            // 模块返回错误指令
            if(strstr((char*)rx_buf, "ERROR") != NULL)
            {
                printf("[AT_ERROR] Module Error\r\n");
                return -1;
            }

            // 模块返回 FAIL（如 CWJAP 连接失败 +CWJAP:x / FAIL），立即判失败
            if(strstr(resp, "FAIL") == NULL && strstr((char*)rx_buf, "FAIL") != NULL)
            {
                printf("[AT_FAIL] Operation failed\r\n");
                return -1;
            }
        }

        delay_ms(5);
        wait += 5;
    }

    printf("[AT_TIMEOUT] No response\r\n");
    return -1;
}

/**
  * @brief  清空WIFI接收缓冲区
  */
static void wifi_ClearRxBuffer(void)
{
    usart3_ClearRxBuf();
    delay_ms(10);
}
