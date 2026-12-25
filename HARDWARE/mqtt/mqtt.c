/*****************************************************************************************/
/*  文件名称：mqtt.c                                                                     */
/*  功能描述：MQTT 3.1.1 协议驱动（照搬 7-2 C8T6 项目可靠方案），对接华为云物联网平台     */
/*  通信接口：WiFi -> USART3 透传通信                                                    */
/*  移植说明：原 ZET6 版本 MQTT Connect 不等 CONNACK、Subscribe 靠运气，命令解析按        */
/*            USART3_RX_BUF_BK 固定偏移砍字节，经常碎片化。本版本与 C8T6 完全一致：        */
/*            自建 MQTT 报文 + 等待应答 + 累积缓冲按报文长度完整拼包后一次性解析           */
/*****************************************************************************************/
#include "mqtt.h"
#include "wifi.h"
#include "usart3.h"
#include "string.h"
#include "stdio.h"
#include "delay.h"
#include "sys.h"

// ===================== MQTT 平台配置参数（ZET6 汽车 HMI 设备，沿用原三元组） =====================
#define MQTT_CLIENT_ID       "6b2564397f2e6c302fb7f819_7890_0_0_2026121816"  // 设备ID
#define MQTT_USERNAME        "6b2564397f2e6c302fb7f819_7890"                  // 用户名
#define MQTT_PASSWORD        "6db1680f3d884b033d310e04531514f8c1540d261d95aaf1d6d75d362f79a89f" // 密码
#define MQTT_KEEP_ALIVE      60                  // 心跳保活时间（秒）
#define MQTT_QOS             0                   // 消息服务质量（0=最多一次）

// 华为云 MQTT 主题配置（沿用 ZET6 设备 SmtHMI）
#define MQTT_PUB_TOPIC       "$oc/devices/6b2564397f2e6c302fb7f819_7890/sys/properties/report"       // 属性上报主题
#define MQTT_SUB_TOPIC       "$oc/devices/6b2564397f2e6c302fb7f819_7890/sys/commands/#"             // 命令下发订阅主题
#define MQTT_CMD_RESP_TOPIC  "$oc/devices/6b2564397f2e6c302fb7f819_7890/sys/commands/response/request_id=" // 命令响应主题

// ===================== MQTT 协议全局变量 =====================
static uint16_t mqtt_pkt_id = 1;      // MQTT 报文ID（每发一条自增）
static uint8_t  mqtt_connected = 0;   // MQTT 连接状态：0=未连接 1=已连接

// 高低字节拆分宏
#define BYTEA(x) ((x) >> 8)
#define BYTEB(x) ((x) & 0xFF)

/**
  * @brief  MQTT 剩余长度解码
  */
static uint8_t mqtt_DecodeRemainingLength(uint8_t *buf, uint32_t *len)
{
    uint8_t i = 0;
    uint8_t byte;

    *len = 0;
    do {
        byte = buf[i];
        *len += (byte & 0x7F) << (7 * i);
        i++;
    } while ((byte & 0x80) != 0 && i < 4);
    return i;
}

/**
  * @brief  构建 MQTT 连接报文 CONNECT
  */
static uint16_t mqtt_BuildConnectPacket(uint8_t *buf)
{
    uint16_t pos = 0;
    uint32_t DataLen = 0;
    uint16_t client_id_len = 0, username_len = 0, password_len = 0;

    // 获取各字段长度
    client_id_len = strlen(MQTT_CLIENT_ID);
    username_len = strlen(MQTT_USERNAME);
    password_len = strlen(MQTT_PASSWORD);

    // 计算总长度：可变头(10) + 负载
    DataLen = 10 + (client_id_len + 2) + (username_len + 2) + (password_len + 2);

    // 固定头：CONNECT = 0x10
    buf[pos++] = 0x10;

    // 编码剩余长度
    do {
        uint8_t encodedByte = DataLen % 128;
        DataLen = DataLen / 128;
        if (DataLen > 0) {
            encodedByte |= 0x80;
        }
        buf[pos++] = encodedByte;
    } while (DataLen > 0);

    // 协议名 MQTT
    buf[pos++] = 0x00;
    buf[pos++] = 0x04;
    buf[pos++] = 'M';
    buf[pos++] = 'Q';
    buf[pos++] = 'T';
    buf[pos++] = 'T';

    // 协议版本 3.1.1 = 0x04
    buf[pos++] = 0x04;

    // 连接标志：用户名+密码+清理会话 0xC2
    buf[pos++] = 0xC2;

    // 保活时间
    buf[pos++] = 0x00;
    buf[pos++] = MQTT_KEEP_ALIVE;

    // 设备ID
    buf[pos++] = (client_id_len >> 8) & 0xFF;
    buf[pos++] = client_id_len & 0xFF;
    memcpy(&buf[pos], MQTT_CLIENT_ID, client_id_len);
    pos += client_id_len;

    // 用户名
    buf[pos++] = (username_len >> 8) & 0xFF;
    buf[pos++] = username_len & 0xFF;
    memcpy(&buf[pos], MQTT_USERNAME, username_len);
    pos += username_len;

    // 密码
    buf[pos++] = (password_len >> 8) & 0xFF;
    buf[pos++] = password_len & 0xFF;
    memcpy(&buf[pos], MQTT_PASSWORD, password_len);
    pos += password_len;

    return pos;
}

/**
  * @brief  构建 MQTT 订阅报文 SUBSCRIBE
  */
static uint16_t mqtt_BuildSubscribePacket(uint8_t *buf, char *topic, uint8_t whether)
{
    uint16_t pos = 0;
    uint32_t DataLen = 0;
    uint16_t topic_len = 0;

    memset(buf, 0, 256);
    topic_len = strlen(topic);
    DataLen = 2 + (topic_len + 2) + (whether ? 1 : 0);

    // 订阅/取消订阅 固定头
    if (whether) {
        buf[pos++] = 0x82;
    } else {
        buf[pos++] = 0xA2;
    }

    // 剩余长度编码
    do {
        uint8_t encodedByte = DataLen % 128;
        DataLen = DataLen / 128;
        if (DataLen > 0) {
            encodedByte |= 0x80;
        }
        buf[pos++] = encodedByte;
    } while (DataLen > 0);

    // 报文ID
    buf[pos++] = (mqtt_pkt_id >> 8) & 0xFF;
    buf[pos++] = mqtt_pkt_id & 0xFF;
    mqtt_pkt_id++;

    // 主题
    buf[pos++] = (topic_len >> 8) & 0xFF;
    buf[pos++] = topic_len & 0xFF;
    memcpy(&buf[pos], topic, topic_len);
    pos += topic_len;

    // QoS等级
    if (whether) {
        buf[pos++] = MQTT_QOS;
    }

    return pos;
}

/**
  * @brief  构建 MQTT 发布报文 PUBLISH（QoS=0）
  */
static uint16_t mqtt_BuildPublishPacket(uint8_t *buf, char *topic, char *payload)
{
    uint16_t pos = 0;
    uint32_t remaining_len;
    uint16_t topic_len = strlen(topic);
    uint16_t payload_len = strlen(payload);

    memset(buf, 0, 256);

    // Calculate remaining length
    remaining_len = 2 + topic_len + payload_len;

    // Fixed header: 0x30 = PUBLISH, QoS 0
    buf[pos++] = 0x30;

    // Encode remaining length
    do
    {
        buf[pos] = remaining_len & 0x7F;
        remaining_len >>= 7;
        if (remaining_len > 0)
        {
            buf[pos] |= 0x80;
        }
        pos++;
    } while (remaining_len > 0);

    // Topic length (2 bytes, big-endian)
    buf[pos++] = (topic_len >> 8) & 0xFF;
    buf[pos++] = topic_len & 0xFF;

    // Topic content
    memcpy(&buf[pos], topic, topic_len);
    pos += topic_len;

    // Payload content
    memcpy(&buf[pos], payload, payload_len);
    pos += payload_len;

    return pos;
}

/**
  * @brief  构建 MQTT 心跳报文 PINGREQ
  */
static uint16_t mqtt_BuildPingreqPacket(uint8_t *buf)
{
    buf[0] = 0xC0;
    buf[1] = 0x00;
    return 2;
}

/* CONNACK and the SUBACK for one topic have a one-byte Remaining Length. */
static int mqtt_WaitAck(uint8_t packet_type, uint8_t *body, uint8_t body_len,
                        uint32_t timeout_ms, const char *name)
{
    uint32_t elapsed_ms = 0;
    uint32_t bytes_read = 0;
    uint8_t received = 0;
    uint8_t byte;

    for (;;)
    {
        /* Stop at the ACK boundary so the next packet stays in the UART ring. */
        while (WIFI_ReadData(&byte, 1) == 1)
        {
            bytes_read++;
            if (received == 0)
            {
                if (byte == packet_type) received = 1;
            }
            else if (received == 1)
            {
                if (byte == body_len) received = 2;
                else received = (byte == packet_type) ? 1 : 0;
            }
            else
            {
                body[received - 2] = byte;
                received++;
                if (received == body_len + 2) return 0;
            }
        }

        if (elapsed_ms >= timeout_ms) break;
        delay_ms(10);
        elapsed_ms += 10;
    }

    printf("[MQTT] %s timeout after %lu ms (USART3 rx=%lu bytes)\r\n",
           name, (unsigned long)elapsed_ms, (unsigned long)bytes_read);
    return -1;
}

static int mqtt_WaitConnAck(uint32_t timeout_ms)
{
    uint8_t body[2];

    if (mqtt_WaitAck(0x20, body, sizeof(body), timeout_ms, "CONNACK") != 0)
    {
        return -1;
    }
    if (body[1] != 0)
    {
        printf("[MQTT] CONNACK rejected rc=%u\r\n", (unsigned)body[1]);
        return -1;
    }

    mqtt_connected = 1;
    printf("[MQTT] CONNACK rc=0\r\n");
    return 0;
}

static int mqtt_WaitSubAck(uint32_t timeout_ms, uint16_t expected_id)
{
    uint8_t body[3];
    uint16_t packet_id;

    if (mqtt_WaitAck(0x90, body, sizeof(body), timeout_ms, "SUBACK") != 0)
    {
        return -1;
    }
    packet_id = ((uint16_t)body[0] << 8) | body[1];
    if (packet_id != expected_id || body[2] != MQTT_QOS)
    {
        printf("[MQTT] SUBACK rejected id=%u expected=%u rc=0x%02X\r\n",
               (unsigned)packet_id, (unsigned)expected_id, (unsigned)body[2]);
        return -1;
    }

    return 0;
}

/**
  * @brief  MQTT 初始化（连接云平台 + 订阅命令）
  * @retval 0=成功 负数=失败
  */
int MQTT_Init(void)
{
    uint8_t mqtt_buf[1024] = {0};
    uint16_t pkt_len = 0;
    uint16_t sub_packet_id;

    mqtt_connected = 0;

    // 1. 发送连接包
    pkt_len = mqtt_BuildConnectPacket(mqtt_buf);
    WIFI_SendData(mqtt_buf, pkt_len);
    printf("Send MQTT connect packet length:%d\r\n", pkt_len);

    // 2. 等待连接成功
    if (mqtt_WaitConnAck(5000) != 0)
    {
        printf("MQTT connect to Huawei Cloud failed!\r\n");
        return -1;
    }
    printf("MQTT connect to Huawei Cloud succeeded!\r\n");

    // 3. 订阅命令主题
    memset(mqtt_buf, 0, sizeof(mqtt_buf));
    sub_packet_id = mqtt_pkt_id;
    pkt_len = mqtt_BuildSubscribePacket(mqtt_buf, MQTT_SUB_TOPIC, 1);
    WIFI_SendData(mqtt_buf, pkt_len);
    printf("Send MQTT subscribe packet, length:%d\r\n", pkt_len);

    // 4. 等待订阅应答
    if (mqtt_WaitSubAck(3000, sub_packet_id) != 0)
    {
        printf("MQTT subscribe topic failed!\r\n");
        return -2;
    }
    printf("MQTT subscribe command topic succeeded!\r\n");

    return 0;
}

/**
  * @brief  MQTT 发布数据（属性上报）
  * @param  payload: JSON格式数据
  * @retval 0=成功 -1=未连接
  */
int MQTT_Publish(char *payload)
{
    uint8_t mqtt_buf[1024] = {0};
    uint16_t pkt_len = 0;

    if (!mqtt_connected)
    {
        printf("MQTT not connected, publish failed!\r\n");
        return -1;
    }

    pkt_len = mqtt_BuildPublishPacket(mqtt_buf, MQTT_PUB_TOPIC, payload);
    WIFI_SendData(mqtt_buf, pkt_len);

    return 0;
}

/**
  * @brief  发送MQTT心跳包，保持连接
  * @retval 0=成功 -1=未连接
  */
int MQTT_SendPing(void)
{
    uint8_t mqtt_buf[4] = {0};
    uint16_t pkt_len = 0;

    if (!mqtt_connected)
    {
        return -1;
    }

    pkt_len = mqtt_BuildPingreqPacket(mqtt_buf);
    WIFI_SendData(mqtt_buf, pkt_len);
    return 0;
}

/* ================== Command stream accumulate buffer ==================
 * ESP8266 transparent mode delivers MQTT packets as a byte stream,
 * fragments may arrive across multiple main-loop iterations.
 * Fragments are accumulated here; a packet is parsed ONLY when the
 * whole packet (fixed header + remaining length + topic + payload)
 * is complete, then it is consumed from the buffer.
 * ==================================================================== */
#define MQTT_ACC_BUF_SIZE  512
static uint8_t  mqtt_acc_buf[MQTT_ACC_BUF_SIZE];  // accumulate buffer
static uint16_t mqtt_acc_len = 0;                 // bytes in accumulate buffer

/**
  * @brief  Pull one complete cloud command (PUBLISH packet) from the stream
  * @param  topic_out:   output topic string buffer
  * @param  topic_max:   topic buffer size
  * @param  payload_out: output payload(JSON) string buffer
  * @param  payload_max: payload buffer size
  * @retval >0: payload length (one complete command ready)
  *         0 : packet not complete yet, keep waiting (buffer NOT cleared)
  * @note   Huawei command format: 0x30 + remaining-length(varint) +
  *         2-byte topic len + topic + payload. The remaining-length field
  *         gives the total packet size, so we know exactly when the first
  *         command is "full" and can parse & execute it immediately.
  */
int MQTT_RecvCmd(char *topic_out, uint16_t topic_max, char *payload_out, uint16_t payload_max)
{
    uint8_t  tmp[128];
    uint16_t n;
    uint32_t rem_len = 0;
    uint8_t  rem_bytes = 0;
    uint16_t topic_len = 0;
    uint16_t payload_len = 0;
    uint16_t pos = 0;
    uint16_t total_len = 0;
    uint16_t space = 0;

    if (topic_out == NULL || payload_out == NULL) return 0;

    // 1. Append whatever arrived this round into the accumulate buffer
    //    (fragments are NEVER dropped or mis-aligned here)
    while ((n = usart3_ReadBuf(tmp, sizeof(tmp))) > 0)
    {
        space = MQTT_ACC_BUF_SIZE - 1 - mqtt_acc_len;
        if (n > space) n = space;   // only drop the overflow tail
        if (n == 0) break;
        memcpy(&mqtt_acc_buf[mqtt_acc_len], tmp, n);
        mqtt_acc_len += n;
    }

resync:
    // 2. Drop garbage before packet header (AT echoes, PINGRESP etc.)
    while (mqtt_acc_len > 0 && (mqtt_acc_buf[0] & 0xF0) != 0x30)
    {
        if (mqtt_acc_buf[0] == 0xD0 && mqtt_acc_len >= 2)
        {   // PINGRESP (0xD0 0x00): consume the whole 2-byte packet
            memmove(mqtt_acc_buf, &mqtt_acc_buf[2], mqtt_acc_len - 2);
            mqtt_acc_len -= 2;
        }
        else
        {   // unknown byte, skip 1 and retry
            memmove(mqtt_acc_buf, &mqtt_acc_buf[1], mqtt_acc_len - 1);
            mqtt_acc_len--;
        }
    }

    if (mqtt_acc_len < 2) return 0;   // not even the remaining-length byte yet

    // 3. Decode remaining length -> total packet length
    rem_bytes = mqtt_DecodeRemainingLength(&mqtt_acc_buf[1], &rem_len);
    total_len = 1 + rem_bytes + (uint16_t)rem_len;

    if (total_len > MQTT_ACC_BUF_SIZE - 1)
    {   // invalid length, reset buffer to avoid endless accumulation
        mqtt_acc_len = 0;
        return 0;
    }

    // 4. Packet NOT full yet -> do nothing, keep fragments for next round.
    //    (Core fix: no parse, no clear, fragments stay aligned)
    if (mqtt_acc_len < total_len) return 0;

    // 5. First command is FULL -> parse it right now
    pos = 1 + rem_bytes;
    topic_len = (mqtt_acc_buf[pos] << 8) | mqtt_acc_buf[pos + 1];
    pos += 2;

    if (topic_len >= topic_max) topic_len = topic_max - 1;
    memcpy(topic_out, &mqtt_acc_buf[pos], topic_len);
    topic_out[topic_len] = '\0';
    pos += topic_len;

    payload_len = total_len - pos;
    if (payload_len >= payload_max) payload_len = payload_max - 1;
    memcpy(payload_out, &mqtt_acc_buf[pos], payload_len);
    payload_out[payload_len] = '\0';

    // 6. Consume this packet, leftover bytes stay for the next packet
    mqtt_acc_len -= total_len;
    if (mqtt_acc_len > 0)
    {
        memmove(mqtt_acc_buf, &mqtt_acc_buf[total_len], mqtt_acc_len);
    }

    return payload_len;
}

/**
  * @brief  发送命令响应给云平台
  * @param  request_id: 命令ID（从命令 topic 中 request_id= 后取）
  * @param  result: success / fail
  * @retval 0=成功
  */
int MQTT_SendCmdResp(char *request_id, char *result)
{
    char resp_topic[160] = {0};    // Response topic buffer
    char resp_payload[96] = {0};   // Response payload buffer
    uint8_t mqtt_buf[256] = {0};   // MQTT message send buffer
    uint16_t pkt_len = 0;          // MQTT packet length

    if (!mqtt_connected)
    {
        return -1;
    }

    // 1. Splice response topic
    snprintf(resp_topic, sizeof(resp_topic), "%s%s", MQTT_CMD_RESP_TOPIC, request_id);
    printf("[CMD RESP] topic: %s\r\n", resp_topic);

    // 2. Build response JSON
    snprintf(resp_payload, sizeof(resp_payload),
             "{\"result_code\":%d,\"response_name\":\"COMMAND_RESPONSE\",\"paras\":{\"result\":\"%s\"}}",
             strcmp(result, "success") == 0 ? 0 : 1, result);

    // 3. Build MQTT publish packet
    pkt_len = mqtt_BuildPublishPacket(mqtt_buf, resp_topic, resp_payload);

    // 4. Send data via WIFI
    WIFI_SendData(mqtt_buf, pkt_len);
    printf("[CMD RESP] sent, request_id:%s\r\n", request_id);

    return 0;
}
