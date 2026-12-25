#include "sys.h"
#include "delay.h"
#include "string.h"
#include <stdlib.h>
#include "main.h"
#include "usart.h" 
#include "usart2.h" 
#include "usart3.h" 
#include "led.h" 		 	 
#include "lcd.h"  
#include "key.h"     
#include "usmart.h" 
#include "usart3.h"
#include "malloc.h"
#include "sdio_sdcard.h"  
#include "w25qxx.h"    
#include "ff.h"  
#include "exfuns.h"   
#include "text.h"
#include "dht11.h"
#include "math.h"
#include "adc.h"
#include "lsens.h"
#include "can.h"
#include "mqtt.h"
#include "wifi.h"
#include "pwm.h"
#include "motor.h"
#include "carrun.h"                // 小车底盘 TB6612 驱动
#include "usart2.h"
#include "timer3.h"
#include "HX711.h"
#include "beep.h"
#include "math.h"

//WIFI配置
//#define WIFI_NAME	            "chengblue"//"YJ"     //wifi名称 
//#define WIFI_PASSWD           "12345678"//"Yj68465117"        //wifi密码
#define MQTT_LEN  		580  	//定义最大接收字节数 600
//#define MQTT_BROKERADDRESS		"117.78.5.125"     //华为wifi地址
//#define MQTT_BROKERADDRESS		"192.168.43.1"     //手机wifi地址
//阿里云服务器的登陆配置
#define MQTT_BROKERADDRESS		"117.78.5.125"//"117.78.5.125"     //wifi地址
//来自开发配置 终端节点MQTT选项中的接入公网
#define MQTT_CLIENTID 			"6b2564397f2e6c302fb7f819_7890_0_0_2026121816"
#define MQTT_USARNAME 			"6b2564397f2e6c302fb7f819_7890"
#define MQTT_PASSWD 			"6db1680f3d884b033d310e04531514f8c1540d261d95aaf1d6d75d362f79a89f"

#define	MQTT_PUBLISH_TOPIC 		"$oc/devices/6b2564397f2e6c302fb7f819_7890/sys/properties/report"  //在头文件中添加订阅和发布的话题
#define MQTT_SUBSCRIBE_TOPIC	"$oc/devices/6b2564397f2e6c302fb7f819_7890/sys/commands/response/request_id="


#define		JSON_Tree_Format	"{ \n "					\
								"\"services\": [{ \n"		\
									"\"service_id\": \"SmartCockpit\", \n"	\
									"\"properties\": { \n"	\
									    "\"Temp\":  \"%s\", \n"	\
											"\"Humi\":  \"%s\", \n"	\
									    "\"Lumi\":  \"%s\", \n"	\
											"\"carSpd\":  \"%s\", \n"	\
											"\"btrNum\":  \"%s\", \n"	\
											"\"doorSt\":  \"%s\", \n"	\
											"\"egnSt\":  \"%s\", \n"	\
											"\"lampSt\":  \"%s\", \n"	\
											"\"elecST\":  \"%s\", \n"	\
											"\"wheelSt\":  \"%s\",\n"    \
											"\"fenDegree\":  \"%s\", \n"	\
											"\"tempDegree\":  \"%s\", \n"	\
											"\"condiStr\":  \"%s\", \n"	\
											"\"demiStr\":  \"%s\", \n"	\
											"\"faceStr\":  \"%s\", \n"	\
											"\"carstaStr\":  \"%s\", \n"	\
											"\"traffic\":  \"%s\" \n"	\
											"}, \n"	\
									"\"event_time\": \"\" \n"	\
									"} \n"	\
									"] \n"	\
								"}\n"
								
#define  RESPONSE_CMD "{\"result_code\": 0,\"response_name\": \"COMMAND_RESPONSE\",\"paras\": {\"result\": \"success\"}}"

#define ROUND_TO_UINT16(x)   ((uint16_t)(x)+0.5)>(x)? ((uint16_t)(x)):((uint16_t)(x)+1) //将浮点数四舍五入，转换为uint16_t
				
static char tempstr[10] = {0}; //存放温度数据 字符串
static char humitystr[10] = {0}; //存放温度数据 字符串
static char lumistr[10] = {0}; //存放亮度数据 字符串
static char carSpeedstr[10] = {0};   //汽车车速数据字符串
static char batternumstr[10] = {0};   //电池容量数据
static char doorStstr[5] = {0};   //汽车门状态
static char enginStstr[5] = {0};   //汽车引擎状态
static char lampStstr[5] = {0};   //汽车大灯状态（与引擎状态分开上报）
static char elecstr[10] = {0};   //百公里耗电数据字符串


static char wheelstr[20] = {0};   //胎压数据字符串

/* 联调计数：rx = 真正被解析掉的 CAN 帧数，eng = 0x0324 到达次数。
 * 两个数一起看就能判断「上位机发得少」还是「车机收不过来」。 */
static u32 canRxTotal = 0;
static u32 canEngTotal = 0;
static char fenDegree[5] = {0};   //风量数据字符串
static char tempDegree[5] = {0};   //冷暖状态数字字符串
static char condiStr[5] = {0};   //空调AC数据
static char demiStr[5] = {0};   //前除雾数据
static char faceStr[5] = {0};   //吹面吹足数据
static char carstaStr[5] = {0};   //Vue3车的事件

static char traffic[10] = {0};   //Vue3车的事件


extern u32 Weight_Maopi;
extern u32 Weight_Shiwu;
extern uint8_t usart_su_TXpacket[14];	//hex数据包接收数组

char mqtt_message[600];
/* 2026-11 WiFi/MQTT 改造（照搬 7-2 C8T6 方案）：
 *  - MQTT_Init/WIFI_Init 来自新 wifi.c / mqtt.c（见函数声明于各自头文件）
 *  - 云命令改由 MQTT_RecvCmd() 按报文长度完整拼包后一次性取出，
 *    再交给 Parse_HuaweiCmd(topic,payload) 解析，不再从
 *    USART3_RX_BUF_BK 固定偏移砍字节（那是碎片命令的根源） */
void Parse_HuaweiCmd(char *topic, char *payload);
u16 getthenumber(char *ptr, u8 len);   //数值解析（照搬C8T6）
void Engine_Apply(u8 on);           //引擎 ON/OFF 唯一入口（0x0324 / 云端都走这里）
void Lamp_Apply(u8 on);            //大灯 ON/OFF 唯一入口，与引擎完全独立

u8 txbuf[MQTT_LEN]={0};
u8 status=0;
u16 Uart3_index=0;

/************************************************
 ALIENTEK精英STM32开发板实验37
 汉字显示 实验 
 技术支持：www.openedv.com
 淘宝店铺：http://eboard.taobao.com 
 关注微信公众平台微信号："正点原子"，免费获取STM32资料。
 广州市星翼电子科技有限公司  
 作者：正点原子 @ALIENTEK
************************************************/

//以下为CAN电脑模拟器所发送的数据变量
/*
引擎	ON;OFF
能量	正常;不足  0x0560
电池	0~100%
车门	开;关
空调	开;关
车速	0-300
百公里油耗	0-60升
故障状态	无；轻；中；重
整车工况能量	待机；驱动；快充；就绪；回收；慢充
环保节能等级	1-7
*/

u8 energy =0; //电池容量计算
u8  doorState =0;//车门状态 0代表关，1代表开
u8  carSpeed =0;//车速，最大为255
static u16 spdRaw=0, spdLast=0xFFFF;  /* 车速显示调试：仅变化时打印 */
u8  engyPer100 =0;//百公里耗电
u8  carON =0;//引擎启动状态（仅由 CAN 0x324 / 云端 Engine 控制，上报 egnSt）
volatile u8 voiceEngineHoldOn = 0; /* 语音启动保持：屏蔽持续的 CAN 0x324 OFF 帧，直到语音关闭 */
u8  LampST=0;//汽车大灯状态 1=开灯 0=关灯（仅由 Light / 语音 0x01,0x02 控制，上报 lampSt）
u8  speedLevel =0;//云端加减速档位 0~10，carSpeed=speedLevel*12
static u8 carReportNow = 0;      // 引擎状态刚变化 -> 主循环本拍立即上报，不等 1s 周期
u8 adcx=0;
u8 canbuf[8]={0}; //can接受缓冲数据 
u8 sendbuf[8]={0}; //can发送缓冲数据 
u8 fengspeeddang=0,condispeeddang=0;
uint8_t humiH,humiL,tempH,tempL;	
u8 Serial0_RxFlag=0,pingFlag=0;

u8 condiON=0,demiON=0,faceON=0,carstatus=0;
/* ===== CAN 控制帧边沿锁存（0x072A/0x072B/0x072F，模拟器 100ms 周期帧）=====
 * 0xFF 哨兵 = 上电未同步：首帧只记录状态，不动作，避免上电误播/误关灯。 */
static u8 canDoorLatch = 0xFF;               /* 0x072A Data[0] bit0~4 车门/后备箱 */
static u8 doorShadow725 = 0;                 /* 0x0725 车门开启提醒位 buf[3].bit1 */
static u8 doorShadow72A = 0;                 /* 0x072A 四门/后备箱任一开 */
static u8 canHeadLatch = 0xFF;               /* 0x072B Data[0] bit2~3 大灯模式 */
static u8 acCanShadow[3] = {0xFF,0xFF,0xFF}; /* 0x072F Data[0..2] 影子 */
int t=1,t1=1,t2=1,t3=1,t4=1,t5=1,var;
/*==================================================================
 * 动力控制状态（0x0728 车辆控制信号 + 0x072C 动力驱动指令）
 *------------------------------------------------------------------
 * 模拟器实际下发情况（CAN数据模拟器 car_control.py / main.py）：
 *   0x0728 Data[3] drive_level = round(车速/120*10)，是车速的派生量，
 *          不是油门 —— 别拿它当动力输入，只作为「挂挡后没踩踏板」的兜底；
 *   0x072C Data[1] accel_pedal 才是真正的加速踏板（拖 50% 车速就 60km/h）；
 *   0x072C Data[2] brake_pedal 真正的制动踏板；
 *   0x072C Data[5] torque_level 会被 _sync_views() 用 车速/12 覆盖，
 *          滑块无效，本实现不依赖它。
 *==================================================================*/
#define CAR_CAN_TIMEOUT   50    /* 50 x 10ms = 500ms 收不到 0x0728/0x072C 就刹车 */
#define CAR_CLOUD_HOLD   3000  /* 云端 CarSpeed 速度源保持 3000 x 10ms = 30s，每次 CarSpeed 命令刷新 */
#define CAR_REV_MAX       60    /* 倒车最高占空比 60% */
#define CAR_BRAKE_STOP    95    /* 制动踏板 >= 95% 直接判停 */
#define CAR_LEVEL_CREEP   25    /* 等级兜底封顶 25%：0x0728 的等级是车速派生量，直接取 max 会把占空比顶到 100% */
#define CAR_BRAKE_MIN     20    /* 制动踏板 >= 20% 就按「要刹」处理，而不是只削弱动力 */
#define CAR_CREEP_LEVEL    3    /* 蠕行兜底的等级上限：level<=3 即车速<=36km/h */

/*------------------------------------------------------------------
 * 大灯与引擎彻底解耦（2026-12-16）：
 *   历史上云端「Light ON/OFF」被复用成「整车启动」，开灯时把 carON 置 1，
 *   LCD 的「启动/关闭」和 MQTT 的 egnSt 都跟着大灯变，导致 CAN 模拟下发
 *   的 0x0324 engon（引擎）与云端大灯状态相互覆盖。
 *   现在：引擎状态只认 carON（0x0324 / Engine 命令，上报 egnSt）；
 *         大灯状态只认 LampST（Light / 语音 0x01,0x02，上报 lampSt）。
 *   下面旧开关仅说明历史，已无任何代码引用，恒为 0。
 *----------------------------------------------------------------*/
#define CAR_ON_FROM_LIGHT  0
/* 联调开关：1 = 每收到一帧 0x324 就往串口打一行 [ENG]，
 *           可以立刻判断是「帧没进来」还是「进来了但没执行」。
 *           稳定后改 0 关掉。 */
#define ENG_DEBUG          1

/*------------------------------------------------------------------
 * 底盘当前动作 —— 只用于串口观测，把「变量变成轮子动作」这一步显式化
 *   parseCanValue() 只负责把 CAN 字节拆成 carDir / carSteer / carDuty，
 *   真正的电机动作统一在 CarCtrl_Update() 里按这个表分派到 carrun：
 *     前进直行 -> CarRun_Forward()      倒车直行 -> CarRun_Back()
 *     前进转弯 -> CarRun_Arc()          倒车转弯 -> CarRun_Arc(负速度)
 *     停车     -> CarRun_Brake()        滑行     -> CarRun_Stop()
 *----------------------------------------------------------------*/
#define CAR_ACT_NONE      0   /* 未动作（上电/初始化） */
#define CAR_ACT_COAST     1   /* 滑行：方向脚全低，靠惯性 */
#define CAR_ACT_BRAKE     2   /* 能耗制动：绕组短路，停稳不溜车 */
#define CAR_ACT_FWD       3   /* CarRun_Forward */
#define CAR_ACT_BACK      4   /* CarRun_Back */
#define CAR_ACT_LEFT      5   /* CarRun_Arc(+, -) */
#define CAR_ACT_RIGHT     6   /* CarRun_Arc(+, +) */
#define CAR_ACT_BACK_ARC  7   /* CarRun_Arc(-, ±) */
#define CAR_ACT_REVLOCK   8   /* 换向死区：先停稳 300ms */
#define CAR_ACT_TIMEOUT   9   /* 总线超时：自动刹车 */
#define CAR_ACT_OFF      10   /* 未收到 CARON：底盘锁死，不输出 */

u8  carDir       = 0;   // 行驶方向 0=停止 1=前进 2=倒退 3=保留
u8  carLevel     = 0;   // 0x0728 Data[3] 驱动强度等级 0~10（车速派生量）
u8  carTarget    = 0;   // 目标占空比 0~100%，由 CarCtrl_Update 算出
u8  carDuty      = 0;   // 当前实际占空比 0~100%（斜坡后）
int carSteer     = 0;   // 0x0728 Data[2] 转向角度 -100~+100，负=左 正=右

u8  carPedal      = 0;  // 0x072C Data[1] 加速踏板 0~100 %
u8  carBrakePedal = 0;  // 0x072C Data[2] 制动踏板 0~100 %
u8  carMode       = 1;  // 0x072C Data[0] bit6~7 驱动模式 0=经济 1=普通 2=运动
u8  carRegenEn    = 0;  // 0x072C Data[0] bit5   能量回收使能
u8  carRegenLevel = 0;  // 0x072C Data[6]        回收等级 0~10
u16 carTgtSpeed   = 0;  // 0x072C Data[3]~[4]    目标车速 km/h（大端，仅监视）

u8  carAccelPulse = 0;  // 加速请求脉冲，保持 300ms
u8  carDecelPulse = 0;  // 减速请求脉冲，保持 300ms
u8  carCanTick    = 0;  // 收帧超时计数（10ms/格）
u8  carCanSeen    = 0;  // 是否已收到过 0x0728/0x072C
u16 carCloudTick  = 0;  // 云端 CarSpeed 速度源剩余有效时间(10ms/格)，>0 时云控档位优先直驱 PWM
u8  carLastDir    = 0;  // 换向检测：上一次的方向
u8  carRevLock    = 0;  // 换向锁定剩余时间（10ms/格）

u8  carLampL=0, carLampR=0, carHead=0, carHazard=0, carBrakeLamp=0, carRevLamp=0;  // 灯态（已解析，留作扩展）

u8  carAct = CAR_ACT_NONE;   // 当前底盘动作，见 CAR_ACT_xxx
/* 动作名，串口 [PWR] 里打印，联调时一眼看出调的是哪个 carrun 函数 */
const char * const carActName[] = {
	"NONE", "COAST", "BRAKE", "FWD", "BACK", "LEFT", "RIGHT", "BACK-ARC",
	"REVLOCK", "TIMEOUT", "OFF"
};

/* 非阻塞蜂鸣器状态（替代原来在解析函数里 delay_ms 的阻塞写法） */
u8  beepLeft = 0;    // 剩余翻转次数，0 = 不响
u16 beepTick = 0;    // 10ms 计数

/*==================================================================
 * 超速语音播报闸门（OVS = OverSpeed）
 *------------------------------------------------------------------
 * 现象：0x0727（车速）是 100ms 周期帧。原来在 case 0x727 里，每收到
 *       一帧只要车速 >= 100 就再发一次 0x16 语音包 + Beep_Start(3)。
 *       于是一秒钟被重触发 10 次：SU07 每收到一包就从短语开头重播，
 *       听到的就是「超…超…超…」的结巴；蜂鸣器也被反复复位成一直响。
 *
 * 做法：把「该不该播」从「每帧判一次」改成「一次超速事件只播一次」：
 *
 *        <95 正常  |  95~99 回差带  |  >=100 超速
 *   正常 -> 超速   ：立刻播报，同时上闸门 OVS_REPEAT_MS(8s)
 *   超速 -> 超速   ：闸门没开就一律压掉    <-- 本 BUG 的修法
 *   闸门到期仍超速 ：再提醒一次（每 5s 一句，长时间超速不静默）
 *   超速 -> <=95   ：撤闸门 + 停蜂鸣，下次再超速能立刻播
 *   95~99 是回差带，防止车速卡在 100 上下抖动时来回播报
 *==================================================================*/
#define OVS_ON        100   /* 进入超速判定 km/h */
#define OVS_OFF        95   /* 退出超速判定 km/h（回差 5km/h） */
/* 2026-11-19 修正：闸门原来按「主循环一轮≈40ms」折算，但主循环实际是
 * while(1){ delay_ms(10); ... }，一轮只有 10~20ms —— 5s 闸门 1.5~2.5s 就
 * 到期，0x16 语音一句没播完又被重触发，听起来就是接连不断。
 * 改法：闸门按 10ms 拍计数（每轮 delay_ms(10) 至少 10ms，只慢不快），
 * 播报间隔最少 OVS_REPEAT_MS，不受主循环处理快慢影响。 */
#define OVS_REPEAT_MS 32000  /* 同一轮超速里，重复播报的最小间隔（毫秒）。
                             * 0x16 整句约 5s，8s 留出换气，不会打断句子 */
#define OVS_REPEAT    (OVS_REPEAT_MS / 10)  /* 折算成 10ms 拍数 */

static u16 ovsCool     = 0; /* 闸门剩余 10ms 拍数，>0 表示不许再播 */
static u16 ovsReported = 0; /* 累计播报次数，串口里能看到压掉了多少 */
static u8  lowBatLatch = 0; /* 低电量提醒：1 = 本次已提醒过，别重复 */

void Overspeed_Report(void);
void Overspeed_Check(u8 spd);
void Overspeed_Task(void);

char USART3_RX_BUF_BK[USART3_RXBUFF_SIZE]; //定义一个数组，用于保存串口3接收到的数据备份，单独处理
char USART3_RX_BUF[USART3_RXBUFF_SIZE];
char A_JSON_Tree[420] = {0};	// 存放JSON树'

// 创建JSON树
//===================================================================================================
void  Setup_JSON_Tree_JX(void)
{

	printf(" into setup json\n");
	// 赋值JSON树【赋值JSON_Tree_Format字符串中的格式字符】
	//--------------------------------------------------------------------------------------------	
	//sprintf(A_JSON_Tree, JSON_Tree_Format,light_num,distant,humitystr,tempstr,LampSt,CondSt);
	memset(A_JSON_Tree,0,420);
	sprintf(A_JSON_Tree, JSON_Tree_Format,tempstr,humitystr,lumistr,carSpeedstr,batternumstr,doorStstr,enginStstr,lampStstr,elecstr,wheelstr,fenDegree,tempDegree,condiStr,demiStr,faceStr,carstaStr,traffic);

	printf("\r\n-------------------- create JSON tree -------------------\r\n");

	printf("%s",A_JSON_Tree);	// 串口打印JSON树

	printf("\r\n--------------------create JSON tree  -------------------\r\n");


}

void init_allStr(void)
{
	memset(A_JSON_Tree,0,420);
	memset(tempstr,0,10);
	memset(humitystr,0,10);
	memset(lumistr,0,10);
	memset(carSpeedstr,0,10);
	memset(batternumstr,0,10);
	memset(doorStstr,0,5);
	memset(enginStstr,0,5);
	memset(lampStstr,0,5);
	memset(elecstr,0,5);
	memset(wheelstr,0,20);
	memset(fenDegree,0,5);
	memset(tempDegree,0,5);
	memset(condiStr,0,5);
	memset(demiStr,0,5);
	memset(faceStr,0,5);
	memset(carstaStr,0,5);
	memset(traffic,0,10);

}
/*******************************
	函数名：获取传感器数据     *
	参  数：无                 *
	返回值：无                 *
********************************/
void GetSensorData(void)
{	
			init_allStr();
			DHT11_Read_Data(&humiH,&humiL,&tempH,&tempL);
			sprintf(humitystr,"%d.%d",humiH,humiL);
			sprintf(tempstr,"%d.%d",tempH,tempL);
	
			adcx=Lsens_Get_Val();			
			sprintf(lumistr,"%d",adcx);
			LCD_ShowNum(10+40,40,tempH,5,16);
			LCD_ShowNum(100,40,tempL,2,16);
			LCD_ShowNum(50,60,humiH,5,16);
			LCD_ShowNum(100,60,humiL,2,16);
			LCD_ShowxNum(10+10*8,80,adcx,3,16,0);//显示ADC的值 
	
			LCD_ShowNum(10+72,100,energy,5,16); //电池容量显示
			sprintf(batternumstr,"%d",energy);
			//Show_Str(30,130,200,16,"电池容量:",16,0);
			if(doorState) 
			{
				Show_Str(10+72,120,64,16,"开",16,0);
				sprintf(doorStstr,"%s","ON");
			}
			else
			{
				Show_Str(10+72,120,64,16,"关",16,0);
				sprintf(doorStstr,"%s","OFF");
			}
			LCD_ShowNum(10+72,140,carSpeed,3,16); //汽车车速显示
			sprintf(carSpeedstr,"%d",carSpeed);
			LCD_ShowNum(10+72,160,engyPer100,3,16); //百公里电显示
			sprintf(elecstr,"%d",engyPer100);
			
			if(carON)
			{
				Show_Str(10+72,180,64,16,"启动",16,0);
				sprintf(enginStstr,"%s","ON");
			}
			else
			{
				Show_Str(10+72,180,64,16,"关闭",16,0);	
				sprintf(enginStstr,"%s","OFF");
			}				
			/* 大灯状态：独立于引擎状态，单独显示、单独上报 */
			if(LampST)
			{
				Show_Str(10+150,180,64,16,"开灯",16,0);
				sprintf(lampStstr,"%s","ON");
			}
			else
			{
				Show_Str(10+150,180,64,16,"关灯",16,0);	
				sprintf(lampStstr,"%s","OFF");
			}				
			Get_Weight();
			memset(wheelstr,0,20);
			sprintf(wheelstr,"%ld",Weight_Shiwu);
			Show_Str(10+72,200,200,16,wheelstr,16,0);    
			printf("wheelstr is %ld\n",Weight_Shiwu);	

			sprintf(fenDegree,"%d",fengspeeddang);
			LCD_ShowNum(10+72,220,fengspeeddang,5,16); 
			sprintf(tempDegree,"%d",condispeeddang);
			LCD_ShowNum(10+72,240,condispeeddang,5,16); 
			
			sprintf(carstaStr,"%d",carstatus);
			
			
			if(condiON) 
			{
				Show_Str(10+72,260,64,16,"开",16,0);
				sprintf(condiStr,"%s","ON");
			}
			else
			{
				Show_Str(10+72,260,64,16,"关",16,0);
				sprintf(condiStr,"%s","OFF");
			}
			
			if(demiON) 
			{
				Show_Str(10+90,280,64,16,"开",16,0);
				sprintf(demiStr,"%s","ON");
			}
			else
			{
				Show_Str(10+90,280,64,16,"关",16,0);
				sprintf(demiStr,"%s","OFF");
			}
			
			if(faceON) 
			{
				Show_Str(10+110, 300,64,16,"开",16,0);
				sprintf(faceStr,"%s","ON");
			}
			else
			{
				Show_Str(10+110,300,64,16,"关",16,0);
				sprintf(faceStr,"%s","OFF");
			}
			
			switch(var)
			{
				case 0: 
					sprintf(traffic,"%s","ENGIN");
				  break;
				case 1: 
					sprintf(traffic,"%s","CRASH");
				  break;
				case 2: 
					sprintf(traffic,"%s","CONTRL");				 
				 break;
				case 3: 				
					sprintf(traffic,"%s","BLOCK");
				  break;
			
			}
}

/*****************************************************
	函数名：处理MQTT服务器发送过来的数据             *
	参  数：无                                       *
	返回值：无                                       *
******************************************************/
u8 Deal_MQTT_Rxdata(void)
{
//	printf("MQTT ACK:%s\n",USART2_RX_BUF);
//	
		printf("USART3_RX_BUF_BK 2: %x,3:%x,5:%x,6:%x\r\n",USART3_RX_BUF_BK[2],
		USART3_RX_BUF_BK[3],USART3_RX_BUF_BK[5],USART3_RX_BUF_BK[6]);
//		printf("connectFlag=%d,connectPackFlag=%d\n",connectFlag,connectPackFlag);
	//Debug by chengguohui 2024 -4 -11
	
	
	//处理CONNACK报文
	//if判断，如果第一个字节是0x20，表示收到的是CONNACK报文（连接回复报文）
	//接着我们要判断第4个字节，看看CONNECT报文是否成功
	if(USART3_RX_BUF_BK[2] == 0x20)
	{             			
		switch(USART3_RX_BUF_BK[5])
		{					   
			case 0x00 : if(status==2)   //在已经上网的基础上，进一步论证
						printf("CONNECT报文成功\r\n");								//串口输出信息	
						
					//	TIM3_Init(59999,23999);		}								//定时30s
						break;														//跳出分支case 0x00                                              
			case 0x01 : printf("连接已拒绝，不支持的协议版本，准备重启\r\n");       //串口输出信息
						
						break;														//跳出分支case 0x01   
			case 0x02 : printf("连接已拒绝，不合格的客户端标识符，准备重启\r\n");   //串口输出信息
						                                         //connectFlag置零，重启连接
						break; 														//跳出分支case 0x02 
			case 0x03 : printf("连接已拒绝，服务端不可用，准备重启\r\n");	        //串口输出信息
																	//connectFlag置零，重启连接
						break;														//跳出分支case 0x03
			case 0x04 : printf("连接已拒绝，无效的用户名或密码，准备重启\r\n");		//串口输出信息
															//connectFlag置零，重启连接						
						break;														//跳出分支case 0x04
			case 0x05 : printf("连接已拒绝，未授权，准备重启\r\n");					//串口输出信息
																//connectFlag置零，重启连接						
						break;														//跳出分支case 0x05 		
			default   : printf("连接已拒绝，未知状态，准备重启\r\n");		    	//串口输出信息 
									//connectFlag置零，重启连接					
						break;														//跳出分支case default 								
		}
	}
	//处理SUBACK报文
	//if判断，第一个字节是0x90，表示收到的是SUBACK报文（订阅回复报文）
	//接着我们要判断订阅回复，看看是不是成功
	else if(USART3_RX_BUF_BK[2] == 0x90)
	{ 
		switch(USART3_RX_BUF_BK[6])
		{					
			case 0x00 :
			case 0x01 : 
						printf("订阅成功\r\n");				//串口输出信息
						
						pingFlag = 0;						//pingFlag清零
						//TIM3_Init(59999,23999);				//启动30s的PING定时器	
						
						break;								//跳出分支                                             
			default: 
						printf("订阅失败，准备重启\r\n");	//串口输出信息 
						
						break;								//跳出分支 								
			}					
	}
	//处理PINGRESP报文
	//if判断，第一个字节是0xD0，表示收到的是PINGRESP报文（心跳回复报文）
	else if(USART3_RX_BUF_BK[2] == 0xD0)
	{ 
		printf("PING报文回复\r\n");                      	//串口输出信息 
		if(pingFlag == 1)
		{                   						        //如果pingFlag=1，表示第一次发送
			 pingFlag = 0;    				       			//要清除pingFlag标志
		}
		else if(pingFlag > 1)	
		{ 				 									//如果pingFlag>1，表示是多次发送了，而且是2s间隔的快速发送
			pingFlag = 0;     				      			//要清除pingFlag标志
			//TIM3_Init(59999,23999);	 				      	//PING定时器重回30s的时间
		}				
	}	
						
	
	
}

u8 heart=0;

void MQTT_report()
{
		int publish_ret=0,ping_ret=0;
		GetSensorData();
		Setup_JSON_Tree_JX();
		/* 新版 MQTT_Publish：自建 PUBLISH 报文，QoS0，未连接时直接报错返回 */
		publish_ret = MQTT_Publish(A_JSON_Tree);
		if(publish_ret != 0)
		{
			printf("数据属性上报失败\r\n");
		}
		heart++;
		if(heart>=20) //1分钟时间，发送一个心跳
		{
			heart=0;
			ping_ret = MQTT_SendPing();
			if(ping_ret == 0) printf("心跳MQTT信号成功\r\n");
			else              printf("心跳信号错误 %d\r\n", ping_ret);
		}
}
 int main(void)
 {	 	  
  
	u8 timeCount=0,key,i=0;
	/* 云命令接收缓冲（照搬C8T6：topic/payload 由 MQTT_RecvCmd 完整填好） */
	char cmd_topic[160] = {0};
	char cmd_payload[256] = {0};
#if CAN_RX0_INT_ENABLE
	u8  canIdx = 0, canLastKey = 0;
	u32 canLastId = 0;		/* ID 要 32 位：0x72C 之类截断成 u8 会显示错 */
	u8 canLastBuf[8] = {0};
#endif
#if CAR_KEY_TEST
	u8 carkey=0;                       // 试车按键值
#endif

	
	uint32_t StdId=0;
	u8 mode=CAN_Mode_Normal;//CAN工作模式;CAN_Mode_Normal(0)：普通模式，CAN_Mode_LoopBack(1)：环回模式

	/* 第一件事：把 PB6/PB7 与四个方向脚打成低电平。
	 * 必须放在 LCD / W25QXX / MQTT 之前 —— 那几段初始化是阻塞的
	 * （WiFi 找不到模块要等 2 秒以上），这段时间 PB6/PB7 还是浮空输入，
	 * 板载 24C02 的 4.7k 上拉会把 PWMA/PWMB 抬到 3.3V；STBY 没接时
	 * H 桥一直使能，四个轮子就满速空转，直到 CarRun_Init() 才被压下去。 */
	CarRun_SafeState();

	delay_init();	    	 //延时函数初始化	  
	my_mem_init(SRAMIN);		//初始化内部内存池
	exfuns_init();				//为fatfs相关变量申请内存  
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);//设置中断优先级分组为组2：2位抢占优先级，2位响应优先级
	usart_Init(115200);	 	//串口初始化为115200
	
	usart2_Init(115200); 
	usart3_Init(115200);
	printf("Uart 1 and Uart 3 init ok\r\n");
	printf("\r\n[VER] 2026-12-16 doorvoice+speedfix: CAN door 0x07 restored, spd instant-refresh\r\n");
 	usmart_dev.init(72);		//初始化USMART		
 	LED_Init();		  			//初始化与LED连接的硬件接口
	KEY_Init();					//初始化按键
	LCD_Init();			   		//初始化LCD   
	LCD_Clear(WHITE);		   	//清屏
 	
	font_init();
	Show_Str(10,20,280,16,"智能网联综合实训汽车检测嵌入系统",16,0);	
	Show_Str(10,40,200,16,"温度:     .       C",16,0);
	Show_Str(10,60,200,16,"湿度:     .       %",16,0);
	Show_Str(10,80,200,16,"亮度:            nits",16,0);
	Show_Str(10,100,200,16,"电池容量:",16,0);
	Show_Str(10,120,200,16,"车门状态:",16,0);
	Show_Str(10,140,200,16,"汽车车速:",16,0);
	Show_Str(10,160,200,16,"百公里电:",16,0);
	Show_Str(10,180,200,16,"引擎状态:",16,0);
	Show_Str(10,200,200,16,"汽车胎压:",16,0);
	Show_Str(10,220,200,16,"风档状态:",16,0);
	Show_Str(10,240,200,16,"冷暖状态:",16,0);
	Show_Str(10,260,200,16,"空调状态:",16,0);
	Show_Str(10,280,200,16,"前除雾状态:",16,0);
	Show_Str(10,300,200,16,"吹面吹足状态:",16,0);
	Lsens_Init(); 			//初始化光敏传感器
	W25QXX_Init();				//初始化W25Q128

	/* ---- WiFi/MQTT 初始化（照搬 7-2 C8T6 可靠方案，替代旧 MQTT_Init）----
	 * 1) 等WiFi模块上电稳定
	 * 2) WIFI_Init：AT应答式，每条指令等到期望响应再走下一步
	 *    （检测模块 -> ATE0 -> CWMODE=1 -> CIPMUX=0 -> CWJAP -> CIPSTART -> 透传）
	 * 3) MQTT_Init：自建CONNECT报文 + 等CONNNACK + 订阅commands/# + 等SUBACK */
	delay_ms(2000);
	{
		int wifi_init_ret, mqtt_init_ret = -1;
		wifi_init_ret = WIFI_Init();
		if(wifi_init_ret == 0)
		{
			printf("WIFI init success!\r\n");

			mqtt_init_ret = MQTT_Init();
			if(mqtt_init_ret == 0)
			{
				printf("MQTT init success!\r\n");
			}
			else
			{
				printf("MQTT init failed code:%d\r\n", mqtt_init_ret);
			}
		}
		else
		{
			printf("WIFI init fail code:%d\r\n", wifi_init_ret);
			printf("Skip MQTT init because WiFi init failed.\r\n");
		}
	}
 	
 	
	CAN_Mode_Init(CAN_SJW_1tq,CAN_BS2_8tq,CAN_BS1_9tq,4,mode);//CAN初始化环回模式,波特率500Kbps    
	
	
	
	
	//Show_Str(10,200,200,16,"消息编号:",16,0);

	Motor_Init();
	CarRun_Init();						// 小车 TB6612：PB6/PB7=TIM4_CH1/CH2，PC0/1/3/4=方向，PE2=STBY
	CarRun_SetEnable(0);				// 上电锁死：收到 CARON（0x0324 ON 挡 / 云端）才放行
	BEEP_Init();
	TIM3_Init(99,59999);	// 72M/60000/100 = 12Hz，83ms/步，12 步约 1 秒一个流水循环
	/* TIM5_Init 已删除：TIM5 时钟从未打开、时基从未配置，属死代码；定时上报由主循环负责 */
	Init_HX711pin();
	Weight_Maopi=0;
	Get_Maopi(); 
	
	energy =0;
	/* 2026-11-03：删掉对 TIM5 的 TIM_Cmd —— TIM5 时钟没开、时基没配，这句是空操作 */
	//LCD_ShowString(60,250,200,16,16,"Receive Data:");	//提示接收到的数据	
	 while (1)
	{
		delay_ms(10);
		usart2_ProcessPendingEngineCommand();
#if CAR_KEY_TEST
		/* ---- 试车：KEY0 前进 40%，KEY1 停车。跑通后把 carrun.h 里 CAR_KEY_TEST 改回 0 ---- */
		carkey = KEY_Scan(0);
		if (carkey == KEY0_PRES)      { carPedal = 40; carDir = 1; }   // 前进 40%
		else if (carkey == KEY1_PRES) { carPedal = 0;  carDir = 0; }   // 停车
#endif
		
		timeCount ++;
		
		/* carReportNow：引擎开关刚变化，本拍立刻补发一帧，egnSt 变化延迟
		 * 从最多 1s 压到 10ms（原来的等待逻辑保持不变） */
		if(timeCount >= 100 || carReportNow)
		{

			timeCount = 0;
			carReportNow = 0;
			
			/* 动力控制实时快照，联调时看串口即可对账：
			 * dir 0=停 1=前进 2=倒退 / mode 0经济 1普通 2运动
			 * pedal 加速踏板% / brk 制动踏板% / lvl 0x728 等级 0~10
			 * tgt 目标占空比 / duty 实际占空比 / L,R 左右轮实际输出
			 * act 当前调用的 carrun 动作函数 */
			printf("[PWR] CARON=%d en=%d act=%-8s dir=%d dirS=%+4d mode=%d pedal=%3d brk=%3d lvl=%2d slvl=%2d cloud=%u tgt=%3d duty=%3d | outL=%4d outR=%4d rx=%lu eng=%lu\r\n",
			       carON, CarRun_IsEnabled(), carActName[carAct], carDir, carSteer, carMode, carPedal, carBrakePedal, carLevel,
			       speedLevel, (unsigned int)carCloudTick,
			       carTarget, carDuty, CarRun_GetOutLeft(), CarRun_GetOutRight(),
			       (unsigned long)canRxTotal, (unsigned long)canEngTotal);
			/* A/B channel snapshot: command values, timer outputs, and physical MCU pin levels. */
			printf("[DEBUG-MOTOR] en=%u left=%d right=%d ccrA=%u ccrB=%u pwmSel=%u tim4CR1=%04X tim4CCER=%04X tim4CCMR1=%04X PB6=%u PB7=%u PC_ODR=%04X PC_IDR=%04X GPIOB_CRL=%08lX\r\n",
			       (unsigned)CarRun_IsEnabled(), (int)CarRun_GetLeft(), (int)CarRun_GetRight(),
			       (unsigned)TIM4->CCR1, (unsigned)TIM4->CCR2, (unsigned)CAR_PWM_R, (unsigned)TIM4->CR1, (unsigned)TIM4->CCER, (unsigned)TIM4->CCMR1,
			       (unsigned)((GPIOB->IDR & GPIO_Pin_6) != 0), (unsigned)((GPIOB->IDR & GPIO_Pin_7) != 0),
			       (unsigned)(GPIOC->ODR & 0xFFFF), (unsigned)(GPIOC->IDR & 0xFFFF),
			       (unsigned long)GPIOB->CRL);
			printf("[DEBUG-A-SIGNALS] PB6(PWMA)=%u cfg=%X PB7(PWMB)=%u cfg=%X CNT=%u ARR=%u CCR1=%u CCR2=%u PC0(AIN1) ODR/IDR=%u/%u PC1(AIN2)=%u/%u PC3(BIN1)=%u/%u PC4(BIN2)=%u/%u PC_CRL=%08lX AFIO_MAPR=%08lX\r\n",
			       (unsigned)((GPIOB->IDR & GPIO_Pin_6) != 0), (unsigned)((GPIOB->CRL >> 24) & 0xF),
			       (unsigned)((GPIOB->IDR & GPIO_Pin_7) != 0), (unsigned)((GPIOB->CRL >> 28) & 0xF),
			       (unsigned)TIM4->CNT, (unsigned)TIM4->ARR, (unsigned)TIM4->CCR1, (unsigned)TIM4->CCR2,
			       (unsigned)((GPIOC->ODR & GPIO_Pin_0) != 0), (unsigned)((GPIOC->IDR & GPIO_Pin_0) != 0),
			       (unsigned)((GPIOC->ODR & GPIO_Pin_1) != 0), (unsigned)((GPIOC->IDR & GPIO_Pin_1) != 0),
			       (unsigned)((GPIOC->ODR & GPIO_Pin_3) != 0), (unsigned)((GPIOC->IDR & GPIO_Pin_3) != 0),
			       (unsigned)((GPIOC->ODR & GPIO_Pin_4) != 0), (unsigned)((GPIOC->IDR & GPIO_Pin_4) != 0),
			       (unsigned long)GPIOC->CRL, (unsigned long)AFIO->MAPR);
			printf("[DEBUG-CANFRAME] appId=0x%03lX data=%02X %02X %02X %02X %02X %02X %02X %02X engFrames=%lu\r\n",
			       (unsigned long)canLastId, (unsigned)canLastBuf[0], (unsigned)canLastBuf[1], (unsigned)canLastBuf[2], (unsigned)canLastBuf[3],
			       (unsigned)canLastBuf[4], (unsigned)canLastBuf[5], (unsigned)canLastBuf[6], (unsigned)canLastBuf[7], (unsigned long)canEngTotal);
			printf("[DIAG] can72a=%lu canRx=%lu\r\n", (unsigned long)can72aCnt, (unsigned long)canRxTotal);
			printf("[DEBUG-CAN1] irq=%lu unknown=%lu lastId=0x%03lX\r\n",
			       (unsigned long)canIrqTotal, (unsigned long)canUnknownTotal, (unsigned long)canLastRawId);
			printf("[CANREG] MSR=%04X ESR=%08lX TSR=%08lX RF0R=%04X BTR=%04X IER=%04X PA11=%u\r\n",
			       (unsigned)CAN1->MSR, (unsigned long)CAN1->ESR, (unsigned long)CAN1->TSR, (unsigned)CAN1->RF0R,
			       (unsigned)CAN1->BTR, (unsigned)CAN1->IER, (unsigned)((GPIOA->IDR & GPIO_Pin_11) != 0));
			MQTT_report();
//			_net.SendString("Youcan Get:\r\n ");
//			_net.SendString(A_JSON_Tree);
//			_net.SendString("\r\n");
			
		}
		
#if CAN_RX0_INT_ENABLE
		/* ---- 中断模式：中断已经把每帧最新数据存进影子槽 ----
		 * 这里只问「有没有新值」，一次把 8 个槽都看一遍。
		 * 原来每轮 Can_Receive_Msg 只读 1 帧，主循环一轮 40 多 ms，
		 * 而总线 100ms 来 20 多帧，3 格 FIFO 追不上 —— 0x0324 就被覆盖掉了。*/
		for(canIdx = 0; canIdx < CAN_SHADOW_NUM; canIdx++)
		{
			if((key = Can_GetShadow(canIdx, &StdId, canbuf)) != 0)
			{
				parseCanValue(canbuf, StdId);
				canRxTotal++;
				canLastId = StdId;				/* 屏幕只显示这一轮最后一帧 */
				canLastKey = key;
				for(i = 0; i < 8; i++) canLastBuf[i] = canbuf[i];
			}
		}
//		if(canLastKey)		/* 每轮最多刷一次屏：原来每收一帧就刷，光刷屏就吃掉好几 ms */
//		{
//			LCD_Fill(60,270,130,310,WHITE);
//			LCD_ShowxNum(30+10*8+1,230,canLastId,4,16,0);
//			for(i = 0; i < canLastKey && i < 8; i++)
//			{
//				if(i<4)LCD_ShowxNum(60+i*32,270,canLastBuf[i],3,16,0X80);
//				else LCD_ShowxNum(60+(i-4)*32,290,canLastBuf[i],3,16,0X80);
//			}
//			canLastKey = 0;
//		}
#else
		key=Can_Receive_Msg(canbuf,&StdId);
		
//		if(key)//接收到有数据
//		{			
//			LCD_Fill(60,270,130,310,WHITE);//清除之前的显示
//			LCD_ShowxNum(30+10*8+1,230,StdId,4,16,0);//显示CABmsg的值 
// 			for(i=0;i<key;i++)
//			{									    
//				if(i<4)LCD_ShowxNum(60+i*32,270,canbuf[i],3,16,0X80);	//显示数据
//				else LCD_ShowxNum(60+(i-4)*32,290,canbuf[i],3,16,0X80);	//显示数据
// 			}
//			if(StdId==0x324) printf ("get the engin \r\n");
//			parseCanValue(canbuf,StdId);
//			canRxTotal++;
//		}
#endif

		/* 小车：每 10ms 把 0x0728 的目标速度/转向铺到 PWM（含斜坡与差速） */
		CarCtrl_Update();
		Beep_Task();
		Overspeed_Task();      /* 超速闸门每轮走一格，见 Overspeed_Check() */
//		printf("OUT USART3_RX_BUF_BK=%s\n",USART3_RX_BUF_BK+5);
//		Uart3_index=0;
//		memset(USART3_RX_BUF_BK,0,USART3_RXBUFF_SIZE);
		/* ---- 云命令接收（照搬7-2 C8T6方案）：每轮拉取一条"完整"的MQTT命令报文 ----
		 * MQTT_RecvCmd 内部用累积缓冲按报文长度拼包：碎片绝不丢、绝不提前解析、
		 * 命令没攒齐时返回0直接跳过，主循环其它任务完全不受影响。
		 * 替换原来的 Serial0_RxFlag + USART3_RX_BUF_BK 固定偏移砍字节方案，
		 * 从根上消灭"命令碎片获取/成段获取不稳定"的问题。 */
		if (MQTT_RecvCmd(cmd_topic, sizeof(cmd_topic), cmd_payload, sizeof(cmd_payload)) > 0)
		{
			printf("[CMD TOPIC] %s\r\n", cmd_topic);
			printf("[CMD PAYLOAD] %s\r\n", cmd_payload);
			Parse_HuaweiCmd(cmd_topic, cmd_payload);
		}
//		delay_ms(10);
	}
}

/*==============================================================
 * 函数：Engine_Voice
 * 说明：语音板新增「窗口输入(UART) EX」命令（2026-12-16 平台新增）：
 *         消息号  = 23 (0x17)
 *         参数    = state，类型 int，小端 4 字节
 *         平台配置：变量 engin 设为 $state，再按值播报
 *                   state=1 -> 「发动机已经打开」
 *                   state=0 -> 「发动机已经关闭」
 *       带参数命令用 9 字节帧：AA 55 <消息号> <int 4B> 55 AA
 *       （与 0x06 风量 / 0x14 温度 / 0x16 超速同款）
 * 调用：只在 Engine_Apply() 状态跳变时发一次，CAN 0x0324 是 100ms
 *       周期帧，边沿触发可避免阻塞发送占死 USART2 造成播报结巴。
 *==============================================================*/
static void Engine_Voice(u8 state)
{
	usart_su_TXpacket[0] = 0xAA;
	usart_su_TXpacket[1] = 0x55;
	usart_su_TXpacket[2] = 0x17;         /* 消息号 23 */
	state = state ? 1 : 0;              /* 平台约定：state=1「发动机已经打开」，state=0「发动机已经关闭」 */
	usart_su_TXpacket[3] = state;        /* int 参数低字节，只取 1/0 */
	usart_su_TXpacket[4] = 0x00;
	usart_su_TXpacket[5] = 0x00;
	usart_su_TXpacket[6] = 0x00;
	usart_su_TXpacket[7] = 0x55;
	usart_su_TXpacket[8] = 0xAA;
	usart_send2su_array(usart_su_TXpacket, 9);
	printf("[VOICE] engin state=%d msg=23\r\n", state);
}

/*==============================================================
 * 函数：Engine_Apply
 * 说明：引擎（ON 挡）状态的唯一入口。0x0324 唤醒帧、云端命令都走这里，
 *       一次调用在同一个 10ms 拍内完成全部动作，不再各写各的：
 *         1) carON 锁存
 *         2) TB6612 使能/锁死（ON 放行、OFF 立刻 CCR=0 + 方向脚全低）
 *         3) MQTT 上行字段 egnSt = ON/OFF
 *         4) LCD「引擎状态」立即刷新
 *         5) 引擎指示灯
 *       carReportNow=1 让主循环当前这拍就发一帧 JSON —— 原来是等
 *       timeCount 累加到 100（约 1s）才上报，云端看到的 egnSt 明显滞后。
 *==============================================================*/
void Engine_Apply(u8 on)
{
	u8 changed;

	on = on ? 1 : 0;
	changed = (carON != on);        /* 周期帧反复来时，只做幂等设置，不刷屏 */

	carON = on;
	CarRun_SetEnable(on);           /* 幂等：重复调用只是重设 CCR / 方向脚 */

	/* 灯每次都对一遍：只是两条 GPIO 写，几百 ns，
	 * 万一别处误改也能被下一帧 0x324 纠回来 */
	Engine_Lamp(on);

	if (changed)
	{
		sprintf(enginStstr,"%s", on ? "ON" : "OFF");   /* 云端上行字段 */
		printf("[ENG] apply %s  pc5=%d\r\n", on ? "ON" : "OFF",
		       (GPIOC->ODR & GPIO_Pin_5) ? 1 : 0);
		Engine_Voice(on);                /* 消息号23：on=1 播「发动机已经打开」，on=0 播「发动机已经关闭」 */
		Show_Str(10+72,180,64,16,(u8 *)(on ? "启动" : "关闭"),16,0);
		carReportNow = 1;                               /* 本拍立即上报 */
	}
}

/*==============================================================
 * 函数：Lamp_Apply
 * 说明：大灯 ON/OFF 唯一入口。只碰 PA5 车灯 + LampST + lampStstr，
 *       绝不修改 carON / enginStstr / 整车使能 —— CAN 模拟器的 engon
 *       （0x0324）与云端大灯从此互不干扰。
 *       极性沿用原代码：fun1(0)=开灯(PA5低)，fun1(1)=关灯(PA5高)。
 *==============================================================*/
void Lamp_Apply(u8 on)
{
	u8 changed;

	on = on ? 1 : 0;
	changed = (LampST != on);
	LampST = on;
	fun1(on ? 0 : 1);                       /* 保留原硬件极性 */

	if (changed)
	{
		sprintf(lampStstr,"%s", on ? "ON" : "OFF");
		Show_Str(10+150,180,64,16,(u8 *)(on ? "开灯" : "关灯"),16,0);
		printf("[LAMP] apply %s  pa5=%d\r\n", on ? "ON" : "OFF",
		       (GPIOA->ODR & GPIO_Pin_5) ? 1 : 0);
		carReportNow = 1;                   /* 本拍立即上报 lampSt */
	}
}
/*==============================================================
 * CAN 控制帧 -> 语音板 / 状态 / 0x672 反馈（2026-12-16）
 *   模拟器 0x072A 车门、0x072B 大灯、0x072F 空调均为 100ms 周期帧，
 *   统一做边沿触发：状态没变就什么也不做，避免语音板结巴 / CAN 刷屏。
 *   首帧只同步影子（0xFF 哨兵），不抢云端已设好的状态。
 *==============================================================*/
/* 2026-12-16：CAN 触发的语音播报默认关闭。
 * 原因：usart_send2su_array() 是死等 TC 的阻塞发送，且与 SU07 语音板中断
 * 共用全局 usart_su_TXpacket。CAN 帧 100ms 周期，高频播报会占死 USART2，
 * 导致超速语音/语音开关门/语音控车轮全部失效。需要时改成 1（仍不建议周期帧用）。*/
#define CAN_VOICE_EN   0
static void Can_Voice5(u8 cmd)
{
#if CAN_VOICE_EN
{
	usart_su_TXpacket[0] = 0xAA;
	usart_su_TXpacket[1] = 0x55;
	usart_su_TXpacket[2] = cmd;
	usart_su_TXpacket[3] = 0x55;
	usart_su_TXpacket[4] = 0xAA;
	usart_send2su_array(usart_su_TXpacket, 5);
#endif
}

static void Can_Voice9(u8 cmd, u8 val)
{
#if CAN_VOICE_EN
{
	usart_su_TXpacket[0] = 0xAA;
	usart_su_TXpacket[1] = 0x55;
	usart_su_TXpacket[2] = cmd;
	usart_su_TXpacket[3] = val;
	usart_su_TXpacket[4] = 0x00;
	usart_su_TXpacket[5] = 0x00;
	usart_su_TXpacket[6] = 0x00;
	usart_su_TXpacket[7] = 0x55;
	usart_su_TXpacket[8] = 0xAA;
	usart_send2su_array(usart_su_TXpacket, 9);
#endif
}

/* 车门播报专用（2026-12-16）：门态仅在跳变时触发一次，属偶发事件，不会像
 * 0x072F 空调那样 100ms 周期刷屏。故不受 CAN_VOICE_EN 限制，单独恢复，
 * 播报 cmd 与云端 door ON/OFF 完全一致（0x07 开 / 0x08 关）。 */
static void Can_Door_Voice(u8 open)
{
	usart_su_TXpacket[0] = 0xAA;
	usart_su_TXpacket[1] = 0x55;
	usart_su_TXpacket[2] = open ? 0x07 : 0x08;
	usart_su_TXpacket[3] = 0x55;
	usart_su_TXpacket[4] = 0xAA;
	usart_send2su_array(usart_su_TXpacket, 5);
}

/* 0x072A Data[0] bit0~4：四门 + 后备箱。开/关门播报与云端 door ON/OFF 同款 */
/* 统一门态入口（2026-12-16）：0x072A 门掩码 与 0x0725 车门提醒位 共用
 * canDoorLatch(0/1/0xFF)，状态没变就不重复播报，避免 100ms 周期帧结巴。
 * 播报 cmd 与云端 door ON/OFF 完全一致（0x07 开 / 0x08 关）。 */
/* 双源合成门态（2026-12-16）：
 *   src=0 → 0x0725 车门开启提醒位；src=1 → 0x072A 四门/后备箱掩码。
 * 模拟器把两帧都按 100ms 周期发出且来自不同控件，故各存影子，
 * 合成「任一开即开」，只对合成值的边沿播报，避免两帧交替反复响。 */
static void Can_Door_Set(u8 src, u8 open)
{
	u8 prev, now;

	open = open ? 1 : 0;
	if (src == 0) doorShadow725 = open;
	else          doorShadow72A = open;

	now = (doorShadow725 || doorShadow72A) ? 1 : 0;
	if (canDoorLatch == 0xFF)
	{
		prev = 0;                       /* 上电默认关门 */
		canDoorLatch = now;
		doorState = now;
		sprintf(doorStstr, "%s", now ? "ON" : "OFF");
		if (!now) return;               /* 上电就是关门：不响 */
	}
	else
	{
		prev = canDoorLatch;
		if (prev == now) return;        /* 合成值没变：不重复播报 */
		canDoorLatch = now;
		doorState = now;
		sprintf(doorStstr, "%s", now ? "ON" : "OFF");
	}

	Can_Door_Voice(now);
	carReportNow = 1;
	printf("[DOOR] 725=%d 72A=%d -> open=%d voice 0x%02X\r\n",
	       doorShadow725, doorShadow72A, now, now ? 0x07 : 0x08);
}

/* 0x072B Data[0] bit2~3 大灯模式 / 0x0728 bit2：非 0 即开灯 */
static void Can_Head_Apply(u8 on)
{
	on = on ? 1 : 0;
	if (canHeadLatch == 0xFF)
	{
		printf("[CAN72B] first frame headlamp=%d (sync)\r\n", on);
		canHeadLatch = on;
		if (!on) return;                /* 首帧已开灯：照常播报 */
	}
	if (canHeadLatch == on) return;
	canHeadLatch = on;
	Lamp_Apply(on);                      /* 与云端 Light 同一入口，不碰引擎 */
	Can_Voice5(on ? 0x0B : 0x0C);        /* 云端 Light ON/OFF 同款播报 */
}

/* 0x072F 空调控制：位定义与 0x672 上报帧完全相同。
 * 解析后逐字段执行（风扇/AC灯/除雾灯/吹面吹足灯 + 语音），
 * 再把当前状态整帧回写 0x672 —— 与云端命令下发后的反馈走同一条帧。*/
static void Can_Ac_72F_Apply(u8 *buf)
{
	u8 f0 = buf[0], f1 = buf[1], f2 = buf[2];
	u8 fan, tempd, ac, heat, front, rear, rvalid, mode, cycle, tvalid;
	u8 first = (acCanShadow[0] == 0xFF);

	if (!first && f0 == acCanShadow[0] && f1 == acCanShadow[1] && f2 == acCanShadow[2])
		return;                          /* 100ms 周期帧：没变化就不动 */

	fan    = f0 & 0x0F;
	front  = (f0 >> 4) & 0x01;
	rear   = (f0 >> 5) & 0x01;
	rvalid = (f0 >> 6) & 0x01;
	tempd  = f1 & 0x0F;
	ac     = (f1 >> 5) & 0x01;
	heat   = (f1 >> 6) & 0x01;
	mode   = f2 & 0x07;
	cycle  = (f2 >> 4) & 0x01;
	tvalid = (f2 >> 6) & 0x01;

	if (!first)
	{
		/* 风量：同云端 Fen 分支（9 字节带档位语音 + PWM 风扇） */
		if (fan != (acCanShadow[0] & 0x0F))
		{
			fengspeeddang = fan;
			Motor_FengSpeed(ROUND_TO_UINT16((u16)fan * 100 / 7));
			Can_Voice9(0x06, fan);
		}
		/* 冷暖：同云端 Temp 分支（<4 播 0x14，>4 播 0x15，=4 不播） */
		if (tempd != (acCanShadow[1] & 0x0F))
		{
			condispeeddang = tempd;
			if (tempd < 4)      Can_Voice9(0x14, tempd);
			else if (tempd > 4) Can_Voice9(0x15, tempd);
		}
		/* A/C 制冷：同云端 ACon 分支，AC_Lamp(0)=点亮 */
		if (ac != ((acCanShadow[1] >> 5) & 0x01))
		{
			condiON = ac;
			AC_Lamp(ac ? 0 : 1);
			Can_Voice5(ac ? 0x0F : 0x10);
		}
		/* 前除雾：同云端 CycleIn 分支 */
		if (front != ((acCanShadow[0] >> 4) & 0x01))
		{
			demiON = front;
			Front_Lamp(front ? 0 : 1);
			Can_Voice5(front ? 0x09 : 0x0A);
		}
		/* 吹面吹足：mode=3 对应云端 backn 的 0x06 */
		if (((mode == 3) ? 1 : 0) != faceON)
		{
			faceON = (mode == 3) ? 1 : 0;
			foot_Lamp(faceON ? 0 : 1);
			Can_Voice5(faceON ? 0x0D : 0x0E);
		}
	}

	acCanShadow[0] = f0;
	acCanShadow[1] = f1;
	acCanShadow[2] = f2;

	/* 反馈：位定义与 0x072F 一致，模拟器按 0x0672 解析显示 */
	sendbuf[0] = fan | (front << 4) | (rear << 5) | (rvalid << 6);
	sendbuf[1] = tempd | (ac << 5) | (heat << 6);
	sendbuf[2] = mode | (cycle << 4) | (tvalid << 6);
	Can_Send_Msg(sendbuf, 8, 0x672);
	printf("[CAN72F] fan=%d temp=%d ac=%d heat=%d front=%d mode=%d cycle=%d -> 0x672\r\n",
	       fan, tempd, ac, heat, front, mode, cycle);
}

/* Cloud JSON can put paras before command_name. Read the degree key directly. */
static int HuaweiCmd_ReadDegree(const char *payload, u16 *degree)
{
	const char *value = strstr(payload, "\"degree\"");
	char *end;
	long parsed;
	int quoted;

	if (value == NULL) return 0;
	value += sizeof("\"degree\"") - 1;
	value += strspn(value, " \t\r\n");
	if (*value != ':') return 0;
	value++;
	value += strspn(value, " \t\r\n");
	quoted = (*value == '"');
	if (quoted) value++;
	if (*value < '0' || *value > '9') return 0;
	parsed = strtol(value, &end, 10);
	if (quoted)
	{
		if (*end != '"') return 0;
		end++;
	}
	end += strspn(end, " \t\r\n");
	if (*end != '}' && *end != ',') return 0;

	*degree = (u16)(parsed > 9 ? 9 : parsed);
	return 1;
}

/*==============================================================
 * 函数：Parse_HuaweiCmd
 * 说明：解析华为云下发命令（照搬7-2 C8T6的结构，命令处理逻辑与原来一一对应）。
 *   topic 形如 .../sys/commands/request_id=<uuid>，payload 为 JSON 字符串。
 *   原来：从 USART3_RX_BUF_BK 固定偏移(+4/+6/[128]/[131])砍字节判断命令，
 *         报文一旦分段/偏移漂移，命令就解析失败甚至误触发。
 *   现在：payload 是完整命令报文里的 JSON，直接 strstr 匹配命令名，
 *         空调档位从 degree 字段读取，兼容云端调整字段顺序。
 *   所有分支处理完后统一回一条命令响应（等价于原来的 Do_command_response）。
 *==============================================================*/
void Parse_HuaweiCmd(char *topic, char *payload)
{
	char request_id[37] = {0};
	char *start2 = NULL;
	u8 i = 0;
	u16 v = 0;
	int fan_command, temperature_command;
	char *result = "success";

	if (topic == NULL || payload == NULL) return;
	fan_command = (strstr(payload, "\"Fen\"") != NULL);
	temperature_command = (strstr(payload, "\"Temp\"") != NULL);
	printf("topic=%s\r\n", topic);
	printf("payload=%s\r\n", payload);

	// request_id is inside the topic: .../commands/request_id=<uuid>
	start2 = strstr(topic, "request_id=");
	if (start2 != NULL)
	{
		for (i = 0; i < 36; i++)
			request_id[i] = *(start2 + 11 + i);
		printf("request_id=%s\r\n", request_id);
	}
	else
	{
		printf("request_id not found\r\n");
	}

	if ((fan_command || temperature_command) && !HuaweiCmd_ReadDegree(payload, &v))
	{
		printf("[HVAC CMD] %s invalid degree\r\n", fan_command ? "Fen" : "Temp");
		result = "fail";
	}
	// ---- 风量档位命令 ----
	else if (fan_command)
	{
		fengspeeddang = (u8)v;
		usart_su_TXpacket[0] = 0XAA;
		usart_su_TXpacket[1] = 0X55;
		usart_su_TXpacket[2] = 0x06;
		usart_su_TXpacket[3] = fengspeeddang;
		usart_su_TXpacket[4] = 0x00;
		usart_su_TXpacket[5] = 0x00;
		usart_su_TXpacket[6] = 0x00;
		usart_su_TXpacket[7] = 0X55;
		usart_su_TXpacket[8] = 0XAA;
		usart_send2su_array(usart_su_TXpacket, 9);
		Motor_FengSpeed(ROUND_TO_UINT16(fengspeeddang*100/7));
		sendbuf[0] = (sendbuf[0] & 0xF0) | fengspeeddang;
		Can_Send_Msg(sendbuf,8,0x672);
		carReportNow = 1;
		printf("[HVAC CMD] Fen degree=%u\r\n", (unsigned)fengspeeddang);
	}
	// ---- 空调温度档位命令 ----
	else if (temperature_command)
	{
		condispeeddang = (u8)v;

		if(condispeeddang < 4)
		{
			usart_su_TXpacket[0] = 0XAA;
			usart_su_TXpacket[1] = 0X55;
			usart_su_TXpacket[2] = 0x14;
			usart_su_TXpacket[3] = condispeeddang;
			usart_su_TXpacket[4] = 0x00;
			usart_su_TXpacket[5] = 0x00;
			usart_su_TXpacket[6] = 0x00;
			usart_su_TXpacket[7] = 0X55;
			usart_su_TXpacket[8] = 0XAA;
			usart_send2su_array(usart_su_TXpacket, 9);
		}
		else if(condispeeddang > 4)
		{
			usart_su_TXpacket[0] = 0XAA;
			usart_su_TXpacket[1] = 0X55;
			usart_su_TXpacket[2] = 0x15;
			usart_su_TXpacket[3] = condispeeddang;
			usart_su_TXpacket[4] = 0x00;
			usart_su_TXpacket[5] = 0x00;
			usart_su_TXpacket[6] = 0x00;
			usart_su_TXpacket[7] = 0X55;
			usart_su_TXpacket[8] = 0XAA;
			usart_send2su_array(usart_su_TXpacket, 9);
		}
		sendbuf[1] = (sendbuf[1] & 0xF0) | condispeeddang;
		Can_Send_Msg(sendbuf,8,0x672);
		carReportNow = 1;
		printf("[HVAC CMD] Temp degree=%u\r\n", (unsigned)condispeeddang);
	}
	// ---- 空调AC开关命令 ----
	else if (strstr(payload, "ACon") != NULL)
	{
		if(strstr(payload, "ON") != NULL)
		{
			condiON = 1;
			AC_Lamp(0);
			usart_su_TXpacket[0] = 0XAA;
			usart_su_TXpacket[1] = 0X55;
			usart_su_TXpacket[2] = 0X0F;
			usart_su_TXpacket[3] = 0X55;
			usart_su_TXpacket[4] = 0XAA;
			usart_send2su_array(usart_su_TXpacket, 5);

			sendbuf[1]=sendbuf[1]|0x20; //0x40是上送风 0x20是空调AC开关
			Can_Send_Msg(sendbuf,8,0x672);
			carReportNow = 1;
			printf("Condition Ac open\r\n");
		}
		else if(strstr(payload, "OFF") != NULL)
		{
			condiON = 0;
			AC_Lamp(1);

			usart_su_TXpacket[0] = 0XAA;
			usart_su_TXpacket[1] = 0X55;
			usart_su_TXpacket[2] = 0X10;
			usart_su_TXpacket[3] = 0X55;
			usart_su_TXpacket[4] = 0XAA;
			usart_send2su_array(usart_su_TXpacket, 5);

			sendbuf[1]=sendbuf[1]&0XDF; //0x20 0010 0000 -> 1101 1111 清AC位
			Can_Send_Msg(sendbuf,8,0x672);
			carReportNow = 1;
			printf("Condition AC close\r\n");
		}
	}
	// ---- 前除雾(CycleIn)开关命令 ----
	else if (strstr(payload, "CycleIn") != NULL)
	{
		if(strstr(payload, "ON") != NULL)
		{
			demiON = 1;
			Front_Lamp(0);

			usart_su_TXpacket[0] = 0XAA;
			usart_su_TXpacket[1] = 0X55;
			usart_su_TXpacket[2] = 0X09;
			usart_su_TXpacket[3] = 0X55;
			usart_su_TXpacket[4] = 0XAA;
			usart_send2su_array(usart_su_TXpacket, 5);

			sendbuf[2]=sendbuf[2]|0x03;
			Can_Send_Msg(sendbuf,8,0x672);
			printf("Condition Cycle open\r\n");
		}
		else if(strstr(payload, "OFF") != NULL)
		{
			demiON = 0;
			Front_Lamp(1);

			usart_su_TXpacket[0] = 0XAA;
			usart_su_TXpacket[1] = 0X55;
			usart_su_TXpacket[2] = 0X0A;
			usart_su_TXpacket[3] = 0X55;
			usart_su_TXpacket[4] = 0XAA;
			usart_send2su_array(usart_su_TXpacket, 5);

			sendbuf[2]=sendbuf[2]&0x00;
			Can_Send_Msg(sendbuf,8,0x672);
			printf("Condition Cycle close\r\n");
		}
	}
	// ---- 吹面吹足(backn)开关命令 ----
	else if (strstr(payload, "backn") != NULL)
	{
		if(strstr(payload, "ON") != NULL)
		{
			faceON = 1;
			foot_Lamp(0);

			usart_su_TXpacket[0] = 0XAA;
			usart_su_TXpacket[1] = 0X55;
			usart_su_TXpacket[2] = 0X0D;
			usart_su_TXpacket[3] = 0X55;
			usart_su_TXpacket[4] = 0XAA;
			usart_send2su_array(usart_su_TXpacket, 5);

			sendbuf[2]=sendbuf[2]|0x06;
			Can_Send_Msg(sendbuf,8,0x672);
			printf("Condition backn open\r\n");
		}
		else if(strstr(payload, "OFF") != NULL)
		{
			faceON = 0;
			foot_Lamp(1);

			usart_su_TXpacket[0] = 0XAA;
			usart_su_TXpacket[1] = 0X55;
			usart_su_TXpacket[2] = 0X0E;
			usart_su_TXpacket[3] = 0X55;
			usart_su_TXpacket[4] = 0XAA;
			usart_send2su_array(usart_su_TXpacket, 5);

			sendbuf[2]=sendbuf[2]&0x00;
			Can_Send_Msg(sendbuf,8,0x672);
			printf("Condition backn close\r\n");
		}
	}
	// ---- 大灯(Light)开关命令：只控制车灯，与引擎彻底解耦（2026-12-16） ----
	else if (strstr(payload, "Light") != NULL)
	{
		if(strstr(payload, "OFF") != NULL)
		{
			Lamp_Apply(0);              /* 只关灯：不碰 carON / enginStstr */
			usart_su_TXpacket[0] = 0XAA;
			usart_su_TXpacket[1] = 0X55;
			usart_su_TXpacket[2] = 0X0C;
			usart_su_TXpacket[3] = 0X55;
			usart_su_TXpacket[4] = 0XAA;
			usart_send2su_array(usart_su_TXpacket, 5);
		}
		else if(strstr(payload, "ON") != NULL)
		{
			Lamp_Apply(1);              /* 只开灯：不再顺带启动整车引擎 */
			usart_su_TXpacket[0] = 0XAA;
			usart_su_TXpacket[1] = 0X55;
			usart_su_TXpacket[2] = 0X0B;
			usart_su_TXpacket[3] = 0X55;
			usart_su_TXpacket[4] = 0XAA;
			usart_send2su_array(usart_su_TXpacket, 5);
		}
	}
	// ---- 引擎(整车启动)命令：物模型 enGin，参数名 engin ----
	// 卡片「启动」按钮下发 enGin/engin=ON，进这里 Engine_Apply(1) 把 carON 置 1，
	// 放行 CarCtrl_Update() 的 TB6612 动力链；Light 命令只控车灯，绝不改 carON。
	// CarSpeed 命令参数名是 speed，与本分支互不干扰。
	else if (strstr(payload, "Engine") != NULL ||
	         strstr(payload, "egnSt") != NULL ||
	         strstr(payload, "EngineSt") != NULL ||
	         strstr(payload, "enGin") != NULL ||
	         strstr(payload, "engin") != NULL)
	{
		/* 先判 OFF 再判 ON（"OFF" 里不含 "ON"，但反过来的写法更保险） */
		if(strstr(payload, "OFF") != NULL)
		{
			printf("CLOUD Engine OFF\r\n");
			Engine_Apply(0);
			speedLevel = 0;
			carSpeed = 0;       /* 熄火同时清云端加减速档位与显示车速 */
			carCloudTick = 0;   /* 熄火立刻交还动力权，防止残留云控档位继续驱动 */
			/* 语音播报由 Engine_Apply(0) 统一发消息号 23 / state=0，
			 * 这里不再发 0x0C（那是大灯语音，语义不符且会叠播） */
		}
		else if(strstr(payload, "ON") != NULL)
		{
			printf("CLOUD Engine ON\r\n");
			Engine_Apply(1);
			/* 语音播报由 Engine_Apply(1) 统一发消息号 23 / state=1 */
		}
	}
	// ---- 车门开关命令 ----
	else if (strstr(payload, "door") != NULL)
	{
		if(strstr(payload, "ON") != NULL)
		{
			doorState=1;
			usart_su_TXpacket[0] = 0XAA;
			usart_su_TXpacket[1] = 0X55;
			usart_su_TXpacket[2] = 0X07;
			usart_su_TXpacket[3] = 0X55;
			usart_su_TXpacket[4] = 0XAA;
			usart_send2su_array(usart_su_TXpacket, 5);
			sprintf(doorStstr,"%s","ON");
		}
		else if(strstr(payload, "OFF") != NULL)
		{
			doorState=0;
			usart_su_TXpacket[0] = 0XAA;
			usart_su_TXpacket[1] = 0X55;
			usart_su_TXpacket[2] = 0X08;
			usart_su_TXpacket[3] = 0X55;
			usart_su_TXpacket[4] = 0XAA;
			usart_send2su_array(usart_su_TXpacket, 5);
			sprintf(doorStstr,"%s","OFF");
		}
	}
	// ---- V2X交通事件命令 ----
	else if (strstr(payload, "Traffic") != NULL)
	{
		printf("Condition traffic open\r\n");
		if(strstr(payload, "ENGIN") != NULL)
		{
			var=0;
			sprintf(traffic,"%s","ENGIN");
		}else if(strstr(payload, "CRASH") != NULL)
		{
			var=1;
			sprintf(traffic,"%s","CRASH");
		}else if(strstr(payload, "CONTRL") != NULL)
		{
			var=2;
			sprintf(traffic,"%s","CONTRL");
		}else if(strstr(payload, "BLOCK") != NULL)
		{
			var=3;
			sprintf(traffic,"%s","BLOCK");
		}
	}
	// ---- 云端加减速命令：CarSpeed ADD / DEC，档位0~10，车速=档位*12 ----
	else if (strstr(payload, "CarSpeed") != NULL)
	{
		if(strstr(payload, "ADD") != NULL)
		{
			printf("CLOUD CarSpeed ADD\r\n");
			if(carON && speedLevel < 10)
			{
				speedLevel++;
				carSpeed = speedLevel*12;
			}
			/* 引擎已启动：云控档位接管动力，CarCtrl_Update() 直接按 档位x10 给 PWM，
			 * 不再被 carCanSeen(CAN 车机帧) 挡住；每来一次 CarSpeed 刷新保持时间。 */
			if(carON) carCloudTick = CAR_CLOUD_HOLD;
			printf("[CLOUD] CARON=%d lvl=%d duty=%d%%\r\n", carON, speedLevel, speedLevel*10);
		}
		else if(strstr(payload, "DEC") != NULL)
		{
			printf("CLOUD CarSpeed DEC\r\n");
			if(speedLevel > 0)
			{
				speedLevel--;
				carSpeed = speedLevel*12;
			}
			if(carON) carCloudTick = CAR_CLOUD_HOLD;   /* 降到0档也要保持：走能耗制动停车 */
			printf("[CLOUD] CARON=%d lvl=%d duty=%d%%\r\n", carON, speedLevel, speedLevel*10);
		}
	}
	// ---- Vue3车控事件命令：0~5档，原来读固定偏移BK[131] ----
	else if (strstr(payload, "Vue3") != NULL)
	{
		printf("Condition Vue3 open\r\n");
		v = getthenumber(strstr(payload, "Vue3"), 60);
		if (v > 5) v = 5;
		carstatus = (u8)v;
		usart_su_TXpacket[0] = 0XAA;
		usart_su_TXpacket[1] = 0X55;
		usart_su_TXpacket[2] = (u8)(0X17 + v);
		usart_su_TXpacket[3] = 0X55;
		usart_su_TXpacket[4] = 0XAA;
		usart_send2su_array(usart_su_TXpacket, 5);
		sprintf(carstaStr,"%d",carstatus);
	}

	// ---- 统一回命令响应给云平台（等价于原来的 Do_command_response） ----
	if (strlen(request_id) > 0)
	{
		int resp_ret = MQTT_SendCmdResp(request_id, result);
		if (resp_ret == 0)
			printf("command response sent, request_id:%s\r\n", request_id);
		else
			printf("command response fail:%d\r\n", resp_ret);
	}
}

/*==============================================================
 * 函数：getthenumber（照搬7-2 C8T6）
 * 说明：从 "key" 或 key 出现的位置向后找 ':'，解析后面的十进制数值。
 *   比原来的固定偏移 BK[128]/BK[131] 可靠：与报文长度、偏移无关。
 *   规则：遇到 ':' 开始；跳过引号/空格等非数字；一旦开始收集数字，
 *   遇到第一个非数字字符即结束（避免把后面的时间戳等数字也累进来）。
 *==============================================================*/
u16 getthenumber(char *ptr, u8 len)
{
	u16 ret = 0;
	u8 i = 0;
	u8 in_target = 0, got_digit = 0;

	if (ptr == NULL || len == 0) return 0;

	while (i < len && ptr[i] != '\0')
	{
		if (!in_target)
		{
			if (ptr[i] == ':') { in_target = 1; got_digit = 0; }
			i++;
			continue;
		}
		if (ptr[i] >= '0' && ptr[i] <= '9')
		{
			ret = ret * 10 + (u16)(ptr[i] - '0');
			got_digit = 1;
			if (ret > 1000) return 0;
			i++;
		}
		else
		{
			if (got_digit) break;      /* 数字串结束 */
			if (ptr[i] == '}') break;  /* 还没等到数字就出对象了 */
			i++;
		}
	}
	return ret;
}

/*==============================================================
 * 函数：Beep_Start / Beep_Task
 * 说明：原来的 0x727、0x560 里用
 Beep_Start(3);                         // 非阻塞 3 声，见 Beep_Task()
 *       一次就把解析函数堵 6 秒。现在小车由 CAN 直接驱动，解析一堵，
 *       PWM 会停在最后一帧的占空比上，车就带着这个速度直冲 6 秒。
 *       改成主循环 10ms 驱动的状态机，节奏仍是「响 1 秒、停 1 秒、共 3 次」。
 *==============================================================*/
void Beep_Start(u8 times)
{
	if(times > 5) times = 5;
	beepLeft = (u8)(times * 2);      // 每响一次要翻转 ON/OFF 两回
	beepTick = 0;
	BEEP_ON();
}

void Beep_Task(void)
{
	if(beepLeft == 0) return;
	if(++beepTick < 100) return;     // 100 x 10ms = 1s，与原节奏一致
	beepTick = 0;
	beepLeft--;
	if(beepLeft & 0x01)      BEEP_OFF();
	else if(beepLeft != 0)   BEEP_ON();
	if(beepLeft == 0)        BEEP_OFF();
}

/*==============================================================
 * 函数：Overspeed_Report / Overspeed_Check / Overspeed_Task
 * 说明：超速语音提醒的「一次性」闸门，宏定义见文件上方的 OVS_xxx。
 *   Overspeed_Report  真正下发 0x16 语音包 + 3 声蜂鸣（全工程只此一处）
 *   Overspeed_Check   0x0727 每帧调一次，问「这一帧该不该播」
 *   Overspeed_Task    主循环每轮递减闸门（按 10ms 拍计数，见 Overspeed_Task）
 * 为什么播报和判定要拆开：判定跟着车速帧走（100ms 一次），闸门要按
 * 时间走（主循环节拍），两者节奏不同，挤在一个函数里就会以车速帧为闸。
 *==============================================================*/
void Overspeed_Report(void)
{
	usart_su_TXpacket[0] = 0XAA;
	usart_su_TXpacket[1] = 0X55;
	usart_su_TXpacket[2] = 0x16;          /* SU07 语音：超速提醒 */
	usart_su_TXpacket[3] = 0x00;
	usart_su_TXpacket[4] = 0x00;
	usart_su_TXpacket[5] = 0x00;
	usart_su_TXpacket[6] = 0x00;
	usart_su_TXpacket[7] = 0X55;
	usart_su_TXpacket[8] = 0XAA;
	usart_send2su_array(usart_su_TXpacket, 9);

	Beep_Start(3);                        /* 非阻塞 3 声，见 Beep_Task() */

	ovsReported++;
#if ENG_DEBUG
	printf("[OVS] speed=%d km/h, report #%d\r\n", carSpeed, ovsReported);
#endif
}

void Overspeed_Check(u8 spd)
{
	if(spd >= OVS_ON)                     /* ---------- 超速区 ---------- */
	{
		if(ovsCool) return;               /* 闸门没开：重复帧直接压掉 */
		ovsCool = OVS_REPEAT;             /* 先上闸门，再播报 */
		Overspeed_Report();
	}
	else if(spd <= OVS_OFF)               /* ---------- 正常区 ---------- */
	{
		ovsCool = 0;                      /* 降速：撤闸门，下次立刻能播 */
		beepLeft = 0;                     /* 没响完的 3 声不再拖着响 */
		BEEP_OFF();
	}
	/* 95 < spd < 100：回差带，状态不动 */
}

void Overspeed_Task(void)
{
	/* 2026-11-19：闸门改按 10ms 拍递减。主循环 while(1) 开头固定 delay_ms(10)，
	 * 一轮实际 >= 10ms，每轮扣 10ms 只会慢不会快 —— 两次播报间隔最少 8s，
	 * 处理耗时增加只会让间隔更长，绝不会打断没播完的句子。 */
	if(ovsCool) ovsCool -= 10;
}

/*==============================================================
 * 函数：CarCtrl_Update
 * 说明：车辆控制中心「动力控制」执行器。主循环每 10ms 调用一次，
 *       把 0x072C（踏板/档位/模式/回收）与 0x0728（转向/等级）
 *       换算成 TB6612 的左右轮 PWM。
 *
 *   占空比 = max(加速踏板, 强度等级x10) x 模式系数
 *            + 加速/减速脉冲
 *            x (100 - 制动踏板)/100
 *            - 滑行回收等级
 *   结果限幅 0~100%，倒车再压到 CAR_REV_MAX(60%)。
 *   模式系数：经济 0.85 / 普通 1.00 / 运动 1.15
 *
 *   四重保护：
 *   1 斜坡：加速 2%/10ms，减速 4%/10ms，踩制动时 10%/10ms（0.1s 停稳）
 *   2 换向：行进中改方向先硬停 300ms，避免反电动势打穿 TB6612
 *   3 超时：500ms 收不到 0x0728/0x072C 就刹车，防止总线掉了车还在跑
 *   4 限幅：倒车 60%，制动踏板 >=95% 直接判停
 *==============================================================*/
void CarCtrl_Update(void)
{
	int base, pedal, level, step, steer, cloudDrive;

	/* ---- 0. CARON 整车使能门控：没启动车，一格都不许给 ----------------
	 * 使能源和动力源是两条独立信号：
	 *   使能 = 0x0324 ON 挡唤醒（Data[2] bit0）/ 云端 CARON 命令 -> carON
	 *   动力 = 0x0728 方向 + 0x072C 踏板
	 * 只判动力不判使能，就会出现「模拟器在拖踏板、车其实没启动，轮子却转了」。
	 *
	 * 为什么放在 10ms 节拍里判，而不是只在 case 0x324 里判：
	 *   1) CARON 掉线时（云端 OFF、CAN 断了）下一拍就能停，不用等下一帧；
	 *   2) 所有清零动作集中在一处，重新上电时状态是干净的。
	 * ----------------------------------------------------------------*/
	if(!carON)
	{
		carDuty       = 0;
		carTarget     = 0;
		carRevLock    = 0;
		carAccelPulse = 0;
		carDecelPulse = 0;
		carLastDir    = carDir;          /* 重新上电时别误判成「换向」 */
		carCloudTick  = 0;               /* 引擎没启动：云控档位一律作废 */
		CarRun_SetEnable(0);             /* 撤使能 + Lockdown：CCR 清零、PC0/1/3/4 全低 */
		carAct = CAR_ACT_OFF;
		return;
	}
	CarRun_SetEnable(1);                /* CARON 有效：放行动力链 */

	/* ---- 0.4 云控速度源活跃判定 --------------------------------------------
	 * 引擎启动(carON=1) 后收到过 CarSpeed 命令 -> carCloudTick>0，云端档位
	 * 优先直驱 PWM；30s 内没有新的 CarSpeed 命令则自动把动力权还给 CAN 车机。
	 * 这样「先启动引擎、再点加减速」一定能改变小车运行状态，即使现场
	 * CAN 模拟器在周期性发 0x0728/0x072C。倒计时放在这里是为了不受后面
	 * 各 early return（超时/换向/停车）影响，每个 10ms 拍稳定递减一格。 */
	if(carCloudTick) carCloudTick--;
	cloudDrive = (carCloudTick > 0 && carON) ? 1 : 0;

	/* ---- 0.5 云端 CarSpeed 速度源：CAN 无帧时生效，车机帧一来就让位 ----
	 * speedLevel>0：云控档位当油门（档位x10 = 目标占空比），方向固定前进；
	 * speedLevel==0：档位清零 = 停车档，走第 5 步的能耗制动。
	 * carCanSeen=1（CAN 模拟器/实车在发 0x0728/0x072C）时跳过本块，
	 * 动力控制权完全交回车机，云端只改显示车速，不抢方向盘。 */
	if(cloudDrive || !carCanSeen)
	{
		if(speedLevel > 0)
		{
			carDir    = 1;                 /* 云控只做前进档 */
			carLastDir = 1;                /* 别触发换向保护 */
		}
		else
		{
			carDir    = 0;                 /* 档位清零 = 停车档 */
			carLastDir = 0;
		}
		if(cloudDrive) carSteer = 0;      /* 云控期间不理会 CAN 转向，保证直行 */
	}

	if(carAccelPulse) carAccelPulse--;
	if(carDecelPulse) carDecelPulse--;

	/* ---- 1. 总线超时：模拟器一停发，500ms 内必须停住 ---- */
	if(carCanSeen && !cloudDrive)
	{
		if(carCanTick < 250) carCanTick++;
		if(carCanTick > CAR_CAN_TIMEOUT)
		{
			carDuty   = 0;
			carTarget = 0;
			CarRun_Brake();               /* 总线掉了：强制能耗制动 */
			carAct = CAR_ACT_TIMEOUT;
			return;
		}
	}

	/* ---- 2. 换向保护：还转着就先停稳，再换方向 ---- */
	if(carDir != carLastDir)
	{
		if(carDuty > 5) carRevLock = 30;        /* 300ms 死区 */
		carLastDir = carDir;
	}
	if(carRevLock)
	{
		carRevLock--;
		carDuty   = 0;
		carTarget = 0;
		CarRun_Brake();                   /* 换向先停稳，保护 TB6612 */
		carAct = CAR_ACT_REVLOCK;
		return;
	}

	/* ---- 3. 目标占空比 ---- */
	if((cloudDrive || !carCanSeen) && speedLevel > 0 && carDir != 0)
	{
		carTarget = (u8)(speedLevel * 10);   /* 云端 CarSpeed 直驱：档位1~10 -> 占空比10~100% */
	}
	else if(carDir == 0)
	{
		carTarget = 0;                          /* 停车档 */
	}
	else
	{
		/* 加速踏板：0x072C Data[1]，模拟器拖 50% 对应车速 60km/h */
		pedal = (int)carPedal;

		/* 等级兜底：只挂了挡、踏板还是 0 时，用 0x0728 的等级让车动起来 */
		level = (int)carLevel * 10;

		/* 驾驶模式缩放，两者一起乘，保证经济/运动都能压得住踏板 */
		if(carMode == 0)           /* 经济 */
		{
			pedal = pedal * 85 / 100;
			level = level * 85 / 100;
		}
		else if(carMode == 2)      /* 运动 */
		{
			pedal = pedal * 115 / 100;
			level = level * 115 / 100;
		}
		if(pedal > 100) pedal = 100;
		if(level > 100) level = 100;

		/* 踏板才是驾驶员意图。0x0728 的驱动等级 = round(车速/120*10)，是车速的
		 * 派生量而不是油门；直接取 max 会让「松了油门、车速还没掉下来」时
		 * 占空比依然顶在 100%，车会一直全速冲。这里改成：踏板为主，
		 * 等级只在「挂着挡、没踩踏板、车速还低」时做蠕行兜底。
		 *
		 * 为什么必须限车速（carLevel <= CAR_CREEP_LEVEL）：
		 *   模拟器的车速是「手动设定」的，点按钮才 ±10、拖踏板才重设，
		 *   松油门后 speed 不会自己衰减（car_control.py 的 self.speed 只在
		 *   按钮/滑块事件里改写）。所以把踏板拖回 0 时 level 还是松油门前的
		 *   值，若不加限制，车会一直以 25% 爬行，看起来像「松油门不停车」。
		 *   限到 level<=3（车速<=36km/h）后：低速蠕行保留（实车 D 挡怠速
		 *   爬行就是这样），高速松油门则直接回 0 让车停下。 */
		base = pedal;
		if (base == 0 && level > 0 && carLevel <= CAR_CREEP_LEVEL)
			base = (level > CAR_LEVEL_CREEP) ? CAR_LEVEL_CREEP : level;

		if(carAccelPulse) base += 10;           /* 加速请求：+1 档 */
		if(carDecelPulse) base -= 10;           /* 减速请求：-1 档 */

		/* 制动踏板按比例削弱，踩一半就掉一半动力 */
		if(carBrakePedal)
			base = base * (100 - (int)carBrakePedal) / 100;

		/* 松踏板 + 回收使能：按等级给一点滑行阻力，模拟动能回收 */
		if(carPedal == 0 && carRegenEn && carRegenLevel)
			base -= (int)carRegenLevel;

		if(base < 0)   base = 0;
		if(base > 100) base = 100;

		if(carDir == 2 && base > CAR_REV_MAX) base = CAR_REV_MAX;   /* 倒车限速 */
		if(carBrakePedal >= CAR_BRAKE_STOP)   base = 0;             /* 满制动 */

		carTarget = (u8)base;
	}

	/* ---- 4. 斜坡：逼近目标，避免一帧跳满把齿轮打坏 ---- */
	if(carDuty < carTarget)
	{
		if(carTarget - carDuty > 2) carDuty = (u8)(carDuty + 2);
		else                        carDuty = carTarget;
	}
	else if(carDuty > carTarget)
	{
		step = carBrakePedal ? 10 : 4;          /* 踩刹车降得快 */
		if(carDuty - carTarget > step) carDuty = (u8)(carDuty - step);
		else                           carDuty = carTarget;
	}

	/* ---- 5. 已停：停车档或踩了刹车用能耗制动，否则滑行 ----
	 * 差一点：停车档（0x0728 Data[1] bit0~1 = 0）和踩住制动踏板必须「刹」，
	 * 因为坡道上滑行会溜车；只有「挂着挡、松了踏板、还没起速」才滑行。 */
	if(carDuty == 0)
	{
		if(carDir == 0 || carBrakePedal >= CAR_BRAKE_MIN)
		{
			CarRun_Brake();
			carAct = CAR_ACT_BRAKE;
		}
		else
		{
			CarRun_Stop();
			carAct = CAR_ACT_COAST;
		}
		return;
	}

	/* ---- 6. 动作分派：把「方向 + 占空比 + 转角」翻成 carrun 的动作函数 ----
	 * 为什么不直接在 parseCanValue() 的 case 0x728 里调 CarRun_Forward()：
	 *   1) 0x0728 / 0x072C 是 100ms 周期，一帧一跳 = 10Hz 突变，减速箱会打齿；
	 *   2) 动力是 6 个来源合成的（踏板、等级兜底、加减速脉冲、制动踏板、
	 *      驾驶模式、能量回收），必须先合成出唯一目标值再走斜坡，
	 *      这件事在解析函数里做不到；
	 *   3) 解析函数跑在 CAN 收帧路径上，那里只该赋值；动电机放在 10ms 节拍。
	 * 所以分工是：解析写变量 -> 这里算目标并分派 -> carrun 执行。
	 */
	steer = (carDir == 2) ? -carSteer : carSteer;   /* 倒车时左右要反过来 */
	if(steer >  100) steer =  100;
	if(steer < -100) steer = -100;

	if(carDir == 2)                                  /* ---------- 倒车 -------- */
	{
		if(steer == 0)
		{
			CarRun_Back(carDuty);                    /* 直倒 */
			carAct = CAR_ACT_BACK;
		}
		else
		{
			CarRun_Arc(-(int16_t)carDuty, (int8_t)steer);   /* 倒车画弧 */
			carAct = CAR_ACT_BACK_ARC;
		}
	}
	else if(steer < 0)                               /* ---------- 前进左转 --- */
	{
		CarRun_Arc((int16_t)carDuty, (int8_t)steer);
		carAct = CAR_ACT_LEFT;
	}
	else if(steer > 0)                               /* ---------- 前进右转 --- */
	{
		CarRun_Arc((int16_t)carDuty, (int8_t)steer);
		carAct = CAR_ACT_RIGHT;
	}
	else                                             /* ---------- 前进直行 --- */
	{
		CarRun_Forward(carDuty);
		carAct = CAR_ACT_FWD;
	}
}

u8 parseCanValue(u8 *buf,u32 StdId)
{		   		   
	switch(StdId){
		case 0x727:
			//		车速信号
			//		整车平均能量消耗
		//解析车速 车速是727id的对应的第5个字节
		//printf("speed = %d\r\v", buf[4]);
			spdRaw = (buf[3]<<8) | buf[4];	/* 车速 16 位大端 */
			carSpeed = (u8)spdRaw;	/* 含 0 也更新：原 !=0 过滤会让停车时屏幕卡在最后值 */
			LCD_ShowNum(10+72,140,carSpeed,3,16);	/* 收到车速帧即刻刷新，不等 MQTT_report 的 1s 节拍 */
			if(spdRaw != spdLast){ spdLast = spdRaw; printf("[SPD] raw=%d carSpeed=%d\r\n", spdRaw, carSpeed); }
			/* 超速提醒交给 Overspeed_Check() 判「这一帧该不该播」。
			 * 原来这里是每帧无条件发 0x16 + Beep_Start(3)，0x0727 是
			 * 100ms 周期帧 -> 每秒重触发 10 次，语音板不断从句首重播，
			 * 听到的就是结巴。
			 *
			 * 传本帧原始车速 buf[4]，不要传 carSpeed：上一行有「0 不更新」
			 * 的过滤，车停稳后 carSpeed 会卡在最后一次非零值上，
			 * 拿它判超速的话退出不了超速状态。 */
			Overspeed_Check((buf[3]<<8) | buf[4]);
		  if(buf[6]!=0)	
			{
				/* 协议 3.6：整车平均能量消耗 = Data[6] 直接值 0~60（每百公里耗电度数）
				 * 2026-11-19 修正：原来 ceil(buf[6]*60/153)+1 把直接值又换算了一遍，
				 * 模拟器发 46 -> 显示 19。Data[6] 本身就是度数，直接取值 */
				engyPer100 = buf[6];
			}
			break;
		case 0x560:
			//0x0560 动力电池剩余电量
			//printf("energy = %d\r\v", buf[1]); 
		  energy = buf[1]*100/255;  
			/* 低电量提醒同样只播「一次进入」：0x0560 也是 100ms 周期帧，
			 * 原来每帧 Beep_Start(3) 会把蜂鸣器复位成一直响。 */
			if(energy <= 20)
			{
				if(!lowBatLatch)
				{
					lowBatLatch = 1;
					usart_su_TXpacket[0] = 0XAA;
					usart_su_TXpacket[1] = 0X55;
					usart_su_TXpacket[2] = 0x11;
					usart_su_TXpacket[3] = 0X55;
					usart_su_TXpacket[4] = 0XAA;
					usart_send2su_array(usart_su_TXpacket, 5);
					Beep_Start(3);                /* 非阻塞 3 声，见 Beep_Task() */
				}
			}
			else
			{
				lowBatLatch = 0;                  /* 电量回升：下次低电量再提醒 */
				beepLeft = 0;
				BEEP_OFF();
			}
			break;
		case 0x728:
			/* 0x0728 车辆控制信号（PC -> 车机），11 位标准帧
			 *   Data[0] bit0 左转向灯  bit1 右转向灯  bit2 大灯开关  bit3~4 大灯模式
			 *           bit5 双闪      bit6 制动灯    bit7 倒车灯
			 *   Data[1] bit0~1 行驶方向 0=停止 1=前进 2=倒退 3=保留
			 *           bit2 加速请求  bit3 减速请求
			 *   Data[2] 转向角度 int8 -100~100（负=左 正=右）
			 *   Data[3] bit0~3 驱动强度等级 0~10    bit4~7 报文计数
			 *   Data[4]~Data[7] 保留
			 */
			carLampL     =  buf[0]       & 0x01;      // 左转向灯
			carLampR     = (buf[0] >> 1) & 0x01;      // 右转向灯
			carHead      = (buf[0] >> 2) & 0x01;      // 大灯
			carHazard    = (buf[0] >> 5) & 0x01;      // 双闪
			carBrakeLamp = (buf[0] >> 6) & 0x01;      // 制动灯
			carRevLamp   = (buf[0] >> 7) & 0x01;      // 倒车灯

			carDir   =  buf[1] & 0x03;                // 行驶方向
			carSteer = (int)buf[2];                   // 转向角度，先按无符号取
			if(carSteer > 127) carSteer -= 256;       // 再转成有符号 -100~+100
			carLevel =  buf[3] & 0x0F;                // 驱动强度等级（车速派生）
			if(carLevel > 10)  carLevel = 10;

			/* 加速/减速请求是 3 帧短脉冲（100ms 周期 = 300ms），
			 * 这里保持 30 x 10ms，主循环里递减，保证脉冲不会漏掉 */
			if(buf[1] & 0x04) carAccelPulse = 30;
			if(buf[1] & 0x08) carDecelPulse = 30;

			if(carDir == 3) carDir = 0;               // 保留值当停车
			carCanSeen = 1;                           // 总线还活着，清超时
			carCanTick = 0;
			break;

		case 0x72C:
			/* 0x072C 动力驱动指令（PC -> 车机），11 位标准帧，100ms 周期
			 *   Data[0] bit0~1 行驶方向 0=停止 1=前进 2=倒退 3=保留
			 *           bit2 加速请求  bit3 减速请求  bit4 制动请求
			 *           bit5 能量回收使能  bit6~7 驱动模式 0=经济 1=普通 2=运动
			 *   Data[1] 加速踏板开度 0~100 %
			 *   Data[2] 制动踏板开度 0~100 %
			 *   Data[3]~Data[4] 目标车速 0~300 km/h（大端，高字节在前）
			 *   Data[5] 驱动扭矩等级 0~10（模拟器里会被车速覆盖，不采用）
			 *   Data[6] 能量回收等级 0~10
			 *   Data[7] 报文计数
			 *
			 * 这是「动力控制」的主帧：踏板才是驾驶员意图，0x0728 的
			 * drive_level 只是车速派生量，两者在模拟器里恰好同步，但
			 * 真实车上必须靠踏板。
			 */
			carDir        =  buf[0]       & 0x03;      // 行驶方向
			carRegenEn    = (buf[0] >> 5) & 0x01;      // 能量回收使能
			carMode       = (buf[0] >> 6) & 0x03;      // 驱动模式
			carPedal      =  buf[1];                   // 加速踏板
			carBrakePedal =  buf[2];                   // 制动踏板
			carTgtSpeed   = ((u16)buf[3] << 8) | buf[4];   // 目标车速，大端
			carRegenLevel =  buf[6] & 0x0F;            // 回收等级

			if(carPedal      > 100) carPedal      = 100;
			if(carBrakePedal > 100) carBrakePedal = 100;
			if(carRegenLevel > 10)  carRegenLevel = 10;
			if(carMode       > 2)   carMode       = 1;

			/* 加速 / 减速请求同样是短脉冲，保持 300ms */
			if(buf[0] & 0x04) carAccelPulse = 30;
			if(buf[0] & 0x08) carDecelPulse = 30;

			if(carDir == 3) carDir = 0;                // 保留值当停车
			carCanSeen = 1;
			carCanTick = 0;
			break;
		case 0x72A:
			/* 0x072A 车门：Data[0] bit0~3 四门、bit4 后备箱（控制中心周期帧） */
			Can_Door_Set(1, (buf[0] & 0x1F) ? 1 : 0);
			break;
		case 0x72B:
			/* 0x072B 灯光：Data[0] bit2~3 = 0关 1示宽 2近光 3远光 */
			Can_Head_Apply(((buf[0] >> 2) & 0x03) != 0);
			break;
		case 0x72F:
			/* 0x072F 空调控制：解析后回 0x672，模拟器可见状态反馈 */
			Can_Ac_72F_Apply(buf);
			break;
		case 0x590:
			//后除雾开关状态
			break;
		case 0x324:
			/* 语音启动后，模拟器可能继续发送 bit0=0 的默认帧。
			 * 这些 OFF 帧不能覆盖语音 ON，直到收到语音关闭。 */
			canEngTotal++;
			if(voiceEngineHoldOn && ((buf[2] & 0x01) == 0))
			{
				printf("[ENG-CAN] ignore OFF while voice ON hold\r\n");
				break;
			}
#if ENG_DEBUG
			if(carON != ((buf[2] & 0x01) ? 1 : 0))
				printf("get the engin: state -> %d\r\n", (buf[2] & 0x01) ? 1 : 0);
#endif
			Engine_Apply((buf[2] & 0x01) ? 1 : 0);
			break;
		case 0x725:
//			整车工况能量流
//			每公里标志位
//			整车故障状态
//			E 挡默认能量回收强度设置状态
//			D 挡默认能量回收强度设置状态
//			能量流等级
//			电量低提醒
//			车门开启提醒
			/* 车门提醒位：0x0725 与 0x072A 并存，谁变谁生效；
			 * 不再用 canDoorLatch 屏蔽 —— 0x072A 是周期帧，一旦收到就永久压制 0x0725。*/
			/* 0x0725 车门开启提醒位 → 与 0x072A 同一入口：显示+播报+上报 */
			Can_Door_Set(0, (buf[3] & 0x02) ? 1 : 0);
			break;
		case 0x726:
			//ODO 总里程
			break;
		case 0x401:
			//电池管理系统通信
			//电子温控系统通信
			//车联网系统通信
			//整车控制器通信
			break;
		default:
			break;

	}
	return 1;	
}


/* 2026-11 改造：旧版 MQTT_Init/_net/_mqtt 已整体移除，
 * WiFi/MQTT 初始化改为 USER\main.c 中直接调用
 * WIFI_Init()（AT应答式）+ MQTT_Init()（自建报文+等待应答），
 * 见 HARDWARE\wifi\wifi.c 与 HARDWARE\mqtt\mqtt.c。 */













