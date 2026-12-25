#include "stm32f10x.h"
#include "carrun.h"
#if CAR_SELFTEST
#include "delay.h"
#include "usart.h"
#endif

/* ---------- PWM 右轮引脚映射（见 carrun.h 的 CAR_PWM_R） ---------- */
#if   CAR_PWM_R == 0
#define CAR_PWM_R_PORT      GPIOB
#define CAR_PWM_R_PIN       GPIO_Pin_7
#define CAR_PWM_R_OC_INIT() TIM_OC2Init(TIM4, &TIM_OCInitStructure)
#define CAR_PWM_R_OC_PRE()  TIM_OC2PreloadConfig(TIM4, TIM_OCPreload_Enable)
#define CAR_PWM_R_SET(v)    TIM_SetCompare2(TIM4, (uint16_t)(v))
#elif CAR_PWM_R == 1
#define CAR_PWM_R_PORT      GPIOB
#define CAR_PWM_R_PIN       GPIO_Pin_9
#define CAR_PWM_R_OC_INIT() TIM_OC4Init(TIM4, &TIM_OCInitStructure)
#define CAR_PWM_R_OC_PRE()  TIM_OC4PreloadConfig(TIM4, TIM_OCPreload_Enable)
#define CAR_PWM_R_SET(v)    TIM_SetCompare4(TIM4, (uint16_t)(v))
#else
#define CAR_PWM_R_PORT      GPIOA
#define CAR_PWM_R_PIN       GPIO_Pin_1
#define CAR_PWM_R_OC_INIT() TIM_OC2Init(TIM2, &TIM_OCInitStructure)
#define CAR_PWM_R_OC_PRE()  TIM_OC2PreloadConfig(TIM2, TIM_OCPreload_Enable)
#define CAR_PWM_R_SET(v)    TIM_SetCompare2(TIM2, (uint16_t)(v))
#endif

/* ---------- 方向与待机脚 ---------- */
#define AIN1(x)   ((x) ? GPIO_SetBits(GPIOC, GPIO_Pin_0) : GPIO_ResetBits(GPIOC, GPIO_Pin_0))
#define AIN2(x)   ((x) ? GPIO_SetBits(GPIOC, GPIO_Pin_1) : GPIO_ResetBits(GPIOC, GPIO_Pin_1))
#define BIN1(x)   ((x) ? GPIO_SetBits(GPIOC, GPIO_Pin_3) : GPIO_ResetBits(GPIOC, GPIO_Pin_3))
#define BIN2(x)   ((x) ? GPIO_SetBits(GPIOC, GPIO_Pin_4) : GPIO_ResetBits(GPIOC, GPIO_Pin_4))
#if CAR_USE_STBY
#define STBY(x)   ((x) ? GPIO_SetBits(GPIOE, GPIO_Pin_2) : GPIO_ResetBits(GPIOE, GPIO_Pin_2))
#else
#define STBY(x)   ((void)(x))       /* PE2 没接 STBY：这句编成空操作 */
#endif

static int16_t car_left  = 0;   /* 上层下发的左轮指令，单位：% */
static int16_t car_right = 0;   /* 上层下发的右轮指令 */
static int16_t car_out_l = 0;   /* 实际写进 CCR1 的值 */
static int16_t car_out_r = 0;   /* 实际写进 CCR2 的值 */
static uint8_t car_enabled = 0; /* CARON 整车使能：0=锁死（上电默认），1=放行 */

/* 限幅 */
static int16_t car_limit(int16_t v)
{
	if (v > CAR_SPEED_MAX) return CAR_SPEED_MAX;
	if (v < CAR_SPEED_MIN) return CAR_SPEED_MIN;
	return v;
}

/*==============================================================
 * 函数：car_shape
 * 说明：把「-100~100 的指令」整形为「-CAR_DUTY_MAX~+CAR_DUTY_MAX 的输出」
 *       1) 乘增益，补偿左右电机转速差
 *       2) 限总上限，压住「车太快」
 *       3) 死区抬升，让低占空比能起转（幅度为 0 时仍然输出 0，不会自己转）
 *==============================================================*/
static int16_t car_shape(int16_t v, uint8_t gain)
{
	int16_t mag, sgn;

	if (v == 0) return 0;

	sgn = (v > 0) ? 1 : -1;
	mag = (v > 0) ? v : (int16_t)(-v);

	mag = (int16_t)((int32_t)mag * (int32_t)gain / 100);     /* 左右增益 */
	if (mag > CAR_DUTY_MAX) mag = CAR_DUTY_MAX;              /* 总上限 */
	if (mag < 0) mag = 0;

#if (CAR_DEADZONE > 0)
	if (mag > 0)
		mag = (int16_t)(CAR_DEADZONE +
		      (int32_t)(CAR_DUTY_MAX - CAR_DEADZONE) * mag / CAR_DUTY_MAX);
#endif

	return (int16_t)(sgn * mag);
}

#if CAR_SELFTEST
/*==============================================================
 * 上电分通道巡检：轮胎必须悬空
 *   每步 1.5 秒，串口打印步名与左右给定值，跑完自动停。
 *   判断方法：哪一步轮子没反应，就说明那一路（MCU 引脚 / 杜邦线 / 驱动片）
 *   有问题；两步都正常但双轮不转，才是供电带不动。
 *==============================================================*/
static void car_selftest(void)
{
	static const char *nm[8] = { "LEFT  30%", "LEFT  100%", "RIGHT 30%", "RIGHT 100%",
	                             "BOTH  60%", "LEFT  -60%", "RIGHT -60%", "STOP" };
	static const int16_t seq[8][2] = { { 30, 0 }, { 100, 0 }, { 0, 30 }, { 0, 100 },
	                                   { 60, 60 }, { -60, 0 }, { 0, -60 }, { 0, 0 } };
	u8 i;

	printf("\r\n[ST] chassis channel check start (wheels up!)\r\n");
	CarRun_SetEnable(1);            /* 巡检属台架动作，临时放行，跑完立即撤销 */
	for (i = 0; i < 8; i++)
	{
		printf("[ST] %-11s L=%4d R=%4d\r\n", nm[i], seq[i][0], seq[i][1]);
		CarRun_SetSpeed(seq[i][0], seq[i][1]);
		delay_ms(1500);
	}
	CarRun_Stop();
	CarRun_SetEnable(0);            /* 巡检结束，回到锁死态 */
	printf("[ST] done\r\n");
}
#endif

/*==============================================================
 * 函数：CarRun_SafeState
 * 说明：把底盘驱动打到「绝对不动」的安全态，代价极小，可随时调用。
 *       只开 APB2 的 GPIO 时钟，不配置定时器、不碰复用功能。
 *
 *       为什么要单独有这么一个函数：
 *       复位后 PB6/PB7 是浮空输入。板载 24C02 挂在 I2C1（就是 PB6/PB7）
 *       上，4.7k 上拉把这两根线拉到 3.3V；只要 STBY 是高（没接时模块上
 *       通常是跳线帽并在 VCC），TB6612 立刻按 100% 占空比驱动电机。
 *       所以「上电就转」不是 PWM 配置错了，是这之前引脚一直在飘。
 *==============================================================*/
void CarRun_SafeState(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB
	                     | RCC_APB2Periph_GPIOC | RCC_APB2Periph_GPIOE, ENABLE);

	/* 1. 方向脚先全部拉低 = 滑行（两个方向位都为 0，绕组不导通） */
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_3 | GPIO_Pin_4;
	GPIO_ResetBits(GPIOC, GPIO_InitStructure.GPIO_Pin);   /* 先写 ODR，再切输出，无毛刺 */
	GPIO_Init(GPIOC, &GPIO_InitStructure);

	/* 2. 两路 PWM 脚先当普通推挽输出拉低，把上拉压下去，
	 *    TB6612 的 PWMA/PWMB 立刻看到 0V（= 0% 占空比） */
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6;                 /* 左轮 PWMA 固定 PB6 */
	GPIO_ResetBits(GPIOB, GPIO_InitStructure.GPIO_Pin);
	GPIO_Init(GPIOB, &GPIO_InitStructure);

	GPIO_InitStructure.GPIO_Pin = CAR_PWM_R_PIN;              /* 右轮 PWMB，见 CAR_PWM_R */
	GPIO_ResetBits(CAR_PWM_R_PORT, GPIO_InitStructure.GPIO_Pin);
	GPIO_Init(CAR_PWM_R_PORT, &GPIO_InitStructure);

#if CAR_USE_STBY
	/* 3. 接了 STBY 就顺手拉低，双保险 */
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2;
	GPIO_ResetBits(GPIOE, GPIO_InitStructure.GPIO_Pin);
	GPIO_Init(GPIOE, &GPIO_InitStructure);
#endif
}

/*==============================================================
 * 函数：CarRun_Init
 * 说明：PB6/PB7 -> TIM4_CH1/CH2 复用推挽；PC0/PC1/PC3/PC4 方向脚；
 *       PE2 = STBY（仅在 CAR_USE_STBY=1 时使用）。
 *
 *       顺序是本函数的关键，不能随手调换：
 *         安全电平 -> 定时器时基 -> 两路 CCR 清 0 并启动 -> 才切复用
 *       如果先切复用再配定时器，中间那几个微秒里 CCxE 还没打开，引脚
 *       是高阻，上拉又把 PWMA/PWMB 抬到高电平 —— 电机会抽一下。
 *==============================================================*/
void CarRun_Init(void)
{
	GPIO_InitTypeDef        GPIO_InitStructure;
	TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
	TIM_OCInitTypeDef       TIM_OCInitStructure;

	/* 1. 先把引脚钉在安全电平（幂等，main 开头已经调过一次） */
	CarRun_SafeState();

	/* 2. 时基：72M / (35+1) / (99+1) = 20kHz，和空调风扇 PWM 同一套参数 */
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);
#if CAR_PWM_R == 2
	/* 右轮借 TIM2_CH2：时基由 Motor_Init() 配好（同为 20kHz、100 档），
	 * 这里只补时钟，不重配 PSC/ARR —— 否则会把风扇频率一起改掉。 */
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
#endif

	TIM_TimeBaseStructure.TIM_Period            = 100 - 1;   /* ARR：0~99 共 100 档 */
	TIM_TimeBaseStructure.TIM_Prescaler         = 36 - 1;    /* PSC */
	TIM_TimeBaseStructure.TIM_ClockDivision     = TIM_CKD_DIV1;
	TIM_TimeBaseStructure.TIM_CounterMode       = TIM_CounterMode_Up;
	TIM_TimeBaseStructure.TIM_RepetitionCounter = 0;
	TIM_TimeBaseInit(TIM4, &TIM_TimeBaseStructure);

	/* 3. 两路 PWM 模式 1，初始占空比 0 */
	TIM_OCStructInit(&TIM_OCInitStructure);
	TIM_OCInitStructure.TIM_OCMode      = TIM_OCMode_PWM1;
	TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
	TIM_OCInitStructure.TIM_OCPolarity  = TIM_OCPolarity_High;
	TIM_OCInitStructure.TIM_Pulse       = 0;

	TIM_OC1Init(TIM4, &TIM_OCInitStructure);    /* CH1 -> PB6 -> PWMA 左轮 */
	CAR_PWM_R_OC_INIT();                        /* 右轮 PWMB，通道见 CAR_PWM_R */

	TIM_OC1PreloadConfig(TIM4, TIM_OCPreload_Enable);
	CAR_PWM_R_OC_PRE();
	TIM_ARRPreloadConfig(TIM4, ENABLE);         /* 改 ARR 下一周期生效，避免撕裂 */

	/* 4. 比较值钉 0 再启动，保证引脚一接管就是低电平 */
	TIM_SetCompare1(TIM4, 0);
	CAR_PWM_R_SET(0);

	/* 兜底：TIM4 只当 PWM 用，不允许任何更新中断打断波形。
	 * 历史坑：USMART 的 runtime 统计默认也挂在 TIM4 上（usmart.h 里
	 * USMART_ENTIMX_SCAN=1），usmart_dev.init() 会把 TIM4 配成 10kHz 并开
	 * 更新中断；随后 CarRun_Init() 虽然改了时基，中断却还开着，
	 * TIM4_IRQHandler 里 TIM_SetCounter(TIM4,0) 每个周期都把计数器清零，
	 * 占空比被拉大 —— 表现就是「同样的 duty，轮子转得飞快」。
	 * usmart 已迁到 TIM7，这里再显式关一次，避免以后有人改回去。 */
	TIM_ITConfig(TIM4, TIM_IT_Update | TIM_IT_Trigger, DISABLE);

	TIM_Cmd(TIM4, ENABLE);

	/* 5. 定时器已经稳定输出低电平，这时才把两路 PWM 脚切成复用推挽 */
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

	GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_6;
	GPIO_Init(GPIOB, &GPIO_InitStructure);

	GPIO_InitStructure.GPIO_Pin   = CAR_PWM_R_PIN;
	GPIO_Init(CAR_PWM_R_PORT, &GPIO_InitStructure);

	car_left  = 0;
	car_right = 0;
	car_out_l = 0;
	car_out_r = 0;

#if CAR_USE_STBY
	STBY(1);                                    /* 唤醒 TB6612，此时占空比 0 */
#endif
	CarRun_Stop();                              /* 方向脚全低 + CCR 0，最终确认 */
	car_enabled = 0;                            /* 上电默认不给油：等 CARON 才放行 */

#if CAR_SELFTEST
	car_selftest();                             /* 轮胎必须悬空，跑完自动停 */
#endif
}

/*==============================================================
 * 函数：CarRun_SetSpeed
 * 参数：left / right  -100 ~ +100，正=前进，负=后退
 * 说明：单轮方向真值表  AIN1 AIN2
 *         正转  1    0
 *         反转  0    1
 *         滑行  0    0
 *         刹车  1    1
 *==============================================================*/
void CarRun_SetSpeed(int16_t left, int16_t right)
{
	int16_t lo, ro;

	/* CARON 门控：没有整车使能就一格都不给。
	 * 放在最前面而不是在各动作函数里判，是为了让 Forward/Back/Arc/Turn/Spin
	 * 这些上层入口全部自动继承 —— 少写一处就少一个「忘了判断导致车窜出去」。 */
	if (!car_enabled)
	{
		CarRun_Lockdown();          /* CCR 0 + 四方向脚全低，连方向脚都不抬 */
		return;
	}

	left  = car_limit(left  + CAR_TRIM_L);
	right = car_limit(right + CAR_TRIM_R);

	lo = car_shape(left,  CAR_GAIN_L);
	ro = car_shape(right, CAR_GAIN_R);

	/* 左轮 */
	if (lo >= 0) { AIN1(1); AIN2(0); TIM_SetCompare1(TIM4, (uint16_t)lo);  }
	else         { AIN1(0); AIN2(1); TIM_SetCompare1(TIM4, (uint16_t)(-lo)); }

	/* 右轮 */
	if (ro >= 0) { BIN1(1); BIN2(0); CAR_PWM_R_SET((uint16_t)ro); }
	else         { BIN1(0); BIN2(1); CAR_PWM_R_SET((uint16_t)(-ro)); }

	car_left  = left;
	car_right = right;
	car_out_l = lo;
	car_out_r = ro;
}

/* 滑行停车：切断驱动，靠惯性停下 */
void CarRun_Stop(void)
{
	AIN1(0); AIN2(0); BIN1(0); BIN2(0);
	TIM_SetCompare1(TIM4, 0);
	CAR_PWM_R_SET(0);
	car_left  = 0;
	car_right = 0;
	car_out_l = 0;
	car_out_r = 0;
}

/* 刹车：两方向位同时为高，电机绕组被短路，能耗制动，停得更干脆（TB6612 支持） */
void CarRun_Brake(void)
{
	AIN1(1); AIN2(1); BIN1(1); BIN2(1);
	TIM_SetCompare1(TIM4, 0);
	CAR_PWM_R_SET(0);
	car_left  = 0;
	car_right = 0;
	car_out_l = 0;
	car_out_r = 0;
}

/* 急停：接 STBY 就拉低进待机（H 桥高阻）；没接就靠占空比 0 + 双方向位高的能耗制动 */
void CarRun_EmergencyStop(void)
{
#if CAR_USE_STBY
	TIM_SetCompare1(TIM4, 0);
	CAR_PWM_R_SET(0);
	AIN1(0); AIN2(0); BIN1(0); BIN2(0);
	STBY(0);
#else
	/* PE2 空着，TB6612 始终使能，只能能耗制动：绕组被短路，停得比滑行快 */
	AIN1(1); AIN2(1); BIN1(1); BIN2(1);
	TIM_SetCompare1(TIM4, 0);
	CAR_PWM_R_SET(0);
#endif
	car_enabled = 0;                /* 急停连使能一起撤，必须重新 CARON 才能再动 */
	car_left  = 0;
	car_right = 0;
	car_out_l = 0;
	car_out_r = 0;
}

/* 解除急停（只对接了 STBY 的情况有意义） */
void CarRun_Enable(void)
{
#if CAR_USE_STBY
	STBY(1);
#endif
}

/*==============================================================
 * 锁死态：CARON=0 时的唯一状态
 *   CCR1/CCR2 = 0，四个方向脚全低。
 *   注意顺序：先撤使能标志，再清 CCR 和方向脚 —— 反过来的话，两步之间
 *   若被主循环插进来一次 SetSpeed，会短暂把方向脚又拉起来。
 *==============================================================*/
void CarRun_Lockdown(void)
{
	car_enabled = 0;
#if CAR_USE_STBY
	STBY(0);
#endif
	TIM_SetCompare1(TIM4, 0);
	CAR_PWM_R_SET(0);
	AIN1(0); AIN2(0); BIN1(0); BIN2(0);
	car_left  = 0;
	car_right = 0;
	car_out_l = 0;
	car_out_r = 0;
}

uint8_t CarRun_IsLocked(void)
{
	return (uint8_t)(!car_enabled);
}

/*==============================================================
 * 整车使能（CARON）：软件动力链的总闸
 *   on=1 放行；on=0 立即打断输出并能耗制动。
 *   注意它不改 PWM 和方向脚的底层状态，只决定 SetSpeed 是否执行 ——
 *   所以撤销使能后 TB6612 不会残留上一个占空比（Brake 已把 CCR 清零）。
 *==============================================================*/
void CarRun_SetEnable(uint8_t on)
{
	if (on)
	{
		car_enabled = 1;
#if CAR_USE_STBY
		STBY(1);                    /* 之前急停拉低过 STBY，这里要重新唤醒 */
#endif
	}
	else
	{
		CarRun_Lockdown();          /* 撤使能 + CCR 0 + 方向脚全低 */
	}
	}

uint8_t CarRun_IsEnabled(void)
{
	return car_enabled;
}

/* 直行 */
void CarRun_Forward(uint8_t speed)
{
	if (speed > CAR_SPEED_MAX) speed = CAR_SPEED_MAX;
	CarRun_SetSpeed((int16_t)speed, (int16_t)speed);
}

/* 倒车 */
void CarRun_Back(uint8_t speed)
{
	if (speed > CAR_SPEED_MAX) speed = CAR_SPEED_MAX;
	CarRun_SetSpeed(-(int16_t)speed, -(int16_t)speed);
}

/* 行进中左转：左轮降到 1/3，右轮全速，画弧线 */
void CarRun_TurnLeft(uint8_t speed)
{
	if (speed > CAR_SPEED_MAX) speed = CAR_SPEED_MAX;
	CarRun_SetSpeed((int16_t)(speed / 3), (int16_t)speed);
}

/* 行进中右转 */
void CarRun_TurnRight(uint8_t speed)
{
	if (speed > CAR_SPEED_MAX) speed = CAR_SPEED_MAX;
	CarRun_SetSpeed((int16_t)speed, (int16_t)(speed / 3));
}

/* 原地左转：左轮反转、右轮正转 */
void CarRun_SpinLeft(uint8_t speed)
{
	if (speed > CAR_SPEED_MAX) speed = CAR_SPEED_MAX;
	CarRun_SetSpeed(-(int16_t)speed, (int16_t)speed);
}

/* 原地右转 */
void CarRun_SpinRight(uint8_t speed)
{
	if (speed > CAR_SPEED_MAX) speed = CAR_SPEED_MAX;
	CarRun_SetSpeed((int16_t)speed, -(int16_t)speed);
}

/* 任意差速：把连续转角折算成左右轮速度
 *   d = |speed| * |steer| / 200
 *   steer > 0（右转）：左轮快、右轮慢     steer < 0（左转）：左轮慢、右轮快
 *   内侧最低到 50%（steer=100 时），不会出现一侧停转的「原地磨地」
 *   限幅交给 car_limit()，所以外侧即使被截到 100 也只是弧线更急，不会越界 */
void CarRun_Arc(int16_t speed, int8_t steer)
{
	int16_t mag, d, l, r;

	if (speed >  CAR_SPEED_MAX) speed =  CAR_SPEED_MAX;
	if (speed < CAR_SPEED_MIN) speed = CAR_SPEED_MIN;
	if (steer >  100) steer =  100;
	if (steer < -100) steer = -100;

	mag = (speed < 0) ? -speed : speed;          /* 幅值，保留方向在后面 */
	d   = mag * ((steer < 0) ? -steer : steer) / 200;

	if (steer > 0)       { l = mag + d; r = mag - d; }   /* 右转 */
	else if (steer < 0)  { l = mag - d; r = mag + d; }   /* 左转 */
	else                 { l = mag;     r = mag;     }

	if (speed < 0) { l = -l; r = -r; }           /* 倒车：整体取负 */

	CarRun_SetSpeed(l, r);
}

/* 台架排查：只驱动一侧，用来判断是 MCU 侧还是功率侧 */
void CarRun_TestChannel(uint8_t ch, uint8_t duty)
{
	if (duty > CAR_SPEED_MAX) duty = CAR_SPEED_MAX;

	if (ch == 1)      CarRun_SetSpeed((int16_t)duty, 0);
	else if (ch == 2) CarRun_SetSpeed(0, (int16_t)duty);
	else              CarRun_SetSpeed((int16_t)duty, (int16_t)duty);
}

int16_t CarRun_GetLeft(void)
{
	return car_left;
}

int16_t CarRun_GetRight(void)
{
	return car_right;
}

int16_t CarRun_GetOutLeft(void)
{
	return car_out_l;
}

int16_t CarRun_GetOutRight(void)
{
	return car_out_r;
}
