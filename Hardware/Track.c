#include "Track.h"
#include "ADS1115.h"                /* 驱动接口：Init / Start / TryRead */
#include "Tick.h"
#include "speed.h"

/* ============================================================================
 * 模块状态
 * ==========================================================================*/

/* 采样调度状态机 */
#define TRK_ST_IDLE     0           /* 等下一组的启动时刻 */
#define TRK_ST_WAIT     1           /* 已启动一路，等它转换完 */

static uint8_t  s_st;               /* 当前状态 TRK_ST_xxx */
static uint8_t  s_ch;               /* 本组正在采的通道 */
static uint32_t s_t_grp;            /* 上一组的启动时刻 */
static uint32_t s_t_poll;           /* 上一次轮询 TryRead 的时刻 */
static uint32_t s_t_ch;             /* 本路启动的时刻，用来算超时 */
static uint8_t  s_fail;             /* 连续失败的组数 */
static uint8_t  s_valid;            /* 1 = 最近一组数据可信 */
static uint8_t  s_first;            /* 1 = 还没收到过整组，滤波器直接吃第一组 */

/* 数据 */
static int16_t  s_grp[TRACK_CH_NUM];    /* 本组原始值，收一路填一路 */
static int32_t  s_filt[TRACK_CH_NUM];   /* 低通后的原始值，对外发布 */
static int16_t  s_norm[TRACK_CH_NUM];   /* 归一化强度 0 ~ 1000 */
static int16_t  s_white[TRACK_CH_NUM];  /* 白底标定值 */
static int16_t  s_black[TRACK_CH_NUM];  /* 黑线标定值 */

/* 控制 */
static uint8_t  s_en;               /* 1 = 循迹接管电机 */
static uint8_t  s_lost;             /* 1 = 丢线或数据失效 */
static int16_t  s_pos;              /* 最近一次线位置 -1000 ~ +1000 */
static int16_t  s_base;             /* 直行基准速度 mm/s */
static int16_t  s_diff;             /* 满偏轮速差 mm/s */
static uint32_t s_t_ctl;            /* 上一次控制的时刻 */

/* ============================================================================
 * 内部函数
 * ==========================================================================*/

/**
 * @brief  把一路原始码值换算成 0~1000 的压线强度
 * @param  ch  通道号
 * @param  raw 原始码值
 * @return 0（白底）~ 1000（压线）；黑白标定点重合时返回 0
 * @note   分子分母都带符号，所以黑线读数比白底高还是低都能算，
 *         不需要额外的极性宏。
 */
static int16_t Track_Normalize(uint8_t ch, int32_t raw)
{
	int32_t den;
	int32_t num;
	int32_t s;

	den = (int32_t)s_black[ch] - (int32_t)s_white[ch];
	if (den == 0)
	{
		return 0;
	}

	num = raw - (int32_t)s_white[ch];
	s   = num * 1000 / den;

	if (s < 0)
	{
		s = 0;
	}
	if (s > 1000)
	{
		s = 1000;
	}
	return (int16_t)s;
}

/**
 * @brief  把算好的左右轮目标交给速度环
 * @param  l 左轮目标 mm/s，带符号
 * @param  r 右轮目标 mm/s，带符号
 * @return 无
 * @note   只写目标，不开关闭环；速度环没使能时调用不会有动作。
 */
static void Track_Apply(int32_t l, int32_t r)
{
	int16_t w[4];

	if (l >  SPEED_TARGET_MAX) l =  SPEED_TARGET_MAX;
	if (l < -SPEED_TARGET_MAX) l = -SPEED_TARGET_MAX;
	if (r >  SPEED_TARGET_MAX) r =  SPEED_TARGET_MAX;
	if (r < -SPEED_TARGET_MAX) r = -SPEED_TARGET_MAX;

	w[WHEEL_LF] = (int16_t)l;
	w[WHEEL_LB] = (int16_t)l;
	w[WHEEL_RF] = (int16_t)r;
	w[WHEEL_RR] = (int16_t)r;

	Speed_SetWheelTarget(w);
}

/**
 * @brief  一整组收齐：低通滤波后发布
 * @param  无
 * @return 无
 * @note   只有走到这里，s_valid 才会置 1。中途失败的数据一律丢弃，
 *         不会出现「左路新、右路旧」的拼接。
 */
static void Track_Publish(void)
{
	uint8_t i;

	for (i = 0; i < TRACK_CH_NUM; i++)
	{
		if (s_first)
		{
			s_filt[i] = s_grp[i];           /* 第一组直接吃，避免从 0 爬升 */
		}
		else
		{
			s_filt[i] = (s_filt[i] * (TRACK_FILT_N - 1) + s_grp[i]) / TRACK_FILT_N;
		}

		/* 归一化跟着发布一起算：标定时不用使能循迹也能用 Track_GetNorm 看数 */
		s_norm[i] = Track_Normalize(i, s_filt[i]);
	}

	s_first = 0;
	s_valid = 1;
	s_fail  = 0;
}

/**
 * @brief  本组作废：清状态、累计失败次数
 * @param  无
 * @return 无
 * @note   失败组数达到 TRACK_FAIL_LIMIT 就撤销数据可信标志，
 *         控制端随即停车 —— 这是「传感器坏了不许瞎跑」的兜底。
 */
static void Track_GroupFail(void)
{
	s_st = TRK_ST_IDLE;                 /* 下一组从第 0 路重新来 */

	if (s_fail < 255)
	{
		s_fail++;
	}
	if (s_fail >= TRACK_FAIL_LIMIT)
	{
		s_valid = 0;
	}
}

/**
 * @brief  采样调度：非阻塞地推进「启动一路 -> 轮询 -> 下一路 -> 发布一组」
 * @param  无
 * @return 无
 * @note   单路最多等 TRACK_CH_TIMEOUT_MS。实测 860 SPS 下 1.2 ms 就转换完，
 *         2 ms 轮询一次基本是"第一次问就有"。
 */
static void Track_Sample(void)
{
	int16_t v;
	int8_t  r;

	switch (s_st)
	{
		case TRK_ST_IDLE:
			/* 到点才起新的一组 */
			if (!Tick_Every(&s_t_grp, TRACK_GROUP_MS))
			{
				return;
			}

			s_ch = TRACK_CH_LEFT;
			if (ADS1115_Start(s_ch) == 0)
			{
				Track_GroupFail();
				return;
			}
			s_t_ch   = Tick_GetMs();
			s_t_poll = s_t_ch;
			s_st     = TRK_ST_WAIT;
			break;

		case TRK_ST_WAIT:
			/* 按 2 ms 的节奏问一次，问不到就先回主循环 */
			if (!Tick_Every(&s_t_poll, TRACK_POLL_MS))
			{
				return;
			}

			r = ADS1115_TryRead(&v);

			if (r == 0)                             /* 还在转换 */
			{
				if ((Tick_GetMs() - s_t_ch) >= TRACK_CH_TIMEOUT_MS)
				{
					Track_GroupFail();              /* 超时，整组不要了 */
				}
				return;
			}
			if (r < 0)                              /* 通信失败 */
			{
				Track_GroupFail();
				return;
			}

			s_grp[s_ch] = v;                        /* 这一路收下 */
			s_ch++;

			if (s_ch < TRACK_CH_NUM)
			{
				/* 前一路读完了才启动下一路 */
				if (ADS1115_Start(s_ch) == 0)
				{
					Track_GroupFail();
					return;
				}
				s_t_ch = Tick_GetMs();
			}
			else
			{
				Track_Publish();                    /* 三路齐了，整组发布 */
				s_st = TRK_ST_IDLE;
			}
			break;

		default:
			s_st = TRK_ST_IDLE;
			break;
	}
}

/**
 * @brief  循迹控制：位置误差 -> 左右轮速差
 * @param  无
 * @return 无
 * @note   位置 = (右路强度 - 左路强度) / 三路强度之和，
 *         归一化到 ±1000 后再乘打舵增益。
 *         线在右边（正）时左轮加速、右轮减速，车往右修 —— 方向在这里定。
 */
static void Track_Control(void)
{
	int32_t sum;
	int32_t pos;
	int32_t diff;
	uint8_t i;

	if (!Tick_Every(&s_t_ctl, TRACK_GROUP_MS))
	{
		return;
	}

	if (!s_en)
	{
		return;                                 /* 没接管就不碰轮速目标 */
	}

	if (!s_valid)
	{
		s_lost = 1;                             /* 数据失效：停车 */
		Track_Apply(0, 0);
		return;
	}

	sum = 0;
	for (i = 0; i < TRACK_CH_NUM; i++)
	{
		sum += s_norm[i];
	}

	if (sum < TRACK_LINE_MIN_SUM)
	{
		s_lost = 1;                             /* 三路都看不到线：丢线停车 */
		Track_Apply(0, 0);
		return;
	}
	s_lost = 0;

	pos    = ((int32_t)s_norm[TRACK_CH_RIGHT] - (int32_t)s_norm[TRACK_CH_LEFT])
	       * TRACK_POS_MAX / sum;
	s_pos  = (int16_t)pos;

	diff   = pos * (int32_t)s_diff * TRACK_STEER_Q8 / (TRACK_POS_MAX * 256);

	Track_Apply(s_base + diff, s_base - diff);
}

/* ============================================================================
 * 对外接口
 * ==========================================================================*/

void Track_Init(void)
{
	uint8_t i;

	/* ADS1115_Init() 只在 I2C2 还没使能时才配 PB10/PB11，
	   整车里 MPU6050_Init() 已经配过，这里只补一个初始化标志位 */
	ADS1115_Init();

	for (i = 0; i < TRACK_CH_NUM; i++)
	{
		s_grp[i]   = 0;
		s_filt[i]  = 0;
		s_norm[i]  = 0;
		s_white[i] = TRACK_CAL_WHITE_DEF;
		s_black[i] = TRACK_CAL_BLACK_DEF;
	}

	s_st    = TRK_ST_IDLE;
	s_ch    = 0;
	s_t_grp = 0;
	s_t_poll = 0;
	s_t_ch  = 0;
	s_t_ctl = 0;

	s_fail  = 0;
	s_valid = 0;
	s_first = 1;

	s_en   = 0;
	s_lost = 1;
	s_pos  = 0;
	s_base = TRACK_BASE_MMPS;
	s_diff = TRACK_DIFF_MMPS;
}

void Track_Task(void)
{
	Track_Sample();
	Track_Control();
}

void Track_Enable(uint8_t on)
{
	on = (on != 0) ? 1 : 0;

	if (on == s_en)
	{
		return;
	}
	s_en = on;

	if (!s_en)
	{
		/* 交出控制权时把目标清零，避免带着最后一组的目标继续跑 */
		Track_Apply(0, 0);
		s_lost = 1;
	}
}

uint8_t Track_IsLineLost(void)
{
	return s_lost;
}

uint8_t Track_IsValid(void)
{
	return s_valid;
}

int16_t Track_GetError(void)
{
	return s_pos;
}

int16_t Track_GetNorm(uint8_t ch)
{
	if (ch >= TRACK_CH_NUM)
	{
		return 0;
	}
	return s_norm[ch];
}

void Track_SetBaseSpeed(int16_t mmps)
{
	if (mmps < 0) mmps = -mmps;
	if (mmps > SPEED_TARGET_MAX) mmps = SPEED_TARGET_MAX;

	s_base = mmps;
}

void Track_SetSteer(int16_t diff_mmps)
{
	if (diff_mmps < 0) diff_mmps = -diff_mmps;
	if (diff_mmps > SPEED_TARGET_MAX) diff_mmps = SPEED_TARGET_MAX;

	s_diff = diff_mmps;
}

void Track_CalibWhite(void)
{
	uint8_t i;

	if (!s_valid)
	{
		return;                                 /* 没有可信数据，不写标定点 */
	}
	for (i = 0; i < TRACK_CH_NUM; i++)
	{
		s_white[i] = (int16_t)s_filt[i];
	}
}

void Track_CalibBlack(void)
{
	uint8_t i;

	if (!s_valid)
	{
		return;
	}
	for (i = 0; i < TRACK_CH_NUM; i++)
	{
		s_black[i] = (int16_t)s_filt[i];
	}
}
