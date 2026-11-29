#ifndef __TRACK_H
#define __TRACK_H

#include "stm32f10x.h"

/* ============================================================================
 * Track —— 三路模拟循迹：采样调度 + 循迹控制
 * ----------------------------------------------------------------------------
 * ADS1115 驱动（ADS1115.c）只负责「一路」转换的正确性，本模块负责：
 *   什么时候采、三路怎么凑成一组、这组数据能不能用、采完怎么算成轮速。
 *   与驱动之间只有三个函数：
 *
 *       void    ADS1115_Init(void);
 *           初始化，必须在 Tick_Init() 之后；整车内放在 MPU6050_Init() 之后。
 *
 *       uint8_t ADS1115_Start(uint8_t channel);
 *           启动一路单次转换。1 = 启动成功，
 *           0 = 参数无效 / 上一笔没读完 / 通信失败。
 *
 *       int8_t  ADS1115_TryRead(int16_t *value);
 *           取结果。1 = 已读到，0 = 还在转换，-1 = 通信失败或转换超时。
 *
 *   通道号约定：0 = 左，1 = 中，2 = 右（对应 AIN0 / AIN1 / AIN2）。
 *   I2C2（PB10/PB11）与 MPU6050 共用，只初始化一次。
 *
 * 为什么做成非阻塞：
 *   ADS1115 单次转换在 860 SPS 下约 1.2 ms。若用 while 等 OS 位，
 *   主循环会被卡住，测速（20 ms）和速度环（10 ms）的节拍就乱了。
 *   这里改成「启动一路 -> 立刻回主循环 -> 2 ms 后再问」，
 *   三路大约 6~10 ms 采完，中间的空档还给别的任务用。
 *
 * 组的概念：
 *   驱动只保证单路正确；把三路凑成一组、判断这一组能不能用、
 *   什么时候开始下一组，都是本模块的事。一组收齐才发布，
 *   避免控制端拿到「左路是这一组、右路是上一组」的拼接数据。
 *
 * 主循环调用方式（内部自己限速，每轮无脑调即可）：
 *
 *       Track_Init();
 *       ...
 *       while (1)
 *       {
 *           Track_Task();
 *       }
 *
 *   循迹真正接管电机之前，上层要保证速度环已使能：
 *       Track_Enable(1);
 *       Speed_Enable(1);
 *   本模块只调 Speed_SetWheelTarget()，不打开闭环、不碰 PWM 寄存器。
 * ==========================================================================*/

/* ---------------------------- 采样调度参数 -------------------------------- */

/* 一组三路的启动间隔。引脚分配表定的是约 10 ms 一组 */
#define TRACK_GROUP_MS      10

/* 单路转换结果的轮询间隔 */
#define TRACK_POLL_MS       2

/* 单路转换超时：启动后这么久还没读到，整组作废 */
#define TRACK_CH_TIMEOUT_MS 20

/* 连续失败多少组之后判定传感器数据失效（失效即停车） */
#define TRACK_FAIL_LIMIT    3

/* 原始值低通滤波点数，1 = 不滤波。
 * 一个点对应一组（10 ms），4 点相当于 40 ms 窗，能压掉黑白边界上的毛刺 */
#define TRACK_FILT_N        4

/* ---------------------------- 通道与位置定义 ------------------------------ */

#define TRACK_CH_LEFT       0       /* AIN0 */
#define TRACK_CH_MID        1       /* AIN1 */
#define TRACK_CH_RIGHT      2       /* AIN2 */
#define TRACK_CH_NUM        3

/* 位置量程：-1000 = 线在最左，0 = 线在正中，+1000 = 线在最右 */
#define TRACK_POS_MAX       1000

/* ---------------------------- 循迹控制参数 -------------------------------- */
/* 以下四个是上电默认值，可用 Track_SetBaseSpeed / Track_SetSteer 在线改 */

/* 直行基准速度，mm/s */
#define TRACK_BASE_MMPS     350

/* 满偏时的左右轮速差，mm/s。350 时满偏内侧轮为 0，车接近原地转 */
#define TRACK_DIFF_MMPS     350

/* 打舵增益，Q8 定点（256 = 1.0）。实车摆头就调小，压不住弯就调大 */
#define TRACK_STEER_Q8      256

/* 三路归一化强度之和低于这个值，判为丢线（0~3000，单路压线约 1000） */
#define TRACK_LINE_MIN_SUM  120

/* ---------------------------- 黑白标定默认值 ------------------------------ */
/* 单位是 ADS1115 原始码值：PGA = ±4.096 V 时 1 LSB = 0.125 mV，
 * 3.3 V 对应约 26400。下面是占位值，装车后必须用
 * Track_CalibWhite() / Track_CalibBlack() 实测覆盖，否则归一化没有意义。 */
#define TRACK_CAL_WHITE_DEF 8000
#define TRACK_CAL_BLACK_DEF 24000

/* ================================ 对外接口 ================================ */

/**
 * @brief  初始化循迹模块
 * @param  无
 * @return 无
 * @note   放在 MPU6050_Init() 之后调用；内部调 ADS1115_Init()，
 *         沿用 MPU6050 配好的 I2C2。上电默认循迹未使能。
 */
void Track_Init(void);

/**
 * @brief  循迹周期任务：内部先跑采样调度，再跑控制
 * @param  无
 * @return 无
 * @note   主循环每轮调用一次，内部用 Tick_Every 自己限速，不做阻塞等待。
 */
void Track_Task(void);

/**
 * @brief  使能 / 关闭循迹接管
 * @param  on 1 = 接管，0 = 交出控制权（同时把四轮目标清零）
 * @return 无
 * @note   只切换本模块状态，是否打开速度环仍由上层决定。
 */
void Track_Enable(uint8_t on);

/**
 * @brief  查询是否丢线（或传感器数据失效）
 * @return 1 = 看不到线 / 数据不可信，0 = 正常压线
 * @note   丢线时本模块已经把四轮目标写成 0，上层可据此切状态或报警。
 */
uint8_t Track_IsLineLost(void);

/**
 * @brief  查询传感器数据是否有效
 * @return 1 = 最近一组三路读数收齐且可信，0 = 连续通信失败
 */
uint8_t Track_IsValid(void);

/**
 * @brief  读取最近一次算出的线位置
 * @return -1000（最左）~ +1000（最右），正数表示线在车体右侧
 */
int16_t Track_GetError(void);

/**
 * @brief  读取某一路归一化后的强度，用于标定和调试
 * @param  ch 通道号，取 TRACK_CH_LEFT / MID / RIGHT；越界返回 0
 * @return 0（白底）~ 1000（压线）
 */
int16_t Track_GetNorm(uint8_t ch);

/**
 * @brief  在线修改直行基准速度
 * @param  mmps 目标速度，mm/s；内部限幅到 0 ~ SPEED_TARGET_MAX
 * @return 无
 */
void Track_SetBaseSpeed(int16_t mmps);

/**
 * @brief  在线修改打舵强度
 * @param  diff_mmps 满偏时左右轮速差，mm/s；内部限幅 0 ~ SPEED_TARGET_MAX
 * @return 无
 */
void Track_SetSteer(int16_t diff_mmps);

/**
 * @brief  把当前三路读数记成「白底」标定点
 * @param  无
 * @return 无
 * @note   小车停稳、三个探头全部压在白色地面上时调用一次。
 */
void Track_CalibWhite(void);

/**
 * @brief  把当前三路读数记成「黑线」标定点
 * @param  无
 * @return 无
 * @note   小车停稳、三个探头全部压在黑线上时调用一次。
 *         白、黑两点重合会让归一化失效，此时所有强度都返回 0。
 */
void Track_CalibBlack(void);

#endif
