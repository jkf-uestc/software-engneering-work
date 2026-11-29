#ifndef ADS1115_H
#define ADS1115_H

#include <stdint.h>

/* AIN0~AIN2 按车前进方向分别接左、中、右探头。AIN3 可用于单独调试。 */
#define ADS1115_CHANNEL_LEFT    0u
#define ADS1115_CHANNEL_MIDDLE  1u
#define ADS1115_CHANNEL_RIGHT   2u
#define ADS1115_CHANNEL_MAX     3u

#define ADS1115_READ_ERROR     (-1)
#define ADS1115_READ_BUSY        0
#define ADS1115_READ_READY       1

/*
 * 先调用 Tick_Init()，再调用本函数。
 * 整车使用时放在 MPU6050_Init() 之后，沿用 MPU6050 设置的 I2C2。
 * 单独调 ADS1115 时，本函数会配置 PB10/SCL、PB11/SDA 和 100 kHz I2C2。
 * 初始化只配置 MCU 侧外设，设备有无应答由 Start/TryRead 报告。
 */
void ADS1115_Init(void);

/*
 * 选择一路并触发一次转换，channel 对应 AIN0~AIN3。
 * 返回 1 表示启动成功。返回 0 表示参数无效、上次转换尚未读完或通信失败。
 * 同一时刻只允许一笔转换。Start 成功后，继续调用 TryRead 直到 READY 或 ERROR。
 */
uint8_t ADS1115_Start(uint8_t channel);

/*
 * 在同一个主循环中调用，I2C2 事务由各任务顺序执行。
 * 返回 READY(1) 才写入 *value，数据为有符号 16 位原始值。
 * 返回 BUSY(0) 时主循环可以继续跑其他任务。稍后再查，不用忙等。
 * 返回 ERROR(-1) 表示未启动、超时或总线异常等，调用者应该丢弃当前组。
 * ±4.096 V 量程下每计数为 0.125 mV，单端输入电压应在 0~VDD 内。
 * 通道轮询、整组时间戳、阈值和电机控制由调用方处理。
 */
int8_t ADS1115_TryRead(int16_t *value);

#endif

