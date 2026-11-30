#ifndef ADS1115_H
#define ADS1115_H

#include <stdint.h>

#define ADS1115_CHANNEL_LEFT    0u
#define ADS1115_CHANNEL_MIDDLE  1u
#define ADS1115_CHANNEL_RIGHT   2u
#define ADS1115_CHANNEL_MAX     3u

#define ADS1115_READ_ERROR     (-1)
#define ADS1115_READ_BUSY        0
#define ADS1115_READ_READY       1

/* 在 Tick_Init() 之后调用。与 MPU6050 共用时，放在 MPU6050_Init() 之后。 */
void ADS1115_Init(void);

/* 选 AIN0~AIN3 并启动一次转换。返回 1 表示启动成功，0 表示失败。 */
uint8_t ADS1115_Start(uint8_t channel);

/* 返回 1 时写入有符号原始值，0 时稍后再查，-1 时丢弃本次采样。 */
int8_t ADS1115_TryRead(int16_t *value);

#endif

