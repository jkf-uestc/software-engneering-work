#include "stm32f10x.h"
#include "ADS1115.h"
#include "Delay.h"
#include "Tick.h"

enum
{
    IR_START_ERROR = -1,
    IR_READ_ERROR = -2,
    IR_SAMPLE_OK = 1
};

/* 左、中、右三路，供 Keil 调试器读取。 */
volatile int16_t ir_raw[3];
volatile int8_t ir_status[3];

/* 每轮采样结束后，允许 Keil 的断点命令读取完整的三路结果。 */
__attribute__((noinline)) void IR_DebugReport(void)
{
    Delay_ms(250);
}

/* 单独调试 ADS1115。在同一个 Keil 目标中只编译一个 main。 */
int main(void)
{
    uint8_t channel;
    int8_t status;
    int16_t raw;

    Tick_Init();
    ADS1115_Init();

    while (1)
    {
        for (channel = ADS1115_CHANNEL_LEFT; channel <= ADS1115_CHANNEL_RIGHT; ++channel)
        {
            /* 写配置寄存器，选择通道并启动一次转换。 */
            if (!ADS1115_Start(channel))
            {
                ir_raw[channel] = 0;
                ir_status[channel] = IR_START_ERROR;
                continue;
            }

            /* 每隔约 2 ms 查一次结果，直到就绪或报错。 */
            do
            {
                Delay_ms(2);
                status = ADS1115_TryRead(&raw);
            } while (status == ADS1115_READ_BUSY);

            if (status == ADS1115_READ_READY)
            {
                ir_raw[channel] = raw;
                ir_status[channel] = IR_SAMPLE_OK;
            }
            else
            {
                ir_raw[channel] = 0;
                ir_status[channel] = IR_READ_ERROR;
            }
        }

        IR_DebugReport();
    }
}
