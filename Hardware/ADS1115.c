#include "ADS1115.h"
#include "Tick.h"

/*
 * ADS1115 采用单次转换。I2C 只负责写配置和读数据，转换时钟来自芯片内部。
 * ADDR 接地时地址是 0x48。STM32 标准库要求传入左移后的地址字节，
 * I2C_Send7bitAddress 再根据方向设置最低位，得到写 0x90 或读 0x91。
 */
#define ADS1115_ADDRESS          0x48u
#define ADS1115_REG_RESULT       0x00u
#define ADS1115_REG_CONFIG       0x01u

/* 配置寄存器 0x01 共 16 位。写 OS=1 启动，读 OS=1 表示转换器已空闲。 */
#define ADS1115_CONFIG_OS        0x8000u
#define ADS1115_CONFIG_SINGLE    0x0100u   /* MODE[8] = 1，单次转换 */
#define ADS1115_CONFIG_PGA       0x0200u   /* PGA[11:9] = 001，±4.096 V */
#define ADS1115_CONFIG_RATE      0x00E0u   /* DR[7:5] = 111，860 SPS */
#define ADS1115_CONFIG_COMP_OFF  0x0003u   /* COMP_QUE[1:0] = 11，关闭比较器 */

#define ADS1115_I2C_TIMEOUT_MS   3u        /* 整笔 I2C 事务共用的等待预算 */
#define ADS1115_FIRST_POLL_MS    2u        /* 单次典型约 1.2 ms，稍后再检查 */
#define ADS1115_POLL_PERIOD_MS   1u        /* 仍未完成时，限制读取状态的频率 */
#define ADS1115_CONV_TIMEOUT_MS  8u        /* 到期且 OS 仍为 0，报告转换失败 */

#define ADS1115_I2C_ERRORS       (I2C_SR1_AF | I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_OVR)

static uint8_t s_initialized;
static uint8_t s_pending;
static uint8_t s_check_idle = 1u;
static uint16_t s_expected_config;
static uint32_t s_started_ms;
static uint32_t s_last_poll_ms;

void ADS1115_Init(void)
{
    GPIO_InitTypeDef gpio;
    I2C_InitTypeDef i2c;

    if (s_initialized)
    {
        return;
    }

    /* MPU6050 已经启用 I2C2 时，保留它的时钟频率和 GPIO 配置。
       独立台架调试时，才在这里初始化同一条总线。SCL/SDA 用 3.3 V 上拉。 */
    if (!(RCC->APB1ENR & RCC_APB1Periph_I2C2) || !(I2C2->CR1 & I2C_CR1_PE))
    {
        RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
        RCC_APB1PeriphClockCmd(RCC_APB1Periph_I2C2, ENABLE);

        GPIO_StructInit(&gpio);
        gpio.GPIO_Pin = GPIO_Pin_10 | GPIO_Pin_11;
        gpio.GPIO_Mode = GPIO_Mode_AF_OD;
        gpio.GPIO_Speed = GPIO_Speed_2MHz;
        GPIO_Init(GPIOB, &gpio);

        I2C_StructInit(&i2c);
        i2c.I2C_ClockSpeed = 100000u;
        i2c.I2C_Ack = I2C_Ack_Enable;
        I2C_Init(I2C2, &i2c);
        I2C_Cmd(I2C2, ENABLE);
    }

    s_initialized = 1u;
}

/* 所有事务等待都带超时。对无符号时间戳作差，可以跨越毫秒计数回绕。 */
static uint8_t ADS1115_I2CExpired(uint32_t start_ms)
{
    return (uint32_t)(Tick_GetMs() - start_ms) >= ADS1115_I2C_TIMEOUT_MS;
}

static uint8_t ADS1115_WaitSR1(uint16_t flag, uint32_t start_ms)
{
    uint16_t status;

    do
    {
        status = I2C2->SR1;
        if (status & ADS1115_I2C_ERRORS)
        {
            return 0u;
        }
        if (status & flag)
        {
            return 1u;
        }
    } while (!ADS1115_I2CExpired(start_ms));

    return 0u;
}

static uint8_t ADS1115_WaitBusIdle(uint32_t start_ms)
{
    /* 正常 STOP 出现在总线上后，BUSY 才会清零。先等总线空闲再交给下一位调用者。 */
    while (I2C2->SR2 & I2C_SR2_BUSY)
    {
        if (ADS1115_I2CExpired(start_ms))
        {
            return 0u;
        }
    }
    return 1u;
}

static uint8_t ADS1115_SendAddress(uint8_t direction, uint32_t start_ms)
{
    I2C_GenerateSTART(I2C2, ENABLE);
    if (!ADS1115_WaitSR1(I2C_SR1_SB, start_ms))
    {
        return 0u;
    }
    I2C_Send7bitAddress(I2C2, (uint8_t)(ADS1115_ADDRESS << 1), direction);

    /* 此处只读 SR1。接收两个字节时，需要精确控制随后读 SR2 的时机，
       因此不使用会同时读 SR1 和 SR2 的 I2C_CheckEvent。 */
    return ADS1115_WaitSR1(I2C_SR1_ADDR, start_ms);
}

/*
 * ADS1115 的每个寄存器都是 16 位，高字节在前。
 * 写寄存器：START -> 地址+写 -> 指针 -> 高字节 -> 低字节 -> STOP。
 * 读寄存器：先写指针，再重复 START 进入读方向，接收两个字节后 STOP。
 * 这里等的是短 I2C 事务，毫秒级的 ADC 转换通过 Start/TryRead 分开等待。
 */
static uint8_t ADS1115_Transfer(uint8_t reg, uint16_t *word, uint8_t direction)
{
    uint32_t start_ms = Tick_GetMs();
    uint32_t primask;
    uint16_t previous_ack;
    uint16_t high;
    uint16_t low;
    uint16_t received_word = 0u;
    uint8_t ok = 0u;

    if (!ADS1115_WaitBusIdle(start_ms))
    {
        return 0u;
    }

    /* POS 是本次两字节接收临时使用的设置。事务结束后恢复共享总线的 ACK 状态。 */
    previous_ack = I2C2->CR1 & I2C_CR1_ACK;
    if (!ADS1115_SendAddress(I2C_Direction_Transmitter, start_ms))
    {
        goto done;
    }

    (void)I2C2->SR2;  /* SendAddress 已读 SR1，接着读 SR2 清除 ADDR。 */
    I2C_SendData(I2C2, reg);
    if (!ADS1115_WaitSR1(I2C_SR1_BTF, start_ms))
    {
        goto done;
    }

    if (direction == I2C_Direction_Receiver)
    {
        /* STM32F1 两字节接收按 AN2824 操作。
           POS=1 把 ACK 控制移到第二字节。ADDR 清除后立即关闭 ACK，
           这样从机收到第一个字节的 ACK 和最后一个字节的 NACK。 */
        I2C2->CR1 |= I2C_CR1_POS | I2C_CR1_ACK;
        if (!ADS1115_SendAddress(I2C_Direction_Receiver, start_ms))
        {
            goto done;
        }

        primask = __get_PRIMASK();
        __disable_irq();
        (void)I2C2->SR2;
        I2C2->CR1 &= (uint16_t)~I2C_CR1_ACK;
        __set_PRIMASK(primask);

        /* BTF 表示两个字节已经进入接收寄存器和移位寄存器。
           先安排 STOP 再读第一个字节，避免读取时提前释放 SCL。 */
        if (!ADS1115_WaitSR1(I2C_SR1_BTF, start_ms))
        {
            goto done;
        }
        primask = __get_PRIMASK();
        __disable_irq();
        I2C_GenerateSTOP(I2C2, ENABLE);
        high = I2C_ReceiveData(I2C2);
        __set_PRIMASK(primask);
        low = I2C_ReceiveData(I2C2);
        received_word = (uint16_t)((high << 8) | low);
    }
    else
    {
        I2C_SendData(I2C2, (uint8_t)(*word >> 8));
        if (!ADS1115_WaitSR1(I2C_SR1_TXE, start_ms))
        {
            goto done;
        }
        I2C_SendData(I2C2, (uint8_t)*word);

        /* TXE 只表示 DR 可写。最后一个字节要等到 BTF，确保线上发送结束。 */
        if (!ADS1115_WaitSR1(I2C_SR1_BTF, start_ms))
        {
            goto done;
        }
        I2C_GenerateSTOP(I2C2, ENABLE);
    }

    ok = ADS1115_WaitBusIdle(start_ms);
done:
    if (!ok)
    {
        /* NACK（AF）或超时后，如果仍持有总线就发 STOP。
           只清本次处理的错误位，避免旧错误影响下次调用。 */
        if ((I2C2->SR2 & I2C_SR2_MSL) && !(I2C2->CR1 & I2C_CR1_STOP))
        {
            I2C_GenerateSTOP(I2C2, ENABLE);
        }
        I2C2->SR1 = (uint16_t)~ADS1115_I2C_ERRORS;
    }

    I2C2->CR1 = (uint16_t)((I2C2->CR1 & ~(I2C_CR1_POS | I2C_CR1_ACK)) | previous_ack);
    if (ok && direction == I2C_Direction_Receiver)
    {
        *word = received_word;
    }
    return ok;
}

uint8_t ADS1115_Start(uint8_t channel)
{
    uint16_t config;

    if (!s_initialized || s_pending || channel > ADS1115_CHANNEL_MAX)
    {
        return 0u;
    }

    /* MCU 重启时 ADS1115 可能仍在供电。通信失败也可能发生在配置已经送达之后。
       此时先读 OS 确认上一笔转换已结束，防止把旧数据当成本次所选通道的结果。 */
    if (s_check_idle)
    {
        if (!ADS1115_Transfer(ADS1115_REG_CONFIG, &config, I2C_Direction_Receiver) ||
            !(config & ADS1115_CONFIG_OS))
        {
            return 0u;
        }
    }

    /* MUX[14:12] = 100~111，分别选择 AIN0~AIN3 对 GND 的单端电压。 */
    s_expected_config = (uint16_t)(((4u + channel) << 12) | ADS1115_CONFIG_PGA |
                                  ADS1115_CONFIG_SINGLE | ADS1115_CONFIG_RATE |
                                  ADS1115_CONFIG_COMP_OFF);
    config = (uint16_t)(s_expected_config | ADS1115_CONFIG_OS);
    if (!ADS1115_Transfer(ADS1115_REG_CONFIG, &config, I2C_Direction_Transmitter))
    {
        s_check_idle = 1u;
        return 0u;
    }

    s_started_ms = Tick_GetMs();
    s_last_poll_ms = s_started_ms;
    s_check_idle = 0u;
    s_pending = 1u;
    return 1u;
}

int8_t ADS1115_TryRead(int16_t *value)
{
    uint32_t now_ms;
    uint16_t config;
    uint16_t result;

    if (!s_pending || value == 0)
    {
        return ADS1115_READ_ERROR;
    }

    now_ms = Tick_GetMs();
    if ((uint32_t)(now_ms - s_started_ms) < ADS1115_FIRST_POLL_MS ||
        (uint32_t)(now_ms - s_last_poll_ms) < ADS1115_POLL_PERIOD_MS)
    {
        return ADS1115_READ_BUSY;
    }
    s_last_poll_ms = now_ms;

    if (ADS1115_Transfer(ADS1115_REG_CONFIG, &config, I2C_Direction_Receiver) &&
        (config & (uint16_t)~ADS1115_CONFIG_OS) == s_expected_config)
    {
        if (config & ADS1115_CONFIG_OS)
        {
            if (ADS1115_Transfer(ADS1115_REG_RESULT, &result, I2C_Direction_Receiver))
            {
                /* 转换结果是 16 位二进制补码，保留符号供上层标定。 */
                *value = (int16_t)result;
                s_pending = 0u;
                return ADS1115_READ_READY;
            }
        }
        else if ((uint32_t)(now_ms - s_started_ms) < ADS1115_CONV_TIMEOUT_MS)
        {
            return ADS1115_READ_BUSY;
        }
    }

    /* 读取失败、配置不匹配或转换超时，都结束本次请求。
       下一笔 Start 会重新确认 OS，避免继续使用这次的结果。 */
    s_pending = 0u;
    s_check_idle = 1u;
    return ADS1115_READ_ERROR;
}

