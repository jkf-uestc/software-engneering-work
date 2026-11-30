#include "ADS1115.h"
#include "Tick.h"

#define ADS1115_ADDRESS        (0x48u << 1)   /* ADDR 接地。标准库接收左移后的地址。 这是7位地址，要左移一位最低位0代表读，1代表写.I2C_Send7bitAddress就是发设备地址的 */
#define ADS1115_REG_RESULT     0x00u
#define ADS1115_REG_CONFIG     0x01u
#define ADS1115_OS             0x8000u       /* 写 1 启动，读 1 表示空闲。 */
#define ADS1115_CONFIG_AIN0    0xC3E3u       /* AIN0 对地，单次转换，±4.096 V，860 SPS。 */

#define ADS1115_SCL_PIN        GPIO_Pin_10
#define ADS1115_SDA_PIN        GPIO_Pin_11
#define ADS1115_I2C_PINS       (ADS1115_SCL_PIN | ADS1115_SDA_PIN)
#define I2C_TIMEOUT_MS         3u
#define CONVERSION_TIMEOUT_MS  8u
#define I2C_ERRORS             (I2C_SR1_AF | I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_OVR)    //status register 1（状态寄存器 1） 
/*
    单个|是按位或运算符，||是逻辑或运算符。 单个&是按位与运算符，&&是逻辑与运算符。故上面的按位或的结果就是0x0F00,表示I2C的错误标志位掩码。
*/

static uint8_t s_pending;
static uint32_t s_started_ms;
static uint32_t s_last_poll_ms;

static void ConfigureI2C2(void)
{
    I2C_InitTypeDef i2c;

    I2C_StructInit(&i2c);
    i2c.I2C_ClockSpeed = 100000u;
    i2c.I2C_Ack = I2C_Ack_Enable;
    I2C_Init(I2C2, &i2c);
    I2C_Cmd(I2C2, ENABLE);
}

static uint8_t I2CPinsMatch(uint16_t expected)
{
    Tick_DelayUs(5u);
    return (GPIO_ReadInputData(GPIOB) & ADS1115_I2C_PINS) == expected;
}

/* STM32F103 勘误 ES096 §2.8.7：让引脚产生电平变化，再复位 I2C 外设。 */
static void RecoverI2C2Busy(GPIO_InitTypeDef *gpio)
{
    uint8_t pinsReleased = 0u;

    I2C_Cmd(I2C2, DISABLE);
    GPIO_SetBits(GPIOB, ADS1115_I2C_PINS);
    gpio->GPIO_Mode = GPIO_Mode_Out_OD;
    GPIO_Init(GPIOB, gpio);
    if (!I2CPinsMatch(ADS1115_I2C_PINS))
        goto restore;

    GPIO_ResetBits(GPIOB, ADS1115_SDA_PIN);
    if (!I2CPinsMatch(ADS1115_SCL_PIN))
        goto restore;

    GPIO_ResetBits(GPIOB, ADS1115_SCL_PIN);
    if (!I2CPinsMatch(0u))
        goto restore;

    GPIO_SetBits(GPIOB, ADS1115_SCL_PIN);
    if (!I2CPinsMatch(ADS1115_SCL_PIN))
        goto restore;

    GPIO_SetBits(GPIOB, ADS1115_SDA_PIN);
    pinsReleased = I2CPinsMatch(ADS1115_I2C_PINS);

restore:
    GPIO_SetBits(GPIOB, ADS1115_I2C_PINS);
    gpio->GPIO_Mode = GPIO_Mode_AF_OD;
    GPIO_Init(GPIOB, gpio);

    if (!pinsReleased)
    {
        I2C_Cmd(I2C2, ENABLE);
        return;
    }

    I2C_SoftwareResetCmd(I2C2, ENABLE);
    I2C_SoftwareResetCmd(I2C2, DISABLE);
    ConfigureI2C2();
}

/*
 * 准备 ADS1115 使用的 I2C2 总线。MPU6050 已启用 I2C2 时直接共用。
 * 独立使用时，将 PB10（SCL）和 PB11（SDA）设为复用开漏，并以 100 kHz 启用 I2C2。
 */
void ADS1115_Init(void)
{
    GPIO_InitTypeDef gpio;

    if ((RCC->APB1ENR & RCC_APB1Periph_I2C2) && (I2C2->CR1 & I2C_CR1_PE))
        return;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin = ADS1115_I2C_PINS;
    gpio.GPIO_Mode = GPIO_Mode_AF_OD;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOB, &gpio);

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_I2C2, ENABLE);
    ConfigureI2C2();

    /* 只在本次初始化的总线空闲、但外设仍报告 BUSY 时恢复。 */
    if (I2CPinsMatch(ADS1115_I2C_PINS) && I2C_GetFlagStatus(I2C2, I2C_FLAG_BUSY) == SET)
        RecoverI2C2Busy(&gpio);
}

/*
 * 等待 I2C2 的 flag 变为 expected（SET 或 RESET）。等的是I2C这个外设的状态标志位，flag是I2C的状态寄存器SR1中的标志位，expected是期望的状态。与ADS1115无关
 * start 是整笔 I2C 事务的开始时间，各步骤共用 3 ms 的等待时限。
 * 达到预期状态返回 1，遇到 I2C 错误或等待超时返回 0。
 */
static uint8_t WaitFlag(uint32_t flag, FlagStatus expected, uint32_t start)
{
    do
    {
        if (I2C2->SR1 & I2C_ERRORS)
            return 0u;
        if (I2C_GetFlagStatus(I2C2, flag) == expected)
            return 1u;
    } while (Tick_GetMs() - start < I2C_TIMEOUT_MS);

    return 0u;
}

/*
 * 发送 START（或重复 START），再按 direction 指定的读写方向发送 ADS1115 的设备地址。
 * start 是整笔 I2C 事务的开始时间。设备应答返回 1，遇到 I2C 错误或超时返回 0。
 */
static uint8_t SendAddress(uint8_t direction, uint32_t start)
{
    I2C_GenerateSTART(I2C2, ENABLE);
    if (!WaitFlag(I2C_FLAG_SB, SET, start))
        return 0u;

    I2C_Send7bitAddress(I2C2, ADS1115_ADDRESS, direction);
    /* 只检查 SR1，读 SR2 清除 ADDR 的时机由下面的读写流程决定。 */
    return WaitFlag(I2C_FLAG_ADDR, SET, start);
}

/*
 * 按 direction 读或写 ADS1115 的一个 16 位寄存器，reg 指定寄存器编号。
 * 写入时先发寄存器编号，再发送 *word 的高、低字节。
 * 读取时先写寄存器编号，再发重复 START，依次读取高、低字节。
 * 成功返回 1，失败返回 0。读成功时才把结果写入 *word。
 */
static uint8_t Transfer(uint8_t reg, uint16_t *word, uint8_t direction)
{
    uint32_t start = Tick_GetMs();
    uint32_t primask;
    uint16_t ack = I2C2->CR1 & I2C_CR1_ACK;
    uint16_t high;
    uint16_t result = 0u;
    uint8_t ok = 0u;

    if (!WaitFlag(I2C_FLAG_BUSY, RESET, start))
        return 0u;
    if (!SendAddress(I2C_Direction_Transmitter, start))
        goto done;

    (void)I2C2->SR2;  /* 先前读过 SR1，再读 SR2 清除 ADDR。 */
    I2C_SendData(I2C2, reg);
    if (!WaitFlag(I2C_FLAG_BTF, SET, start))
        goto done;

    if (direction == I2C_Direction_Receiver)
    {
        /* STM32F1 两字节接收用 POS=1，让 NACK 落在第二个字节。 */
        I2C2->CR1 |= I2C_CR1_POS | I2C_CR1_ACK;
        if (!SendAddress(I2C_Direction_Receiver, start))
            goto done;

        primask = __get_PRIMASK();
        __disable_irq();
        (void)I2C2->SR2;
        I2C_AcknowledgeConfig(I2C2, DISABLE);
        __set_PRIMASK(primask);

        if (!WaitFlag(I2C_FLAG_BTF, SET, start))
            goto done;

        /* 两字节就绪后，紧接着安排 STOP、读高字节，再读低字节。 */
        primask = __get_PRIMASK();
        __disable_irq();
        I2C_GenerateSTOP(I2C2, ENABLE);
        high = I2C_ReceiveData(I2C2);
        __set_PRIMASK(primask);
        result = (uint16_t)((high << 8) | I2C_ReceiveData(I2C2));
    }
    else
    {
        I2C_SendData(I2C2, (uint8_t)(*word >> 8));
        if (!WaitFlag(I2C_FLAG_TXE, SET, start))
            goto done;
        I2C_SendData(I2C2, (uint8_t)*word);
        if (!WaitFlag(I2C_FLAG_BTF, SET, start))
            goto done;
        I2C_GenerateSTOP(I2C2, ENABLE);
    }

    ok = WaitFlag(I2C_FLAG_BUSY, RESET, start);

done:
    if (!ok && (I2C2->SR2 & I2C_SR2_MSL))
        I2C_GenerateSTOP(I2C2, ENABLE);

    I2C2->SR1 = (uint16_t)~I2C_ERRORS;
    /* 恢复 ACK 和默认的 POS，下一笔事务可以交给 MPU6050。 */
    I2C2->CR1 = (uint16_t)((I2C2->CR1 & ~(I2C_CR1_POS | I2C_CR1_ACK)) | ack);

    if (ok && direction == I2C_Direction_Receiver)
        *word = result;
    return ok;
}

/*
 * 选择 channel 对应的输入（0～3 对应 AIN0～AIN3），写配置寄存器启动一次转换。
 * 启动成功返回 1。通道无效、已有采样待处理或 I2C 写入失败时返回 0。
 * 启动成功后，由主循环调用 ADS1115_TryRead 获取结果。
 */
uint8_t ADS1115_Start(uint8_t channel)
{
    uint16_t config;

    if (s_pending || channel > ADS1115_CHANNEL_MAX)
        return 0u;

    /* MUX 在第 14:12 位，依次得到 C3E3、D3E3、E3E3、F3E3。 */
    config = (uint16_t)(ADS1115_CONFIG_AIN0 | ((uint16_t)channel << 12));
    if (!Transfer(ADS1115_REG_CONFIG, &config, I2C_Direction_Transmitter))
        return 0u;

    s_started_ms = Tick_GetMs();
    s_last_poll_ms = s_started_ms;
    s_pending = 1u;
    return 1u;
}

/*
 * 检查已启动的转换，主循环可反复调用。两次状态检查至少间隔 2 ms。
 * 返回 ADS1115_READ_READY（1）时，*value 得到有符号的 16 位 ADC 原始值。
 * 返回 ADS1115_READ_BUSY（0）时稍后再查。
 * 未启动、value 为空、I2C 通信失败或转换超时时，返回 ADS1115_READ_ERROR（-1）。
 */
int8_t ADS1115_TryRead(int16_t *value)
{
    uint16_t word;

    if (!s_pending || value == 0)
        return ADS1115_READ_ERROR;

    /* 约每 2 ms 检查一次 OS。等待转换时把 CPU 还给主循环。 */
    if (!Tick_Every(&s_last_poll_ms, 2u))
        return ADS1115_READ_BUSY;

    if (Transfer(ADS1115_REG_CONFIG, &word, I2C_Direction_Receiver))
    {
        if (word & ADS1115_OS)
        {
            s_pending = 0u;
            if (!Transfer(ADS1115_REG_RESULT, &word, I2C_Direction_Receiver))
                return ADS1115_READ_ERROR;

            *value = (int16_t)word;  /* 有符号原始值，每计数 0.125 mV。 */
            return ADS1115_READ_READY;
        }
        if (Tick_GetMs() - s_started_ms < CONVERSION_TIMEOUT_MS)
            return ADS1115_READ_BUSY;
    }

    s_pending = 0u;
    return ADS1115_READ_ERROR;
}

