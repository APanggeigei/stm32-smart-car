#include "bsp_mpu6050.h"
#include "bsp_timer.h"
#include "stm32f10x.h"
#include <math.h>
#include <stdint.h>

#define SCL (1u << 10)
#define SDA (1u << 11)
#define WHO_AM_I 0x75u
#define POWER_MGMT 0x6Bu
#define FIRST_SAMPLE_REG 0x3Bu

static uint8_t address;

/* Open-drain software I2C. The board must provide compatible pull-ups. */
static bool RaiseClock(void)
{
    GPIOB->BSRR = SCL;
    for (unsigned i = 0; i < 50u; ++i) {
        if (GPIOB->IDR & SCL) {
            Timer_DelayUs(5);
            return true;
        }
        Timer_DelayUs(1);
    }
    return false;
}

static void SetData(bool high)
{
    GPIOB->BSRR = high ? SDA : SDA << 16;
    Timer_DelayUs(5);
}

static bool Start(void)
{
    SetData(true);
    if (!RaiseClock() || !(GPIOB->IDR & SDA))
        return false;
    SetData(false);
    GPIOB->BRR = SCL;
    return true;
}

static bool Stop(void)
{
    bool ok;
    GPIOB->BRR = SCL;
    SetData(false);
    ok = RaiseClock();
    SetData(true);
    return ok && (GPIOB->IDR & SDA);
}

static bool WriteByte(uint8_t value)
{
    for (uint8_t bit = 0x80u; bit; bit >>= 1) {
        SetData((value & bit) != 0);
        if (!RaiseClock())
            return false;
        GPIOB->BRR = SCL;
    }
    SetData(true);
    if (!RaiseClock())
        return false;
    bool acknowledged = (GPIOB->IDR & SDA) == 0;
    GPIOB->BRR = SCL;
    return acknowledged;
}

static bool ReadByte(uint8_t *value, bool ack)
{
    uint8_t data = 0;
    SetData(true);
    for (unsigned i = 0; i < 8u; ++i) {
        Timer_DelayUs(5);
        if (!RaiseClock())
            return false;
        data = (uint8_t)((data << 1) | ((GPIOB->IDR & SDA) != 0));
        GPIOB->BRR = SCL;
    }
    SetData(!ack);
    if (!RaiseClock())
        return false;
    GPIOB->BRR = SCL;
    *value = data;
    return true;
}

static bool ReadRegisters(uint8_t device, uint8_t reg, uint8_t *data, unsigned length)
{
    uint8_t write_address = (uint8_t)(device << 1);
    bool ok = Start() && WriteByte(write_address) && WriteByte(reg) &&
              Start() && WriteByte(write_address | 1u);
    for (unsigned i = 0; i < length && ok; ++i)
        ok = ReadByte(&data[i], i + 1u < length);
    return Stop() && ok;
}

static bool WriteRegister(uint8_t reg, uint8_t value)
{
    bool ok = Start() && WriteByte((uint8_t)(address << 1)) &&
              WriteByte(reg) && WriteByte(value);
    return Stop() && ok;
}

bool Mpu6050_Init(void)
{
    uint8_t id;
    address = 0;
    RCC->APB2ENR |= RCC_APB2ENR_IOPBEN;
    GPIOB->BSRR = SDA | SCL;
    GPIOB->CRH = (GPIOB->CRH & ~(255u << 8)) | (0x66u << 8);

    for (uint8_t device = 0x68u; device <= 0x69u; ++device) {
        if (ReadRegisters(device, WHO_AM_I, &id, 1) && id == 0x68u) {
            address = device;
            if (WriteRegister(POWER_MGMT, 0x01u) && WriteRegister(0x1Au, 3u) &&
                WriteRegister(0x1Bu, 0u) && WriteRegister(0x1Cu, 0u))
                return true;
            address = 0;
        }
    }
    return false;
}

uint8_t Mpu6050_Address(void)
{
    return address;
}

static int16_t SignedWord(const uint8_t *data)
{
    return (int16_t)(((uint16_t)data[0] << 8) | data[1]);
}

bool Mpu6050_Read(Mpu_Sample *sample)
{
    const float degrees = 57.2957795f;
    uint8_t data[14];
    if (address == 0 || !ReadRegisters(address, FIRST_SAMPLE_REG, data, sizeof data))
        return false;
    sample->ax_g = SignedWord(data) / 16384.0f;
    sample->ay_g = SignedWord(data + 2) / 16384.0f;
    sample->az_g = SignedWord(data + 4) / 16384.0f;
    sample->gx_dps = SignedWord(data + 8) / 131.0f;
    sample->gy_dps = SignedWord(data + 10) / 131.0f;
    sample->gz_dps = SignedWord(data + 12) / 131.0f;
    sample->roll_deg = atan2f(sample->ay_g, sample->az_g) * degrees;
    sample->pitch_deg = atan2f(-sample->ax_g, hypotf(sample->ay_g, sample->az_g)) * degrees;
    return true;
}
