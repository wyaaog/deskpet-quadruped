/* STM32F411 端口：PCA9685(I2C) 输出 13 路（4 外展 + 4 俯仰 + 4 膝 + 1 尾） */
#ifdef PET_STM32

#include "stm32f4xx_hal.h"

#include "hal.h"
#include "pet_params.h"

#define PCA9685_ADDR 0x40u
#define PCA9685_MODE1 0x00u
#define PCA9685_PRESCALE 0xFEu
#define PCA9685_LED0_ON_L 0x06u

extern I2C_HandleTypeDef hi2c1;
extern UART_HandleTypeDef huart1;
extern ADC_HandleTypeDef hadc1;

#ifdef PET_RENODE
/* Renode 变体：没有 PCA9685/OLED/ADC 外设模型，用 stub 保证固件逻辑可跑 */
void hal_servo_init(void) {}
void hal_servo_write(int ch, float rad) { (void)ch; (void)rad; }
int hal_i2c_write(uint8_t addr, const uint8_t *data, uint16_t len)
{
    (void)addr; (void)data; (void)len;
    return 0;
}
int hal_i2c_read(uint8_t addr, uint8_t reg, uint8_t *data, uint16_t len)
{
    (void)addr; (void)reg; (void)data; (void)len;
    return 0;
}
uint16_t hal_adc_mv(void) { return 7400; }
#else
static void pca_write(uint8_t reg, uint8_t val)
{
    HAL_I2C_Mem_Write(&hi2c1, PCA9685_ADDR << 1, reg, 1, &val, 1, 10);
}

void hal_servo_init(void)
{
    pca_write(PCA9685_MODE1, 0x10u);              /* sleep */
    pca_write(PCA9685_PRESCALE, 121u);            /* 50 Hz @25 MHz osc */
    pca_write(PCA9685_MODE1, 0x20u);              /* auto-increment, wake */
    HAL_Delay(1);
}

void hal_servo_write(int ch, float rad)
{
    int us = (int)(SERVO_CENTER_US + rad * SERVO_US_PER_RAD);
    uint16_t off;
    uint8_t buf[4];
    if (us < SERVO_US_MIN) us = SERVO_US_MIN;
    if (us > SERVO_US_MAX) us = SERVO_US_MAX;
    off = (uint16_t)(((float)us * 4096.0f) / 20000.0f);
    buf[0] = 0;
    buf[1] = 0;
    buf[2] = (uint8_t)(off & 0xFF);
    buf[3] = (uint8_t)(off >> 8);
    HAL_I2C_Mem_Write(&hi2c1, PCA9685_ADDR << 1,
                      (uint8_t)(PCA9685_LED0_ON_L + 4 * ch), 1, buf, 4, 10);
}

int hal_i2c_write(uint8_t addr, const uint8_t *data, uint16_t len)
{
    return HAL_I2C_Master_Transmit(&hi2c1, (uint16_t)addr << 1, (uint8_t *)data, len, 20);
}

int hal_i2c_read(uint8_t addr, uint8_t reg, uint8_t *data, uint16_t len)
{
    return HAL_I2C_Mem_Read(&hi2c1, (uint16_t)addr << 1, reg, 1, data, len, 20);
}
#endif

int hal_uart_read(uint8_t *buf, int maxlen)
{
    if (maxlen <= 0) return 0;
    if (HAL_UART_Receive(&huart1, buf, 1, 0) != HAL_OK) return 0;
    return 1;
}

void hal_uart_write(const uint8_t *buf, int len)
{
    if (len > 0) HAL_UART_Transmit(&huart1, (uint8_t *)buf, (uint16_t)len, 20);
}

#ifndef PET_RENODE
uint16_t hal_adc_mv(void)
{
    uint32_t raw;
    HAL_ADC_Start(&hadc1);
    HAL_ADC_PollForConversion(&hadc1, 2);
    raw = HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);
    /* 100k/33k 分压，3.3 V 参考：Vbat = raw/4095*3.3*4.03 */
    return (uint16_t)((float)raw * 3.3f * 4.03f / 4095.0f * 1000.0f);
}
#endif

void hal_led_set(int on)
{
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

uint32_t hal_millis(void)
{
    return HAL_GetTick();
}

#endif
