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
void hal_uart_init(void) {}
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
static uint16_t pca_err_count;

static int pca_write(uint8_t reg, uint8_t val)
{
    int i;
    for (i = 0; i < 3; i++) {
        if (HAL_I2C_Mem_Write(&hi2c1, PCA9685_ADDR << 1, reg, 1, &val, 1, 10) == HAL_OK)
            return 0;
    }
    pca_err_count++;
    return 1;
}

void hal_servo_init(void)
{
    pca_write(PCA9685_MODE1, 0x10u);              /* sleep */
    pca_write(PCA9685_PRESCALE, 121u);            /* 50 Hz @25 MHz osc */
    pca_write(PCA9685_MODE1, 0x20u);              /* auto-increment, wake */
    HAL_Delay(1);
    pca_write(PCA9685_MODE1, 0xA0u);              /* RESTART + AI */
    HAL_Delay(1);
}

void hal_servo_write(int ch, float rad)
{
    float center = SERVO_CENTER_US_TBL[ch];
    float dir = SERVO_DIR_TBL[ch];
    int us = (int)(center + dir * rad * SERVO_US_PER_RAD);
    uint16_t off;
    uint8_t buf[4];
    if (us < SERVO_MIN_US_TBL[ch]) us = SERVO_MIN_US_TBL[ch];
    if (us > SERVO_MAX_US_TBL[ch]) us = SERVO_MAX_US_TBL[ch];
    off = (uint16_t)(((float)us * 4096.0f) / 20000.0f);
    buf[0] = 0;
    buf[1] = 0;
    buf[2] = (uint8_t)(off & 0xFF);
    buf[3] = (uint8_t)(off >> 8);
    if (HAL_I2C_Mem_Write(&hi2c1, PCA9685_ADDR << 1,
                          (uint8_t)(PCA9685_LED0_ON_L + 4 * ch), 1, buf, 4, 10) != HAL_OK)
        pca_err_count++;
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

#define UART_RX_RING 128
static volatile uint8_t uart_rx_buf[UART_RX_RING];
static volatile uint16_t uart_rx_head, uart_rx_tail;
static uint8_t uart_rx_byte;

void hal_uart_init(void)
{
#ifdef PET_RENODE
    uart_rx_head = uart_rx_tail = 0;
#else
    uart_rx_head = uart_rx_tail = 0;
    HAL_UART_Receive_IT(&huart1, &uart_rx_byte, 1);
#endif
}

#ifndef PET_RENODE
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart1) {
        uint16_t next = (uint16_t)((uart_rx_head + 1u) % UART_RX_RING);
        if (next != uart_rx_tail) {
            uart_rx_buf[uart_rx_head] = uart_rx_byte;
            uart_rx_head = next;
        }
        HAL_UART_Receive_IT(&huart1, &uart_rx_byte, 1);
    }
}
#endif

int hal_uart_read(uint8_t *buf, int maxlen)
{
    int n = 0;
    if (maxlen <= 0) return 0;
    while (n < maxlen && uart_rx_tail != uart_rx_head) {
        buf[n++] = uart_rx_buf[uart_rx_tail];
        uart_rx_tail = (uint16_t)((uart_rx_tail + 1u) % UART_RX_RING);
    }
    return n;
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
