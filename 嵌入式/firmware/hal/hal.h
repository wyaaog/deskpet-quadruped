#ifndef HAL_H
#define HAL_H

#include <stdint.h>

/* 舵机通道（rad 相对中位，正负按关节正方向） */
void hal_servo_init(void);
void hal_servo_write(int ch, float rad);

/* I2C：OLED / MPU6050 / PCA9685 */
int hal_i2c_write(uint8_t addr, const uint8_t *data, uint16_t len);
int hal_i2c_read(uint8_t addr, uint8_t reg, uint8_t *data, uint16_t len);

/* 串口：HC-05 / SU-03T */
void hal_uart_init(void);
int hal_uart_read(uint8_t *buf, int maxlen);
void hal_uart_write(const uint8_t *buf, int len);

/* 电池分压（mV）与状态灯 */
uint16_t hal_adc_mv(void);
void hal_led_set(int on);

uint32_t hal_millis(void);

#endif
