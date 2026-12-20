/**
  ******************************************************************************
  * @file           : bno055_stm32.h
  * @brief          : Header file for BNO055 STM32 HAL Hardware Interface
  *                   Adapted from https://github.com/ivyknob/bno055_stm32
  *                   for STM32H5 (Cortex-M33) & FreeRTOS
  ******************************************************************************
  */

#ifndef BNO055_STM32_H_
#define BNO055_STM32_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32h5xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

#define FREERTOS_ENABLED 1

/* Mã trạng thái chẩn đoán BNO055 */
#define BNO055_STAT_NOT_INIT     0  // Chưa khởi tạo
#define BNO055_STAT_OK           1  // Hoạt động bình thường (ACTIVE)
#define BNO055_STAT_ERR_NACK     2  // Không nhận ACK tại 0x28 / 0x29 và cả bus 127 địa chỉ
#define BNO055_STAT_ERR_BAD_ID   3  // Nhận I2C nhưng sai Chip ID (!= 0xA0)
#define BNO055_STAT_ERR_BUS_BUSY 4  // Bus I2C bị kẹt / treo đường truyền
#define BNO055_STAT_ERR_SCL_LOW  5  // Chân PA8 (SCL) bị kẹt mức 0V (chập mass hoặc thiếu trở kéo)
#define BNO055_STAT_ERR_SDA_LOW  6  // Chân PC9 (SDA) bị kẹt mức 0V (chập mass hoặc thiếu trở kéo)

/* Thời gian chờ I2C Timeout (ms):
 * - Read: 15ms (đủ cho burst 12 bytes + clock stretching ở 100kHz, tránh block ControlTask 100Hz quá lâu)
 * - Write: 50ms (chỉ dùng lúc khởi tạo / cấu hình mode)
 */
#define BNO055_READ_TIMEOUT   15
#define BNO055_WRITE_TIMEOUT  50

/* Địa chỉ I2C của BNO055 */
#define BNO055_I2C_ADDR_LO    0x28  // Khi chân COM3/ADR/ADD nối GND (Mặc định)
#define BNO055_I2C_ADDR_HI    0x29  // Khi chân COM3/ADR/ADD nối 3.3V
#define BNO055_I2C_ADDR       BNO055_I2C_ADDR_LO

/* Các hàm giao tiếp phần cứng I2C */
void bno055_assignI2C(I2C_HandleTypeDef *hi2c_device);
void bno055_setI2CAddress(uint8_t addr);
uint8_t bno055_getI2CAddress(void);
void bno055_delay(int time);
bool bno055_writeData(uint8_t reg, uint8_t data);
bool bno055_readData(uint8_t reg, uint8_t *data, uint8_t len);
void bno055_recoverI2C(void);

/* Hàm tiện ích khởi tạo nhanh cảm biến sang chế độ IMU Mode, trả về mã BNO055_STAT_* */
uint8_t bno055_init_IMU(I2C_HandleTypeDef *hi2c_device);

#ifdef __cplusplus
}
#endif

#endif /* BNO055_STM32_H_ */
