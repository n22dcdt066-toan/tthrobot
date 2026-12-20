/**
  ******************************************************************************
  * @file           : bno055_stm32.c
  * @brief          : Hardware interface implementation for BNO055 on STM32H5
  *                   Supports I2C with Clock Stretching and FreeRTOS Safe Delays.
  ******************************************************************************
  */

#include "bno055_stm32.h"
#include "bno055.h"
#include "main.h"
#include <stdio.h>

#if FREERTOS_ENABLED
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"
#endif

static I2C_HandleTypeDef *_bno055_i2c_port = NULL;
static uint8_t _bno055_addr = BNO055_I2C_ADDR_LO;

void bno055_assignI2C(I2C_HandleTypeDef *hi2c_device) {
  _bno055_i2c_port = hi2c_device;
}

void bno055_setI2CAddress(uint8_t addr) {
  _bno055_addr = addr;
}

uint8_t bno055_getI2CAddress(void) {
  return _bno055_addr;
}

void bno055_delay(int time) {
#if FREERTOS_ENABLED
  /* Kiểm tra FreeRTOS scheduler đã chạy chưa để tránh treo/HardFault */
  if (osKernelGetState() == osKernelRunning) {
    osDelay(time);
  } else {
    HAL_Delay(time);
  }
#else
  HAL_Delay(time);
#endif
}

static void bno055_bus_delay(void) {
  volatile uint32_t cnt = 400; // ~5us at 250MHz
  while (cnt--) {
    __NOP();
  }
}

void bno055_recoverI2C(void) {
  if (_bno055_i2c_port == NULL) {
    return;
  }

  /* 1. Reset ngoại vi I2C3 */
  _bno055_i2c_port->State = HAL_I2C_STATE_RESET;
  __HAL_RCC_I2C3_FORCE_RESET();
  bno055_bus_delay();
  __HAL_RCC_I2C3_RELEASE_RESET();

  /* 2. Cấu hình tạm PA8 (SCL) và PC9 (SDA) thành GPIO Output Open-Drain */
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;

  GPIO_InitStruct.Pin = GPIO_PIN_8;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  GPIO_InitStruct.Pin = GPIO_PIN_9;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* Thả SDA và SCL mức cao */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_9, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);
  bno055_bus_delay();

  /* 3. Phát tối đa 18 xung Clock trên SCL để nhả bất kỳ slave nào đang giữ bus */
  for (int i = 0; i < 18; i++) {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);
    bno055_bus_delay();
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);
    bno055_bus_delay();
    if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_9) == GPIO_PIN_SET) {
      break; /* Slave đã nhả SDA */
    }
  }

  /* 4. Phát tín hiệu STOP chuẩn I2C: SCL thấp -> SDA thấp -> SCL cao -> SDA cao */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);
  bno055_bus_delay();
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_9, GPIO_PIN_RESET);
  bno055_bus_delay();
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);
  bno055_bus_delay();
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_9, GPIO_PIN_SET);
  bno055_bus_delay();

  /* 5. Cấu hình lại PA8, PC9 sang Alternate Function AF4 cho I2C3 */
  GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF4_I2C3;

  GPIO_InitStruct.Pin = GPIO_PIN_8;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  GPIO_InitStruct.Pin = GPIO_PIN_9;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* 6. Khởi tạo lại I2C3 và cấu hình bộ lọc */
  HAL_I2C_Init(_bno055_i2c_port);
  HAL_I2CEx_ConfigAnalogFilter(_bno055_i2c_port, I2C_ANALOGFILTER_ENABLE);
  _bno055_i2c_port->ErrorCode = HAL_I2C_ERROR_NONE;
  bno055_delay(2);
}

bool bno055_writeData(uint8_t reg, uint8_t data) {
  if (_bno055_i2c_port == NULL) {
    return false;
  }
  HAL_StatusTypeDef res = HAL_I2C_Mem_Write(_bno055_i2c_port, _bno055_addr << 1, reg,
                                            I2C_MEMADD_SIZE_8BIT, &data, 1, BNO055_WRITE_TIMEOUT);
  if (res != HAL_OK) {
    _bno055_i2c_port->State = HAL_I2C_STATE_READY;
    _bno055_i2c_port->ErrorCode = HAL_I2C_ERROR_NONE;
    __HAL_I2C_CLEAR_FLAG(_bno055_i2c_port, I2C_FLAG_BERR | I2C_FLAG_ARLO | I2C_FLAG_OVR | I2C_FLAG_TIMEOUT | I2C_FLAG_AF);
    return false;
  }
  return true;
}

bool bno055_readData(uint8_t reg, uint8_t *data, uint8_t len) {
  if (_bno055_i2c_port == NULL) {
    return false;
  }
  /* Sử dụng HAL_I2C_Mem_Read với Repeated START theo đúng chuẩn giao tiếp BNO055 */
  HAL_StatusTypeDef res = HAL_I2C_Mem_Read(_bno055_i2c_port, _bno055_addr << 1, reg,
                                           I2C_MEMADD_SIZE_8BIT, data, len, BNO055_READ_TIMEOUT);
  if (res != HAL_OK) {
    _bno055_i2c_port->State = HAL_I2C_STATE_READY;
    _bno055_i2c_port->ErrorCode = HAL_I2C_ERROR_NONE;
    __HAL_I2C_CLEAR_FLAG(_bno055_i2c_port, I2C_FLAG_BERR | I2C_FLAG_ARLO | I2C_FLAG_OVR | I2C_FLAG_TIMEOUT | I2C_FLAG_AF);
    return false;
  }
  return true;
}

/**
  * @brief Khởi tạo cảm biến BNO055 sang chế độ IMU Mode (Chỉ Accel + Gyro, bỏ từ kế)
  * @param hi2c_device Con trỏ tới I2C_HandleTypeDef (ví dụ &hi2c3)
  * @retval Mã chẩn đoán BNO055_STAT_*
  */
uint8_t bno055_init_IMU(I2C_HandleTypeDef *hi2c_device) {
  bno055_assignI2C(hi2c_device);

  /* 0. Chẩn đoán phần cứng: Đo mức điện áp tĩnh của SCL (PA8) và SDA (PC9) */
  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_8) == GPIO_PIN_RESET) {
    /* Thử phục hồi bus (reset I2C3 + kéo lên nội + phát xung nhả bus) trước khi kết luận kẹt cứng SCL */
    bno055_recoverI2C();
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_8) == GPIO_PIN_RESET) {
      return BNO055_STAT_ERR_SCL_LOW; // 5: PA8 (SCL) vẫn bị kẹt mức 0V!
    }
  }
  if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_9) == GPIO_PIN_RESET) {
    /* SDA bị kéo thấp (có thể do slave bị gián đoạn giữa chừng) -> Thử 9 xung Clock nhả bus */
    bno055_recoverI2C();
    if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_9) == GPIO_PIN_RESET) {
      return BNO055_STAT_ERR_SDA_LOW; // 6: PC9 (SDA) vẫn bị kẹt mức 0V!
    }
  }

  /* Phục hồi Bus nếu trạng thái bận hoặc có lỗi cờ treo */
  if (hi2c_device->State != HAL_I2C_STATE_READY ||
      __HAL_I2C_GET_FLAG(hi2c_device, I2C_FLAG_BUSY) != RESET ||
      hi2c_device->ErrorCode != HAL_I2C_ERROR_NONE) {
    bno055_recoverI2C();
  }

  /* 1. Dò tìm địa chỉ I2C bằng cách đọc trực tiếp thanh ghi CHIP_ID (0x00)
   * LƯU Ý QUAN TRỌNG: BNO055 không phản hồi lệnh IsDeviceReady (0-byte write poll),
   * chip Bosch bắt buộc phải gửi kèm địa chỉ thanh ghi (Mem_Read) mới phản hồi ACK! */
  uint8_t detected_addr = 0;
  HAL_StatusTypeDef last_st_28 = HAL_ERROR;
  HAL_StatusTypeDef last_st_29 = HAL_ERROR;
  uint8_t chip_id_28 = 0;
  uint8_t chip_id_29 = 0;

  /* Đảm bảo cờ lỗi và trạng thái I2C3 sạch sẽ trước khi thăm dò */
  hi2c_device->ErrorCode = HAL_I2C_ERROR_NONE;
  hi2c_device->State = HAL_I2C_STATE_READY;
  __HAL_I2C_CLEAR_FLAG(hi2c_device, I2C_FLAG_BERR | I2C_FLAG_ARLO | I2C_FLAG_OVR | I2C_FLAG_TIMEOUT | I2C_FLAG_AF);

  for (int trial = 0; trial < 5; trial++) {
    /* Thử đọc Chip ID tại 0x28 (ADD nối GND) */
    last_st_28 = HAL_I2C_Mem_Read(hi2c_device, BNO055_I2C_ADDR_LO << 1, BNO055_CHIP_ID,
                                  I2C_MEMADD_SIZE_8BIT, &chip_id_28, 1, 50);
    if (last_st_28 == HAL_OK && chip_id_28 == BNO055_ID) {
      detected_addr = BNO055_I2C_ADDR_LO; // 0x28
      break;
    }

    /* Xóa cờ lỗi AF do 0x28 NACK để chuẩn bị gửi tiếp tới 0x29 */
    hi2c_device->ErrorCode = HAL_I2C_ERROR_NONE;
    hi2c_device->State = HAL_I2C_STATE_READY;
    __HAL_I2C_CLEAR_FLAG(hi2c_device, I2C_FLAG_AF | I2C_FLAG_BERR);

    /* Thử đọc Chip ID tại 0x29 (ADD nối 3.3V) */
    last_st_29 = HAL_I2C_Mem_Read(hi2c_device, BNO055_I2C_ADDR_HI << 1, BNO055_CHIP_ID,
                                  I2C_MEMADD_SIZE_8BIT, &chip_id_29, 1, 50);
    if (last_st_29 == HAL_OK && chip_id_29 == BNO055_ID) {
      detected_addr = BNO055_I2C_ADDR_HI; // 0x29
      break;
    }

    /* Xóa cờ lỗi trước chu kỳ thử tiếp theo */
    hi2c_device->ErrorCode = HAL_I2C_ERROR_NONE;
    hi2c_device->State = HAL_I2C_STATE_READY;
    __HAL_I2C_CLEAR_FLAG(hi2c_device, I2C_FLAG_AF | I2C_FLAG_BERR);

    bno055_delay(30);
  }

  /* Nếu chưa thấy, kích hoạt phục hồi bus và thử lại */
  if (detected_addr == 0) {
    bno055_recoverI2C();
    last_st_28 = HAL_I2C_Mem_Read(hi2c_device, BNO055_I2C_ADDR_LO << 1, BNO055_CHIP_ID,
                                  I2C_MEMADD_SIZE_8BIT, &chip_id_28, 1, 50);
    if (last_st_28 == HAL_OK && chip_id_28 == BNO055_ID) {
      detected_addr = BNO055_I2C_ADDR_LO;
    } else {
      last_st_29 = HAL_I2C_Mem_Read(hi2c_device, BNO055_I2C_ADDR_HI << 1, BNO055_CHIP_ID,
                                    I2C_MEMADD_SIZE_8BIT, &chip_id_29, 1, 50);
      if (last_st_29 == HAL_OK && chip_id_29 == BNO055_ID) {
        detected_addr = BNO055_I2C_ADDR_HI;
      }
    }
  }

  if (detected_addr == 0) {
    /* Đưa chẩn đoán chi tiết vào bno055_data để ESP32 hiển thị trực tiếp lên bảng Telemetry! */
    bno055_data.euler.x = (float)last_st_28;              // 0=OK, 1=HAL_ERROR, 2=HAL_BUSY, 3=HAL_TIMEOUT
    bno055_data.euler.z = (float)chip_id_28;              // Byte đọc được ở 0x28 (chuẩn phải là 0xA0 = 160)
    bno055_data.euler.y = (float)hi2c_device->ErrorCode;  // Mã lỗi HAL (0x04=NACK, 0x20=TIMEOUT, 0x01=BERR)
    bno055_data.gyro.x  = (float)(hi2c_device->Instance->ISR); // Thanh ghi trạng thái I2C_ISR
    bno055_data.gyro.y  = (float)last_st_29;              // Mã trả về tại 0x29
    bno055_data.gyro.z  = (float)chip_id_29;              // Byte đọc được tại 0x29
    return BNO055_STAT_ERR_NACK; // 2: Cả 0x28 và 0x29 đều không đọc được Chip ID (0xA0)
  }

  bno055_setI2CAddress(detected_addr);
  bno055_delay(20);

  /* 2. Đọc thử Chip ID để chắc chắn chip phản hồi đúng mã nhận diện 0xA0 */
  uint8_t chip_id = 0;
  for (int retry = 0; retry < 5; retry++) {
    bno055_readData(BNO055_CHIP_ID, &chip_id, 1);
    if (chip_id == BNO055_ID) {
      break;
    }
    bno055_delay(30);
  }

  if (chip_id != BNO055_ID) {
    return BNO055_STAT_ERR_BAD_ID; // 3: Sai mã Chip ID (!= 0xA0)
  }

  /* 3. Đưa chip về CONFIG mode trước khi cấu hình */
  bno055_setOperationModeConfig();
  bno055_delay(25);

  /* 4. Chọn Page 0 và thiết lập clock nội */
  bno055_setPage(0);
  bno055_writeData(BNO055_SYS_TRIGGER, 0x00);
  bno055_delay(20);

  /* 5. Chuyển sang IMU MODE (0x08: Chỉ dùng Accel + Gyro, bỏ qua từ kế) */
  bno055_setOperationModeIMU();
  bno055_delay(50); // Chờ 50ms để Sensor Fusion Engine khởi động hoàn chỉnh

  return BNO055_STAT_OK; // 1: Thành công
}
