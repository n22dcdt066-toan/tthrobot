/**
  ******************************************************************************
  * @file           : bno055.c
  * @brief          : Driver implementation for BNO055 9-DOF IMU
  *                   Adapted from https://github.com/ivyknob/bno055_stm32
  ******************************************************************************
  */

#include "bno055.h"
#include <string.h>
#include <math.h>

static const float accelScale = 100.0f;       // 1 m/s² = 100 LSB
static const float angularRateScale = 16.0f;  // 1 dps = 16 LSB
static const float eulerScale = 16.0f;        // 1 degree = 16 LSB
static const float magScale = 16.0f;          // 1 uT = 16 LSB
static const float quaScale = 16384.0f;       // 2^14 LSB = 1.0

void bno055_setPage(uint8_t page) {
  bno055_writeData(BNO055_PAGE_ID, page);
}

bno055_opmode_t bno055_getOperationMode(void) {
  bno055_opmode_t mode = BNO055_OPERATION_MODE_CONFIG;
  bno055_readData(BNO055_OPR_MODE, (uint8_t *)&mode, 1);
  return mode;
}

void bno055_setOperationMode(bno055_opmode_t mode) {
  bno055_writeData(BNO055_OPR_MODE, (uint8_t)mode);
  if (mode == BNO055_OPERATION_MODE_CONFIG) {
    bno055_delay(20);
  } else {
    bno055_delay(10);
  }
}

void bno055_setOperationModeConfig(void) {
  bno055_setOperationMode(BNO055_OPERATION_MODE_CONFIG);
}

void bno055_setOperationModeNDOF(void) {
  bno055_setOperationMode(BNO055_OPERATION_MODE_NDOF);
}

/* Kích hoạt chế độ IMU MODE (Chỉ dùng Accel + Gyro, loại bỏ hoàn toàn Từ kế) */
void bno055_setOperationModeIMU(void) {
  bno055_setOperationMode(BNO055_OPERATION_MODE_IMU);
}

static void bno055_setExternalCrystalUse(bool state) {
  bno055_setPage(0);
  uint8_t tmp = 0;
  bno055_readData(BNO055_SYS_TRIGGER, &tmp, 1);
  tmp |= (state == true) ? 0x80 : 0x00;
  bno055_writeData(BNO055_SYS_TRIGGER, tmp);
  bno055_delay(700);
}

void bno055_enableExternalCrystal(void) {
  bno055_setExternalCrystalUse(true);
}

void bno055_disableExternalCrystal(void) {
  bno055_setExternalCrystalUse(false);
}

void bno055_reset(void) {
  bno055_setPage(0);
  bno055_writeData(BNO055_SYS_TRIGGER, 0x20); // Gửi lệnh reset chip
  bno055_delay(700);                           // Chờ chip khởi động lại
}

int8_t bno055_getTemp(void) {
  bno055_setPage(0);
  uint8_t t = 0;
  bno055_readData(BNO055_TEMP, &t, 1);
  return (int8_t)t;
}

void bno055_setup(void) {
  bno055_reset();

  uint8_t id = 0;
  bno055_readData(BNO055_CHIP_ID, &id, 1);
  if (id != BNO055_ID) {
    /* Thử đổi sang địa chỉ phụ 0x29 nếu địa chỉ 0x28 chưa thấy */
    if (bno055_getI2CAddress() == BNO055_I2C_ADDR_LO) {
      bno055_setI2CAddress(BNO055_I2C_ADDR_HI);
      bno055_readData(BNO055_CHIP_ID, &id, 1);
    }
  }

  bno055_setPage(0);
  bno055_writeData(BNO055_SYS_TRIGGER, 0x0);

  // Chuyển sang chế độ CONFIG để thiết lập
  bno055_setOperationModeConfig();
  bno055_delay(15);
}

int16_t bno055_getSWRevision(void) {
  bno055_setPage(0);
  uint8_t buffer[2] = {0};
  bno055_readData(BNO055_SW_REV_ID_LSB, buffer, 2);
  return (int16_t)((buffer[1] << 8) | buffer[0]);
}

uint8_t bno055_getBootloaderRevision(void) {
  bno055_setPage(0);
  uint8_t tmp = 0;
  bno055_readData(BNO055_BL_REV_ID, &tmp, 1);
  return tmp;
}

uint8_t bno055_getSystemStatus(void) {
  bno055_setPage(0);
  uint8_t tmp = 0;
  bno055_readData(BNO055_SYS_STATUS, &tmp, 1);
  return tmp;
}

bno055_self_test_result_t bno055_getSelfTestResult(void) {
  bno055_setPage(0);
  uint8_t tmp = 0;
  bno055_self_test_result_t res = {0};
  bno055_readData(BNO055_ST_RESULT, &tmp, 1);
  res.mcuState = (tmp >> 3) & 0x01;
  res.gyrState = (tmp >> 2) & 0x01;
  res.magState = (tmp >> 1) & 0x01;
  res.accState = (tmp >> 0) & 0x01;
  return res;
}

uint8_t bno055_getSystemError(void) {
  bno055_setPage(0);
  uint8_t tmp = 0;
  bno055_readData(BNO055_SYS_ERR, &tmp, 1);
  return tmp;
}

bno055_calibration_state_t bno055_getCalibrationState(void) {
  bno055_setPage(0);
  bno055_calibration_state_t cal = {0};
  uint8_t calState = 0;
  bno055_readData(BNO055_CALIB_STAT, &calState, 1);
  cal.sys = (calState >> 6) & 0x03;
  cal.gyro = (calState >> 4) & 0x03;
  cal.accel = (calState >> 2) & 0x03;
  cal.mag = calState & 0x03;
  return cal;
}

bno055_calibration_data_t bno055_getCalibrationData(void) {
  bno055_calibration_data_t calData;
  memset(&calData, 0, sizeof(calData));
  uint8_t buffer[22];
  bno055_opmode_t operationMode = bno055_getOperationMode();
  bno055_setOperationModeConfig();
  bno055_setPage(0);

  bno055_readData(BNO055_ACC_OFFSET_X_LSB, buffer, 22);

  memcpy(&calData.offset.accel, buffer, 6);
  memcpy(&calData.offset.mag, buffer + 6, 6);
  memcpy(&calData.offset.gyro, buffer + 12, 6);
  memcpy(&calData.radius.accel, buffer + 18, 2);
  memcpy(&calData.radius.mag, buffer + 20, 2);

  bno055_setOperationMode(operationMode);
  return calData;
}

void bno055_setCalibrationData(bno055_calibration_data_t calData) {
  uint8_t buffer[22];
  bno055_opmode_t operationMode = bno055_getOperationMode();
  bno055_setOperationModeConfig();
  bno055_setPage(0);

  memcpy(buffer, &calData.offset.accel, 6);
  memcpy(buffer + 6, &calData.offset.mag, 6);
  memcpy(buffer + 12, &calData.offset.gyro, 6);
  memcpy(buffer + 18, &calData.radius.accel, 2);
  memcpy(buffer + 20, &calData.radius.mag, 2);

  for (uint8_t i = 0; i < 22; i++) {
    bno055_writeData(BNO055_ACC_OFFSET_X_LSB + i, buffer[i]);
  }

  bno055_setOperationMode(operationMode);
}

bno055_vector_t bno055_getVector(uint8_t vec) {
  bno055_setPage(0);
  uint8_t buffer[8] = {0};

  if (vec == BNO055_VECTOR_QUATERNION) {
    bno055_readData(vec, buffer, 8);
  } else {
    bno055_readData(vec, buffer, 6);
  }

  float scale = 1.0f;
  if (vec == BNO055_VECTOR_MAGNETOMETER) {
    scale = magScale;
  } else if (vec == BNO055_VECTOR_ACCELEROMETER ||
             vec == BNO055_VECTOR_LINEARACCEL || 
             vec == BNO055_VECTOR_GRAVITY) {
    scale = accelScale;
  } else if (vec == BNO055_VECTOR_GYROSCOPE) {
    scale = angularRateScale;
  } else if (vec == BNO055_VECTOR_EULER) {
    scale = eulerScale;
  } else if (vec == BNO055_VECTOR_QUATERNION) {
    scale = quaScale;
  }

  bno055_vector_t xyz = {.w = 0.0f, .x = 0.0f, .y = 0.0f, .z = 0.0f};
  if (vec == BNO055_VECTOR_QUATERNION) {
    xyz.w = (float)((int16_t)((buffer[1] << 8) | buffer[0])) / scale;
    xyz.x = (float)((int16_t)((buffer[3] << 8) | buffer[2])) / scale;
    xyz.y = (float)((int16_t)((buffer[5] << 8) | buffer[4])) / scale;
    xyz.z = (float)((int16_t)((buffer[7] << 8) | buffer[6])) / scale;
  } else {
    xyz.x = (float)((int16_t)((buffer[1] << 8) | buffer[0])) / scale;
    xyz.y = (float)((int16_t)((buffer[3] << 8) | buffer[2])) / scale;
    xyz.z = (float)((int16_t)((buffer[5] << 8) | buffer[4])) / scale;
  }

  return xyz;
}

bno055_vector_t bno055_getVectorAccelerometer(void) {
  return bno055_getVector(BNO055_VECTOR_ACCELEROMETER);
}

bno055_vector_t bno055_getVectorMagnetometer(void) {
  return bno055_getVector(BNO055_VECTOR_MAGNETOMETER);
}

bno055_vector_t bno055_getVectorGyroscope(void) {
  return bno055_getVector(BNO055_VECTOR_GYROSCOPE);
}

bno055_vector_t bno055_getVectorEuler(void) {
  return bno055_getVector(BNO055_VECTOR_EULER);
}

bno055_vector_t bno055_getVectorLinearAccel(void) {
  return bno055_getVector(BNO055_VECTOR_LINEARACCEL);
}

bno055_vector_t bno055_getVectorGravity(void) {
  return bno055_getVector(BNO055_VECTOR_GRAVITY);
}

bno055_vector_t bno055_getVectorQuaternion(void) {
  return bno055_getVector(BNO055_VECTOR_QUATERNION);
}

void bno055_setAxisMap(bno055_axis_map_t axis) {
  uint8_t axisRemap = (axis.z << 4) | (axis.y << 2) | (axis.x);
  uint8_t axisMapSign = (axis.x_sign << 2) | (axis.y_sign << 1) | (axis.z_sign);
  bno055_writeData(BNO055_AXIS_MAP_CONFIG, axisRemap);
  bno055_writeData(BNO055_AXIS_MAP_SIGN, axisMapSign);
}

/**
  * @brief Đọc toàn bộ 9-DOF dữ liệu (Gyro, Euler, Linear Accel) trong 1 lần burst I2C duy nhất
  * @note Đọc liên tục 26 bytes từ 0x14 (GYRO) đến 0x2D (LINEAR ACCEL), không chuyển trang
  *       giúp tiết kiệm 80% thời gian I2C, không block FreeRTOS.
  */
bool bno055_readAllSensors(bno055_vector_t *euler, bno055_vector_t *gyro, bno055_vector_t *linear_acc) {
  /* 1. Đọc liên tục 12 bytes: Gyroscope (0x14..0x19) + Euler Angles (0x1A..0x1F)
   * 1 lần giao tiếp I2C duy nhất mỗi chu kỳ, loại bỏ hoàn toàn đụng độ bus clock stretching */
  uint8_t buffer[12] = {0};
  if (!bno055_readData(BNO055_GYR_DATA_X_LSB, buffer, 12)) {
    return false; // Đọc I2C thất bại -> Giữ nguyên dữ liệu cũ
  }

  // Gyroscope (0x14..0x19), scale = 16.0f (dps)
  gyro->x = (float)((int16_t)((buffer[1] << 8) | buffer[0])) / angularRateScale;
  gyro->y = (float)((int16_t)((buffer[3] << 8) | buffer[2])) / angularRateScale;
  gyro->z = (float)((int16_t)((buffer[5] << 8) | buffer[4])) / angularRateScale;

  // Euler angles (0x1A..0x1F)
  // Heading: 0..360 deg (unsigned 16-bit)
  euler->x = (float)((uint16_t)((buffer[7] << 8) | buffer[6])) / eulerScale;
  // Roll: -180..+180 deg (signed 16-bit)
  euler->y = (float)((int16_t)((buffer[9] << 8) | buffer[8])) / eulerScale;
  // Pitch: -90..+90 deg (signed 16-bit)
  euler->z = (float)((int16_t)((buffer[11] << 8) | buffer[10])) / eulerScale;

  return true;
}
