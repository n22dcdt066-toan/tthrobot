/**
  ******************************************************************************
  * @file           : bno055.h
  * @brief          : Header file for Bosch BNO055 Intelligent 9-axis sensor
  *                   Adapted from https://github.com/ivyknob/bno055_stm32
  ******************************************************************************
  */

#ifndef BNO055_H_
#define BNO055_H_

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include "bno055_stm32.h"

#define START_BYTE            0xAA
#define RESPONSE_BYTE         0xBB
#define ERROR_BYTE            0xEE

#define ERROR_WRITE_SUCCESS   0x01
#define ERROR_WRITE_FAIL      0x03
#define ERROR_REGMAP_INV_ADDR 0x04
#define ERROR_REGMAP_WRITE_DIS 0x05
#define ERROR_WRONG_START_BYTE 0x06
#define ERROR_BUS_OVERRUN_ERR 0x07
#define ERROR_MAX_LEN_ERR     0x08
#define ERROR_MIN_LEN_ERR     0x09
#define ERROR_RECV_CHAR_TIMEOUT 0x0A

#define REG_WRITE             0x00
#define REG_READ              0x01

/* BNO055 Page 0 Registers */
#define BNO055_ID             (0xA0)
#define BNO055_CHIP_ID        0x00  // value: 0xA0
#define BNO055_ACC_ID         0x01  // value: 0xFB
#define BNO055_MAG_ID         0x02  // value: 0x32
#define BNO055_GYRO_ID        0x03  // value: 0x0F
#define BNO055_SW_REV_ID_LSB  0x04  // value: 0x08
#define BNO055_SW_REV_ID_MSB  0x05  // value: 0x03
#define BNO055_BL_REV_ID      0x06  // N/A
#define BNO055_PAGE_ID        0x07
#define BNO055_ACC_DATA_X_LSB 0x08
#define BNO055_ACC_DATA_X_MSB 0x09
#define BNO055_ACC_DATA_Y_LSB 0x0A
#define BNO055_ACC_DATA_Y_MSB 0x0B
#define BNO055_ACC_DATA_Z_LSB 0x0C
#define BNO055_ACC_DATA_Z_MSB 0x0D
#define BNO055_MAG_DATA_X_LSB 0x0E
#define BNO055_MAG_DATA_X_MSB 0x0F
#define BNO055_MAG_DATA_Y_LSB 0x10
#define BNO055_MAG_DATA_Y_MSB 0x11
#define BNO055_MAG_DATA_Z_LSB 0x12
#define BNO055_MAG_DATA_Z_MSB 0x13
#define BNO055_GYR_DATA_X_LSB 0x14
#define BNO055_GYR_DATA_X_MSB 0x15
#define BNO055_GYR_DATA_Y_LSB 0x16
#define BNO055_GYR_DATA_Y_MSB 0x17
#define BNO055_GYR_DATA_Z_LSB 0x18
#define BNO055_GYR_DATA_Z_MSB 0x19
#define BNO055_EUL_HEADING_LSB 0x1A
#define BNO055_EUL_HEADING_MSB 0x1B
#define BNO055_EUL_ROLL_LSB   0x1C
#define BNO055_EUL_ROLL_MSB   0x1D
#define BNO055_EUL_PITCH_LSB  0x1E
#define BNO055_EUL_PITCH_MSB  0x1F
#define BNO055_QUA_DATA_W_LSB 0x20
#define BNO055_QUA_DATA_W_MSB 0x21
#define BNO055_QUA_DATA_X_LSB 0x22
#define BNO055_QUA_DATA_X_MSB 0x23
#define BNO055_QUA_DATA_Y_LSB 0x24
#define BNO055_QUA_DATA_Y_MSB 0x25
#define BNO055_QUA_DATA_Z_LSB 0x26
#define BNO055_QUA_DATA_Z_MSB 0x27
#define BNO055_LIA_DATA_X_LSB 0x28
#define BNO055_LIA_DATA_X_MSB 0x29
#define BNO055_LIA_DATA_Y_LSB 0x2A
#define BNO055_LIA_DATA_Y_MSB 0x2B
#define BNO055_LIA_DATA_Z_LSB 0x2C
#define BNO055_LIA_DATA_Z_MSB 0x2D
#define BNO055_GRV_DATA_X_LSB 0x2E
#define BNO055_GRV_DATA_X_MSB 0x2F
#define BNO055_GRV_DATA_Y_LSB 0x30
#define BNO055_GRV_DATA_Y_MSB 0x31
#define BNO055_GRV_DATA_Z_LSB 0x32
#define BNO055_GRV_DATA_Z_MSB 0x33
#define BNO055_TEMP           0x34
#define BNO055_CALIB_STAT     0x35
#define BNO055_ST_RESULT      0x36
#define BNO055_INT_STATUS     0x37
#define BNO055_SYS_CLK_STATUS 0x38
#define BNO055_SYS_STATUS     0x39
#define BNO055_SYS_ERR        0x3A
#define BNO055_UNIT_SEL       0x3B
#define BNO055_OPR_MODE       0x3D
#define BNO055_PWR_MODE       0x3E
#define BNO055_SYS_TRIGGER    0x3F
#define BNO055_TEMP_SOURCE    0x40
#define BNO055_AXIS_MAP_CONFIG 0x41
#define BNO055_AXIS_MAP_SIGN  0x42
#define BNO055_ACC_OFFSET_X_LSB 0x55
#define BNO055_ACC_OFFSET_X_MSB 0x56
#define BNO055_ACC_OFFSET_Y_LSB 0x57
#define BNO055_ACC_OFFSET_Y_MSB 0x58
#define BNO055_ACC_OFFSET_Z_LSB 0x59
#define BNO055_ACC_OFFSET_Z_MSB 0x5A
#define BNO055_MAG_OFFSET_X_LSB 0x5B
#define BNO055_MAG_OFFSET_X_MSB 0x5C
#define BNO055_MAG_OFFSET_Y_LSB 0x5D
#define BNO055_MAG_OFFSET_Y_MSB 0x5E
#define BNO055_MAG_OFFSET_Z_LSB 0x5F
#define BNO055_MAG_OFFSET_Z_MSB 0x60
#define BNO055_GYR_OFFSET_X_LSB 0x61
#define BNO055_GYR_OFFSET_X_MSB 0x62
#define BNO055_GYR_OFFSET_Y_LSB 0x63
#define BNO055_GYR_OFFSET_Y_MSB 0x64
#define BNO055_GYR_OFFSET_Z_LSB 0x65
#define BNO055_GYR_OFFSET_Z_MSB 0x66
#define BNO055_ACC_RADIUS_LSB 0x67
#define BNO055_ACC_RADIUS_MSB 0x68
#define BNO055_MAG_RADIUS_LSB 0x69
#define BNO055_MAG_RADIUS_MSB 0x6A

/* BNO055 Page 1 Registers */
#define BNO055_ACC_CONFIG     0x08
#define BNO055_MAG_CONFIG     0x09
#define BNO055_GYRO_CONFIG_0  0x0A
#define BNO055_GYRO_CONFIG_1  0x0B
#define BNO055_ACC_SLEEP_CONFIG 0x0C
#define BNO055_GYR_SLEEP_CONFIG 0x0D
#define BNO055_INT_MSK        0x0F
#define BNO055_INT_EN         0x10

/* BNO055 Operation Modes */
typedef enum {
  BNO055_OPERATION_MODE_CONFIG = 0x00,
  // Sensor Mode (Thô)
  BNO055_OPERATION_MODE_ACCONLY = 0x01,
  BNO055_OPERATION_MODE_MAGONLY = 0x02,
  BNO055_OPERATION_MODE_GYRONLY = 0x03,
  BNO055_OPERATION_MODE_ACCMAG  = 0x04,
  BNO055_OPERATION_MODE_ACCGYRO = 0x05,
  BNO055_OPERATION_MODE_MAGGYRO = 0x06,
  BNO055_OPERATION_MODE_AMG     = 0x07,
  // Fusion Mode (Tự động tính góc)
  BNO055_OPERATION_MODE_IMU     = 0x08,  // <-- CHẾ ĐỘ IMU (Accel + Gyro, BỎ TỪ KẾ)
  BNO055_OPERATION_MODE_COMPASS = 0x09,
  BNO055_OPERATION_MODE_M4G     = 0x0A,
  BNO055_OPERATION_MODE_NDOF_FMC_OFF = 0x0B,
  BNO055_OPERATION_MODE_NDOF    = 0x0C
} bno055_opmode_t;

typedef struct {
  uint8_t mcuState;
  uint8_t gyrState;
  uint8_t magState;
  uint8_t accState;
} bno055_self_test_result_t;

typedef struct {
  uint8_t sys;
  uint8_t gyro;
  uint8_t mag;
  uint8_t accel;
} bno055_calibration_state_t;

typedef struct {
  int16_t x;
  int16_t y;
  int16_t z;
} bno055_vector_xyz_int16_t;

typedef struct {
  bno055_vector_xyz_int16_t gyro;
  bno055_vector_xyz_int16_t mag;
  bno055_vector_xyz_int16_t accel;
} bno055_calibration_offset_t;

typedef struct {
  uint16_t mag;
  uint16_t accel;
} bno055_calibration_radius_t;

typedef struct {
  bno055_calibration_offset_t offset;
  bno055_calibration_radius_t radius;
} bno055_calibration_data_t;

/* Cấu trúc vector đầu ra (dùng float tối ưu cho Cortex-M33 FPU) */
typedef struct {
  float w;
  float x;
  float y;
  float z;
} bno055_vector_t;

typedef struct {
  uint8_t x;
  uint8_t x_sign;
  uint8_t y;
  uint8_t y_sign;
  uint8_t z;
  uint8_t z_sign;
} bno055_axis_map_t;

typedef enum {
  BNO055_VECTOR_ACCELEROMETER = 0x08,  // m/s²
  BNO055_VECTOR_MAGNETOMETER  = 0x0E,  // uT
  BNO055_VECTOR_GYROSCOPE     = 0x14,  // dps (deg/s)
  BNO055_VECTOR_EULER         = 0x1A,  // degrees
  BNO055_VECTOR_QUATERNION    = 0x20,  // Không đơn vị
  BNO055_VECTOR_LINEARACCEL   = 0x28,  // m/s² (đã trừ trọng lực)
  BNO055_VECTOR_GRAVITY       = 0x2E   // m/s²
} bno055_vector_type_t;

/* Khởi tạo và chế độ hoạt động */
void bno055_setPage(uint8_t page);
void bno055_setup(void);
void bno055_reset(void);
bno055_opmode_t bno055_getOperationMode(void);
void bno055_setOperationMode(bno055_opmode_t mode);
void bno055_setOperationModeConfig(void);
void bno055_setOperationModeNDOF(void);
void bno055_setOperationModeIMU(void); /* CHẾ ĐỘ IMU MODE */

void bno055_enableExternalCrystal(void);
void bno055_disableExternalCrystal(void);

int8_t bno055_getTemp(void);
uint8_t bno055_getBootloaderRevision(void);
uint8_t bno055_getSystemStatus(void);
uint8_t bno055_getSystemError(void);
int16_t bno055_getSWRevision(void);

bno055_self_test_result_t bno055_getSelfTestResult(void);
bno055_calibration_state_t bno055_getCalibrationState(void);
bno055_calibration_data_t bno055_getCalibrationData(void);
void bno055_setCalibrationData(bno055_calibration_data_t calData);

/* Các hàm đọc vector cảm biến */
bno055_vector_t bno055_getVector(uint8_t vec);
bno055_vector_t bno055_getVectorAccelerometer(void);
bno055_vector_t bno055_getVectorMagnetometer(void);
bno055_vector_t bno055_getVectorGyroscope(void);
bno055_vector_t bno055_getVectorEuler(void);
bno055_vector_t bno055_getVectorLinearAccel(void);
bno055_vector_t bno055_getVectorGravity(void);
/* Đọc toàn bộ 9-DOF dữ liệu (Euler + Gyro + Linear Accel) trong 1 lần burst I2C duy nhất */
bool bno055_readAllSensors(bno055_vector_t *euler, bno055_vector_t *gyro, bno055_vector_t *linear_acc);

void bno055_setAxisMap(bno055_axis_map_t axis);

#ifdef __cplusplus
}
#endif

#endif /* BNO055_H_ */
