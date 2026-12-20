/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.h
 * @brief          : Header for main.c file.
 *                   This file contains the common defines of the application.
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32h5xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "bno055.h"
#include "bno055_stm32.h"
#include "can_comm.h"
#include "kinematics_odometry.h"
#include "pid_controller.h"
#include "safety_fsm.h"
#include "uart_comm.h"

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */
void Motor_Set_PWM(float u_FL, float u_FR, float u_RL, float u_RR);

/* Các biến toàn cục dùng chung giữa main.c và app_freertos.c */
extern Robot_Odometry_t robot_odom;
extern Safety_FSM_t robot_fsm;
extern PID_Controller_t pid_FL, pid_FR, pid_RL, pid_RR;

extern uint32_t last_cnt32_FL, last_cnt32_FR, last_cnt32_RL, last_cnt32_RR;
extern int32_t total_enc_FL, total_enc_FR, total_enc_RL, total_enc_RR;

extern uint8_t rx_buffer[RX_PACKET_SIZE];
extern uint8_t tx_buffer[TX_PACKET_SIZE];
extern Master_Cmd_Packet_t master_cmd;
extern Robot_Feedback_Packet_t robot_fb;

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;
extern TIM_HandleTypeDef htim5;
extern TIM_HandleTypeDef htim8;
extern TIM_HandleTypeDef htim12;
extern UART_HandleTypeDef huart4;
extern I2C_HandleTypeDef hi2c3;

/* Dữ liệu cảm biến IMU BNO055 */
typedef struct {
  bno055_vector_t euler;      // x: Heading, y: Roll, z: Pitch (độ)
  bno055_vector_t gyro;       // x: wx, y: wy, z: wz (deg/s)
  bno055_vector_t linear_acc; // x: ax, y: ay, z: az (m/s2, đã trừ trọng lực)
  bool is_initialized;        // Cờ báo khởi tạo thành công
  uint8_t init_code; // Mã trạng thái: 1=OK, 2=ERR_NACK, 3=ERR_BAD_ID,
                     // 4=ERR_BUS_BUSY
} BNO055_Sensor_Data_t;

extern BNO055_Sensor_Data_t bno055_data;
/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/

/* USER CODE BEGIN Private defines */
#define PWM_MAX_DUTY (2499.0f)

/* Bù vùng chết ma sát động cơ (Deadband Compensation - Slow Decay PWM):
 * - Trong chế độ Slow Decay, điện áp hiệu dụng tuyến tính từ 0%..100% nên
 *   vùng chết ma sát tĩnh giảm từ ~50% (Fast Decay) xuống ~8% PWM
 * - Thu hẹp mượt tuyến tính trong vùng |ref_v| < PWM_DEADBAND_RAMP_VEL (0.02 m/s)
 */
#define PWM_DEADBAND_PERCENT (0.08f)
#define PWM_DEADBAND (PWM_MAX_DUTY * PWM_DEADBAND_PERCENT)
#define PWM_DEADBAND_FL (PWM_MAX_DUTY * 0.08f)
#define PWM_DEADBAND_FR (PWM_MAX_DUTY * 0.08f)
#define PWM_DEADBAND_RL (PWM_MAX_DUTY * 0.08f)
#define PWM_DEADBAND_RR (PWM_MAX_DUTY * 0.08f)
#define PWM_DEADBAND_RAMP_VEL (0.02f)

/* =========================================================================
 * CẤU HÌNH CỰC TÍNH ĐỘNG CƠ (0: Giữ nguyên, 1: Đảo chiều chân IN1 / IN2)
 * Cho phép điều chỉnh phần mềm nếu đấu ngược cực đỏ/đen motor
 * ========================================================================= */
#define MOTOR_FL_INVERT (1)
#define MOTOR_FR_INVERT (0)
#define MOTOR_RL_INVERT (1)
#define MOTOR_RR_INVERT (0)

/* =========================================================================
 * CẤU HÌNH CỰC TÍNH ENCODER (0: Đếm tăng khi tiến, 1: Đảo dấu delta ticks)
 * ========================================================================= */
#define ENCODER_FL_INVERT (0) /* TIM4 (PB6/PB7) - Trước Trái */
#define ENCODER_FR_INVERT (1) /* TIM3 (PA6/PA7) - Trước Phải */
#define ENCODER_RL_INVERT (0) /* TIM5 (PA0/PA1) - Sau Trái */
#define ENCODER_RR_INVERT (1) /* TIM8 (PC6/PC7) - Sau Phải */

/* Giới hạn xung tối đa hợp lệ trong 1 chu kỳ 10ms (~0.87 m/s) để chặn gai nhiễu tức thời */
#define ENCODER_MAX_DELTA_TICKS (75)

/* =========================================================================
 * CHẾ ĐỘ BĂM XUNG & PHANH ĐỘNG CƠ (DRV8870 / A4950):
 * - MOTOR_PWM_SLOW_DECAY = 1: Slow Decay / Brake (IN_A=100%, IN_B=ARR-u) -
 *   khuyến nghị cho DRV8870/A4950, điện áp tuyến tính từ 0%..100%
 * - MOTOR_PWM_SLOW_DECAY = 0: Fast Decay / Coast (IN_A=u, IN_B=0)
 * - MOTOR_ACTIVE_BRAKE   = 0: Thả trôi tự do khi u=0 (Coast: IN1=0, IN2=0)
 * - MOTOR_ACTIVE_BRAKE   = 1: Hãm chủ động ngắn mạch khi u=0 (IN1=100%, IN2=100%)
 * ========================================================================= */
#define MOTOR_PWM_SLOW_DECAY (1)
#define MOTOR_ACTIVE_BRAKE (0)
#define MAX_BRAKING_PWM_RATIO                                                  \
  (0.40f) /* Giới hạn xung phanh ngược tối đa 40% PWM */

/* =========================================================================
 * THÔNG SỐ ĐIỀU KHIỂN 2-DOF FEEDFORWARD & PID (Chương 11 Åström & Murray)
 * Slow Decay tuyến tính: Kv danh định ~ 2200.0f
 * ========================================================================= */
#define FEEDFORWARD_KV_FL (2200.0f)
#define FEEDFORWARD_KV_FR (2200.0f)
#define FEEDFORWARD_KV_RL (2200.0f)
#define FEEDFORWARD_KV_RR (2200.0f)

#define PID_KP (1200.0f)
#define PID_KI (450.0f)
#define PID_I_MAX                                                              \
  (450.0f) /* Giới hạn khâu tích phân I (~18% PWM) đủ triệt sai số tĩnh mà     \
            * vẫn chặn windup */

/* Hệ số lọc thông thấp EMA cho vận tốc phản hồi PID bánh xe (1.00f = không trễ pha) */
#define WHEEL_VEL_LPF_ALPHA (1.00f)

/* Bù Feedforward ma sát trượt ngang khi xoay tại chỗ / vào cua 4WD Skid-Steer */
#define ROT_SCRUB_FF_STATIC (150.0f) /* ~6% PWM bù ma sát Coulomb trượt ngang khi xoay */
#define ROT_SCRUB_FF_RAMP_W (0.15f)  /* Ramp mượt bù tĩnh trong vùng |w| < 0.15 rad/s */
#define ROT_SCRUB_FF_GAIN (250.0f)   /* PWM ticks / (rad/s) */
#define ROT_SCRUB_FF_MAX (650.0f)    /* Giới hạn bù tối đa ±650 ticks (~26% PWM) */

/* =========================================================================
 * CÂN BẰNG TỐC ĐỘ BÁNH TRƯỚC - SAU ĐỐI XỨNG (FRONT-REAR EQUALIZATION)
 * ========================================================================= */
#define FRONT_REAR_BAL_KP (250.0f)  /* PWM ticks / (m/s) */
#define FRONT_REAR_BAL_MAX (300.0f) /* Giới hạn bù tối đa ±300 ticks */

/* =========================================================================
 * BỘ ĐIỀU KHIỂN KHÓA GÓC HƯỚNG TUYỆT ĐỐI (TRUE HEADING-LOCK PID - THETA LOCK)
 * Tự động khóa cứng mũi xe bám đúng góc hướng mục tiêu khi chạy thẳng
 * ========================================================================= */
#define HEADING_LOCK_KP (1200.0f)
#define HEADING_LOCK_KI (300.0f)
#define HEADING_LOCK_KD (120.0f)
#define HEADING_LOCK_MAX_BIAS (250.0f)
#define HEADING_LOCK_I_MAX (0.60f)
#define HEADING_LOCK_GYRO_DEADBAND_DPS (0.5f)

/* =========================================================================
 * CẤU HÌNH TASK ĐỌC CẢM BIẾN IMU BNO055 ĐỘC LẬP (ImuTask - 100Hz)
 * ========================================================================= */
#define IMU_TASK_PERIOD_MS (10U)    /* 10ms = 100Hz (đổi thành 20U nếu muốn 50Hz) */
#define IMU_RETRY_PERIOD_MS (500U)  /* Chu kỳ thử khởi tạo lại khi mất kết nối IMU */
#define IMU_ZERO_FAULT_MS (1000U)   /* Phát hiện rơi về CONFIG MODE nếu toàn 0 liên tục 1s */
#define IMU_ERR_FAULT_COUNT (10U)   /* Số lần lỗi I2C liên tiếp trước khi phục hồi bus */

/* =========================================================================
 * GIỚI HẠN GIA TỐC ĐẦU VÀO (ACCELERATION RATE LIMITER - CHỐNG TRƯỢT LỐP)
 * ========================================================================= */
#define MAX_LINEAR_ACCEL (0.50f) /* m/s^2: Tăng tốc êm khớp velocity_smoother (0.5) */
#define MAX_LINEAR_DECEL (1.50f) /* m/s^2: Giảm tốc/phanh nhanh hơn velocity_smoother (-1.2) */
#define MAX_LINEAR_DECEL_TO_ROT                                                \
  (2.00f) /* m/s^2: Hạ nhanh v về 0 khi chuyển sang xoay tại chỗ */
#define MAX_ANGULAR_ACCEL                                                      \
  (4.00f) /* rad/s^2: Bám sát profile xoay từ velocity_smoother không trễ pha */

/* =========================================================================
 * THÔNG SỐ HIỆU CHUẨN ĐỘNG HỌC ICR 4WD (Zuo et al. 2023)
 * Track Width hiệu dụng b† lớn hơn khoảng cách cơ khí (0.150m) do trượt ngang
 * ========================================================================= */
#define ODOM_CALIB_ALPHA_FL (1.000f)
#define ODOM_CALIB_ALPHA_FR (1.000f)
#define ODOM_CALIB_ALPHA_RL (1.000f)
#define ODOM_CALIB_ALPHA_RR (1.000f)
#define ODOM_CALIB_TRACK_WIDTH (0.210f) /* 210 mm - hiệu chuẩn thực nghiệm CW/CCW theo BNO055 */

/* =========================================================================
 * BÀI TEST TỰ ĐỘNG CHẨN ĐOÁN KHI BẬT NGUỒN (STARTUP SELF-TEST)
 * 0: Tắt chạy thử khi bật nguồn (Khuyến nghị khi đặt xe dưới sàn)
 * 1: Bật chạy thử độc lập 4 bánh khi bật nguồn (Kê xe hổng bánh trên bàn)
 * ========================================================================= */
#define ENABLE_STARTUP_SELF_TEST (0)
/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
