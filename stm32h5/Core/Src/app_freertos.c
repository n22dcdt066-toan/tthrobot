/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * File Name          : app_freertos.c
 * Description        : FreeRTOS applicative file for 4WD Skid-Steer Robot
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

/* Includes ------------------------------------------------------------------*/
#include "app_freertos.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "kinematics_odometry.h"
#include "pid_controller.h"
#include "safety_fsm.h"
#include "uart_comm.h"
/* #include "can_comm.h" */ // Đã vô hiệu hóa CAN, hệ thống ưu tiên 100% UART4
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
/* Bộ đệm nhận DMA UART4 qua Idle Line Detection + bản sao chống ghi đè DMA */
static uint8_t rx_dma_buf[RX_PACKET_SIZE];
static uint8_t rx_packet_copy[RX_PACKET_SIZE];
static volatile uint8_t uart_tx_busy = 0;

/* Bộ làm mượt gia tốc đầu vào (Acceleration Rate Limiter) */
static float smoothed_v_ref = 0.0f;
static float smoothed_w_ref = 0.0f;

/* Lưu vận tốc đặt chu kỳ trước của 4 bánh để reset PID khi đổi chiều */
static float prev_ref_FL = 0.0f;
static float prev_ref_FR = 0.0f;
static float prev_ref_RL = 0.0f;
static float prev_ref_RR = 0.0f;

/* Vận tốc lọc EMA cho vòng PID & cân bằng trước-sau (không ảnh hưởng Odometry) */
static float filt_v_FL = 0.0f;
static float filt_v_FR = 0.0f;
static float filt_v_RL = 0.0f;
static float filt_v_RR = 0.0f;

/* Trạng thái bộ điều khiển Khóa góc hướng tuyệt đối (True Heading-Lock PID) */
static float target_locked_heading = 0.0f;
static float heading_lock_integral = 0.0f;
static bool heading_lock_active = false;
static bool heading_lock_using_imu = false;

/* Kẹp gai xung nhiễu encoder bất thường trong 1 chu kỳ 10ms */
static void Clamp_Encoder_Spike(int32_t *total_ticks, int32_t *delta_ticks) {
  if (*delta_ticks > ENCODER_MAX_DELTA_TICKS) {
    *total_ticks -= (*delta_ticks - ENCODER_MAX_DELTA_TICKS);
    *delta_ticks = ENCODER_MAX_DELTA_TICKS;
  } else if (*delta_ticks < -ENCODER_MAX_DELTA_TICKS) {
    *total_ticks -= (*delta_ticks + ENCODER_MAX_DELTA_TICKS);
    *delta_ticks = -ENCODER_MAX_DELTA_TICKS;
  }
}

/* Lấy góc hướng hiện tại cho Heading-Lock (rad, chuẩn ROS CCW dương):
 * - Ưu tiên góc Yaw thực từ BNO055 (euler.x tăng CW 0..360 nên đảo dấu)
 * - Dự phòng bằng robot_odom.theta nếu IMU chưa sẵn sàng
 */
static float Get_Heading_Lock_Angle(const BNO055_Sensor_Data_t *imu) {
  if (imu != NULL && imu->is_initialized) {
    return Wrap_Angle(-imu->euler.x * (MATH_PI / 180.0f));
  }
  return robot_odom.theta;
}

/* Bù vùng chết ma sát động cơ liên tục theo dấu tín hiệu điều khiển tổng u:
 * - Không bù nếu u ngược dấu ref_v (cho phép phanh/hãm tốc bình thường khi
 *   giảm tốc vào đích)
 * - Thu hẹp mượt tuyến tính trong vùng tốc độ đặt nhỏ |ref_v| < 0.05 m/s
 *   và gần ngưỡng u = 0 (|u| < 50) để tránh nhảy bậc PWM
 * - Giữ nguyên mức PWM_DEADBAND khi |ref_v| >= 0.05 m/s để khớp đường Kv=3400
 */
static float Apply_Deadband_Comp(float u, float ref_v, float deadband_pwm) {
  if (u * ref_v <= 0.0f) {
    return u;
  }
  float db = deadband_pwm;
  float abs_ref = fabsf(ref_v);
  if (abs_ref < PWM_DEADBAND_RAMP_VEL) {
    db *= (abs_ref / PWM_DEADBAND_RAMP_VEL);
  }
  float abs_u = fabsf(u);
  if (abs_u < 50.0f) {
    db *= (abs_u / 50.0f);
  }
  return (u > 0.0f) ? (u + db) : (u - db);
}

/* Ngoại vi DMA từ main.c */
extern DMA_HandleTypeDef handle_GPDMA1_Channel0;
/* USER CODE END Variables */
/* Definitions for ControlTask */
osThreadId_t ControlTaskHandle;
const osThreadAttr_t ControlTask_attributes = {
  .name = "ControlTask",
  .priority = (osPriority_t) osPriorityHigh,
  .stack_size = 1024 * 4
};
/* Definitions for SafetyTask */
osThreadId_t SafetyTaskHandle;
const osThreadAttr_t SafetyTask_attributes = {
  .name = "SafetyTask",
  .priority = (osPriority_t) osPriorityAboveNormal,
  .stack_size = 512 * 4
};
/* Definitions for CommTask */
osThreadId_t CommTaskHandle;
const osThreadAttr_t CommTask_attributes = {
  .name = "CommTask",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 1024 * 4
};
/* Definitions for ImuTask */
osThreadId_t ImuTaskHandle;
const osThreadAttr_t ImuTask_attributes = {
  .name = "ImuTask",
  .priority = (osPriority_t) osPriorityBelowNormal,
  .stack_size = 512 * 4
};
/* Definitions for cmd_mutex */
osMutexId_t cmd_mutexHandle;
const osMutexAttr_t cmd_mutex_attributes = {
  .name = "cmd_mutex"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
  /* 1. Khởi tạo FSM Giám sát an toàn */
  FSM_Init(&robot_fsm);

  /* 2. Khởi tạo Odometry và cài đặt hiệu chuẩn động học ICR 4WD (Zuo et al.
   * 2023) */
  Odometry_Init(&robot_odom);
  Odometry_Set_Calibration(&robot_odom, ODOM_CALIB_ALPHA_FL,
                           ODOM_CALIB_ALPHA_FR, ODOM_CALIB_ALPHA_RL,
                           ODOM_CALIB_ALPHA_RR, ODOM_CALIB_TRACK_WIDTH);

  /* 3. Khởi tạo 4 bộ điều khiển 2-DOF PID cho 4 bánh xe (FL, FR, RL, RR) */
  float pid_limit = PWM_MAX_DUTY - PWM_DEADBAND;
  PID_Init(&pid_FL, PID_KP, PID_KI, FEEDFORWARD_KV_FL, CONTROL_DT, pid_limit,
           -pid_limit);
  PID_Init(&pid_FR, PID_KP, PID_KI, FEEDFORWARD_KV_FR, CONTROL_DT, pid_limit,
           -pid_limit);
  PID_Init(&pid_RL, PID_KP, PID_KI, FEEDFORWARD_KV_RL, CONTROL_DT, pid_limit,
           -pid_limit);
  PID_Init(&pid_RR, PID_KP, PID_KI, FEEDFORWARD_KV_RR, CONTROL_DT, pid_limit,
           -pid_limit);
  PID_Set_IMax(&pid_FL, PID_I_MAX);
  PID_Set_IMax(&pid_FR, PID_I_MAX);
  PID_Set_IMax(&pid_RL, PID_I_MAX);
  PID_Set_IMax(&pid_RR, PID_I_MAX);

  /* 4. Giá trị lệnh ban đầu */
  master_cmd.v_ref = 0.0f;
  master_cmd.w_ref = 0.0f;
  master_cmd.control_flag = 0;
  master_cmd.is_valid = false;
  /* USER CODE END Init */
  /* creation of cmd_mutex */
  cmd_mutexHandle = osMutexNew(&cmd_mutex_attributes);

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */
  /* creation of ControlTask */
  ControlTaskHandle = osThreadNew(StartControlTask, NULL, &ControlTask_attributes);

  /* creation of SafetyTask */
  SafetyTaskHandle = osThreadNew(StartSafetyTask, NULL, &SafetyTask_attributes);

  /* creation of CommTask */
  CommTaskHandle = osThreadNew(StartCommTask, NULL, &CommTask_attributes);

  /* creation of ImuTask */
  ImuTaskHandle = osThreadNew(StartImuTask, NULL, &ImuTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}
/* USER CODE BEGIN Header_StartControlTask */
/**
 * @brief Function implementing the ControlTask thread (100Hz / 10ms hard
 * realtime cycle).
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartControlTask */
void StartControlTask(void *argument)
{
  /* USER CODE BEGIN ControlTask */
  uint32_t last_wake_tick = osKernelGetTickCount();

#if ENABLE_STARTUP_SELF_TEST
  /* Chạy thử chẩn đoán độc lập 4 động cơ khi bật nguồn (mỗi bánh quay nhẹ
   * 300ms) */
  osDelay(1000);
  Motor_Set_PWM(1000.0f, 0.0f, 0.0f, 0.0f); // FL
  osDelay(300);
  Motor_Set_PWM(0.0f, 1000.0f, 0.0f, 0.0f); // FR
  osDelay(300);
  Motor_Set_PWM(0.0f, 0.0f, 1000.0f, 0.0f); // RL
  osDelay(300);
  Motor_Set_PWM(0.0f, 0.0f, 0.0f, 1000.0f); // RR
  osDelay(300);
  Motor_Set_PWM(0.0f, 0.0f, 0.0f, 0.0f);
  osDelay(500);
  last_wake_tick = osKernelGetTickCount();
#endif

  /* Đồng bộ giá trị ban đầu các timer encoder trước khi vào vòng lặp 100Hz */
  last_cnt32_FL = __HAL_TIM_GET_COUNTER(&htim4);
  last_cnt32_FR = __HAL_TIM_GET_COUNTER(&htim3);
  last_cnt32_RL = __HAL_TIM_GET_COUNTER(&htim5);
  last_cnt32_RR = __HAL_TIM_GET_COUNTER(&htim8);

  /* Infinite loop */
  for (;;) {
    /* 1. Đọc 4 Encoder ngay đầu chu kỳ (sau osDelayUntil) để giữ dt = 10ms đều:
     * - FL: TIM4 (16-bit, PB6/PB7)
     * - FR: TIM3 (16-bit, PA6/PA7)
     * - RL: TIM5 (32-bit, PA0/PA1)
     * - RR: TIM8 (16-bit, PC6/PC7)
     */
    int32_t delta_FL, delta_FR, delta_RL, delta_RR;
    Encoder_Update_16bit(&total_enc_FL, &delta_FL,
                         __HAL_TIM_GET_COUNTER(&htim4), &last_cnt32_FL,
                         ENCODER_FL_INVERT);
    Encoder_Update_16bit(&total_enc_FR, &delta_FR,
                         __HAL_TIM_GET_COUNTER(&htim3), &last_cnt32_FR,
                         ENCODER_FR_INVERT);
    Encoder_Update_32bit(&total_enc_RL, &delta_RL,
                         __HAL_TIM_GET_COUNTER(&htim5), &last_cnt32_RL,
                         ENCODER_RL_INVERT);
    Encoder_Update_16bit(&total_enc_RR, &delta_RR,
                         __HAL_TIM_GET_COUNTER(&htim8), &last_cnt32_RR,
                         ENCODER_RR_INVERT);

    Clamp_Encoder_Spike(&total_enc_FL, &delta_FL);
    Clamp_Encoder_Spike(&total_enc_FR, &delta_FR);
    Clamp_Encoder_Spike(&total_enc_RL, &delta_RL);
    Clamp_Encoder_Spike(&total_enc_RR, &delta_RR);

    /* 2. Cập nhật Odometry vị trí toàn cục (Midpoint Approximation + ICR
     * Skid-Steer b†) */
    Odometry_Update(&robot_odom, delta_FL, delta_FR, delta_RL, delta_RR);

    /* 3. Tính vận tốc thực tế từng bánh xe (m/s) có xét hệ số tỉ lệ alpha */
    float k_v = (2.0f * MATH_PI * ROBOT_WHEEL_RADIUS) /
                ((float)ENCODER_RESOLUTION * CONTROL_DT);
    float actual_v_FL = robot_odom.alpha_FL * (float)delta_FL * k_v;
    float actual_v_FR = robot_odom.alpha_FR * (float)delta_FR * k_v;
    float actual_v_RL = robot_odom.alpha_RL * (float)delta_RL * k_v;
    float actual_v_RR = robot_odom.alpha_RR * (float)delta_RR * k_v;

    /* Lọc thông thấp EMA cho phản hồi vòng PID & cân bằng trước-sau */
    filt_v_FL += WHEEL_VEL_LPF_ALPHA * (actual_v_FL - filt_v_FL);
    filt_v_FR += WHEEL_VEL_LPF_ALPHA * (actual_v_FR - filt_v_FR);
    filt_v_RL += WHEEL_VEL_LPF_ALPHA * (actual_v_RL - filt_v_RL);
    filt_v_RR += WHEEL_VEL_LPF_ALPHA * (actual_v_RR - filt_v_RR);

    /* 4. Điều khiển nếu FSM cho phép chạy */
    taskENTER_CRITICAL();
    bool fsm_running = FSM_Is_Running(&robot_fsm);
    BNO055_Sensor_Data_t imu_snap = bno055_data;
    taskEXIT_CRITICAL();

    if (fsm_running) {
      float raw_target_v = 0.0f;
      float raw_target_w = 0.0f;

      /* Bảo vệ đọc master_cmd bằng Mutex, timeout 1ms để không block deadline
       * 10ms */
      if (osMutexAcquire(cmd_mutexHandle, 1) == osOK) {
        raw_target_v = master_cmd.v_ref;
        raw_target_w = master_cmd.w_ref;
        osMutexRelease(cmd_mutexHandle);
      }

      /* 4.1. Khâu làm mượt gia tốc đầu vào kép (Acceleration Rate Limiter):
       * - Tăng tốc êm theo MAX_LINEAR_ACCEL (0.50 m/s^2)
       * - Giảm tốc / đảo chiều nhanh theo MAX_LINEAR_DECEL (1.50 m/s^2) khớp
       *   velocity_smoother (-1.2 m/s^2) khi vào đích hoặc tránh vật cản
       * - Chuyển sang xoay tại chỗ (|v| < 0.01, |w| >= 0.01) hạ nhanh theo
       *   MAX_LINEAR_DECEL_TO_ROT (2.00 m/s^2) để không đi vòng cung rộng */
      float dv_max = MAX_LINEAR_ACCEL * CONTROL_DT;
      if (fabsf(raw_target_v) < 0.01f && fabsf(raw_target_w) >= 0.01f) {
        dv_max = MAX_LINEAR_DECEL_TO_ROT * CONTROL_DT;
      } else if (fabsf(raw_target_v) < fabsf(smoothed_v_ref) ||
                 (raw_target_v * smoothed_v_ref < 0.0f)) {
        dv_max = MAX_LINEAR_DECEL * CONTROL_DT;
      }
      float dv = raw_target_v - smoothed_v_ref;
      if (dv > dv_max)
        smoothed_v_ref += dv_max;
      else if (dv < -dv_max)
        smoothed_v_ref -= dv_max;
      else
        smoothed_v_ref = raw_target_v;

      float dw_max = MAX_ANGULAR_ACCEL * CONTROL_DT;
      float dw = raw_target_w - smoothed_w_ref;
      if (dw > dw_max)
        smoothed_w_ref += dw_max;
      else if (dw < -dw_max)
        smoothed_w_ref -= dw_max;
      else
        smoothed_w_ref = raw_target_w;

      /* Khi nhận lệnh dừng (|v| < 0.01 và |w| < 0.01): phanh dừng động cơ và
       * xóa bộ tích phân */
      if (fabsf(raw_target_v) < 0.01f && fabsf(raw_target_w) < 0.01f) {
        smoothed_v_ref = 0.0f;
        smoothed_w_ref = 0.0f;
        prev_ref_FL = 0.0f;
        prev_ref_FR = 0.0f;
        prev_ref_RL = 0.0f;
        prev_ref_RR = 0.0f;
        filt_v_FL = 0.0f;
        filt_v_FR = 0.0f;
        filt_v_RL = 0.0f;
        filt_v_RR = 0.0f;
        heading_lock_integral = 0.0f;
        target_locked_heading =
            Get_Heading_Lock_Angle(&imu_snap); /* Khóa góc hướng tĩnh liên tục */
        heading_lock_using_imu = imu_snap.is_initialized;
        heading_lock_active = false;
        Motor_Set_PWM(0.0f, 0.0f, 0.0f, 0.0f);
        PID_Reset(&pid_FL);
        PID_Reset(&pid_FR);
        PID_Reset(&pid_RL);
        PID_Reset(&pid_RR);
      } else {
        /* 5. Động học nghịch 4WD Skid-steer với Track Width hiệu dụng b† (ICR
         * Kinematics Zuo et al.) */
        float ref_FL, ref_FR, ref_RL, ref_RR;
        Kinematics_Inverse_Eff(smoothed_v_ref, smoothed_w_ref,
                               robot_odom.track_width_eff, &ref_FL, &ref_FR,
                               &ref_RL, &ref_RR);

        /* 5.1. Reset tích phân PID ngay khi bánh đổi chiều đặt hoặc về 0,
         * tránh mang dư lượng I từ pha đi thẳng sang pha xoay tại chỗ */
        if ((prev_ref_FL * ref_FL < 0.0f) ||
            (fabsf(prev_ref_FL) > 0.001f && fabsf(ref_FL) <= 0.001f)) {
          PID_Reset(&pid_FL);
        }
        if ((prev_ref_FR * ref_FR < 0.0f) ||
            (fabsf(prev_ref_FR) > 0.001f && fabsf(ref_FR) <= 0.001f)) {
          PID_Reset(&pid_FR);
        }
        if ((prev_ref_RL * ref_RL < 0.0f) ||
            (fabsf(prev_ref_RL) > 0.001f && fabsf(ref_RL) <= 0.001f)) {
          PID_Reset(&pid_RL);
        }
        if ((prev_ref_RR * ref_RR < 0.0f) ||
            (fabsf(prev_ref_RR) > 0.001f && fabsf(ref_RR) <= 0.001f)) {
          PID_Reset(&pid_RR);
        }
        prev_ref_FL = ref_FL;
        prev_ref_FR = ref_FR;
        prev_ref_RL = ref_RL;
        prev_ref_RR = ref_RR;

        /* 6. Tính toán 2-DOF PID từng bánh (Feedforward + Feedback PI +
         * Anti-windup có kẹp I_MAX) */
        float u_FL = PID_Compute(&pid_FL, ref_FL, filt_v_FL);
        float u_FR = PID_Compute(&pid_FR, ref_FR, filt_v_FR);
        float u_RL = PID_Compute(&pid_RL, ref_RL, filt_v_RL);
        float u_RR = PID_Compute(&pid_RR, ref_RR, filt_v_RR);

        /* 6.1. Bù Feedforward ma sát trượt ngang khi xoay 4WD Skid-Steer (Coulomb + tuyến tính) */
        if (fabsf(smoothed_w_ref) > 0.05f) {
          float abs_w = fabsf(smoothed_w_ref);
          float static_ff = ROT_SCRUB_FF_STATIC;
          if (abs_w < ROT_SCRUB_FF_RAMP_W) {
            static_ff *= (abs_w / ROT_SCRUB_FF_RAMP_W);
          }
          float sign_w = (smoothed_w_ref > 0.0f) ? 1.0f : -1.0f;
          float u_rot_ff =
              sign_w * static_ff + ROT_SCRUB_FF_GAIN * smoothed_w_ref;
          if (u_rot_ff > ROT_SCRUB_FF_MAX)
            u_rot_ff = ROT_SCRUB_FF_MAX;
          else if (u_rot_ff < -ROT_SCRUB_FF_MAX)
            u_rot_ff = -ROT_SCRUB_FF_MAX;

          u_FL -= u_rot_ff;
          u_RL -= u_rot_ff;
          u_FR += u_rot_ff;
          u_RR += u_rot_ff;
        }

        /* 7. Cân bằng tốc độ Trước - Sau đối xứng (Front-Rear Equalization) */
        float u_bal_L = FRONT_REAR_BAL_KP * (filt_v_FL - filt_v_RL);
        if (u_bal_L > FRONT_REAR_BAL_MAX)
          u_bal_L = FRONT_REAR_BAL_MAX;
        else if (u_bal_L < -FRONT_REAR_BAL_MAX)
          u_bal_L = -FRONT_REAR_BAL_MAX;

        float u_bal_R = FRONT_REAR_BAL_KP * (filt_v_FR - filt_v_RR);
        if (u_bal_R > FRONT_REAR_BAL_MAX)
          u_bal_R = FRONT_REAR_BAL_MAX;
        else if (u_bal_R < -FRONT_REAR_BAL_MAX)
          u_bal_R = -FRONT_REAR_BAL_MAX;

        u_FL -= u_bal_L;
        u_RL += u_bal_L;
        u_FR -= u_bal_R;
        u_RR += u_bal_R;

        /* 8. Bù vùng chết ma sát động cơ liên tục theo dấu u & ref_v
         * Đặt trước Heading-Lock để u_sync không làm sụp deadband một bên ở tốc độ thấp */
        u_FL = Apply_Deadband_Comp(u_FL, ref_FL, PWM_DEADBAND_FL);
        u_FR = Apply_Deadband_Comp(u_FR, ref_FR, PWM_DEADBAND_FR);
        u_RL = Apply_Deadband_Comp(u_RL, ref_RL, PWM_DEADBAND_RL);
        u_RR = Apply_Deadband_Comp(u_RR, ref_RR, PWM_DEADBAND_RR);

        /* 9. Bộ điều khiển Khóa góc hướng tuyệt đối (True Heading-Lock PID):
         * - Giữ nguyên target_locked_heading ngay từ t=0 khi bắt đầu lệnh đi thẳng
         *   (không ghi đè trong pha ramp 0 -> 0.03 m/s)
         * - Tắt hẳn khi đang xoay, vi chỉnh góc từ Nav2, hoặc tốc độ đặt <= 0.03 m/s
         */
        bool straight_cmd =
            (fabsf(raw_target_w) < 0.005f && fabsf(smoothed_w_ref) < 0.005f &&
             fabsf(raw_target_v) > 0.03f);
        if (!straight_cmd) {
          heading_lock_active = false;
          heading_lock_integral = 0.0f;
          target_locked_heading =
              Get_Heading_Lock_Angle(&imu_snap); // Cập nhật góc lái cua liên tục
          heading_lock_using_imu = imu_snap.is_initialized;
        } else {
          if (imu_snap.is_initialized != heading_lock_using_imu) {
            target_locked_heading = Get_Heading_Lock_Angle(&imu_snap);
            heading_lock_integral = 0.0f;
            heading_lock_using_imu = imu_snap.is_initialized;
          }

          if (fabsf(smoothed_v_ref) > 0.015f) {
            if (!heading_lock_active) {
              heading_lock_integral = 0.0f;
              heading_lock_active = true;
            }

            // 1. Sai số góc hướng tuyệt đối e_theta = target - actual (rad)
            float current_heading = Get_Heading_Lock_Angle(&imu_snap);
            float current_w = robot_odom.angular_w;
            if (imu_snap.is_initialized) {
              /* Lấy vận tốc góc wz thực tế từ Gyroscope BNO055 (đổi từ deg/s
               * sang rad/s), bỏ qua nhiễu tĩnh nhỏ */
              float gz_dps = imu_snap.gyro.z;
              if (fabsf(gz_dps) < HEADING_LOCK_GYRO_DEADBAND_DPS) {
                gz_dps = 0.0f;
              }
              current_w = gz_dps * (MATH_PI / 180.0f);
            }

            float e_theta = Wrap_Angle(target_locked_heading - current_heading);

            // 2. Khâu vi phân dập tắt dao động và chống vọt lố góc: -Kd * w
            float d_term = -HEADING_LOCK_KD * current_w;

            // 3. Khâu tỷ lệ P
            float p_term = HEADING_LOCK_KP * e_theta;

            // 4. Khâu tích phân I với Anti-windup clamping
            float temp_i = heading_lock_integral + (e_theta * CONTROL_DT);
            if (temp_i > HEADING_LOCK_I_MAX)
              temp_i = HEADING_LOCK_I_MAX;
            else if (temp_i < -HEADING_LOCK_I_MAX)
              temp_i = -HEADING_LOCK_I_MAX;

            float u_sync_raw = p_term + (HEADING_LOCK_KI * temp_i) + d_term;

            if (fabsf(u_sync_raw) < HEADING_LOCK_MAX_BIAS ||
                (e_theta * u_sync_raw < 0.0f)) {
              heading_lock_integral = temp_i;
            }

            float u_sync =
                p_term + (HEADING_LOCK_KI * heading_lock_integral) + d_term;
            if (u_sync > HEADING_LOCK_MAX_BIAS)
              u_sync = HEADING_LOCK_MAX_BIAS;
            else if (u_sync < -HEADING_LOCK_MAX_BIAS)
              u_sync = -HEADING_LOCK_MAX_BIAS;

            /* Tăng mượt lực khóa hướng trong vùng khởi hành tốc độ thấp */
            float abs_sv = fabsf(smoothed_v_ref);
            if (abs_sv < PWM_DEADBAND_RAMP_VEL) {
              u_sync *= (abs_sv / PWM_DEADBAND_RAMP_VEL);
            }

            // Phân phối bù vi sai cho 2 sườn robot:
            u_FL -= u_sync;
            u_RL -= u_sync;
            u_FR += u_sync;
            u_RR += u_sync;
          } else {
            heading_lock_active = false;
            heading_lock_integral = 0.0f;
          }
        }

        /* 10. Phanh chủ động (Active Braking) & Giới hạn hãm tốc dứt khoát */
        float max_braking_pwm = MAX_BRAKING_PWM_RATIO * PWM_MAX_DUTY;
        if (ref_FL > 0.001f && u_FL < -max_braking_pwm)
          u_FL = -max_braking_pwm;
        else if (ref_FL < -0.001f && u_FL > max_braking_pwm)
          u_FL = max_braking_pwm;

        if (ref_FR > 0.001f && u_FR < -max_braking_pwm)
          u_FR = -max_braking_pwm;
        else if (ref_FR < -0.001f && u_FR > max_braking_pwm)
          u_FR = max_braking_pwm;

        if (ref_RL > 0.001f && u_RL < -max_braking_pwm)
          u_RL = -max_braking_pwm;
        else if (ref_RL < -0.001f && u_RL > max_braking_pwm)
          u_RL = max_braking_pwm;

        if (ref_RR > 0.001f && u_RR < -max_braking_pwm)
          u_RR = -max_braking_pwm;
        else if (ref_RR < -0.001f && u_RR > max_braking_pwm)
          u_RR = max_braking_pwm;

        /* Bão hòa ngõ ra cuối cùng: u = sat(u, -u_max, +u_max) */
        if (u_FL > PWM_MAX_DUTY)
          u_FL = PWM_MAX_DUTY;
        if (u_FL < -PWM_MAX_DUTY)
          u_FL = -PWM_MAX_DUTY;
        if (u_FR > PWM_MAX_DUTY)
          u_FR = PWM_MAX_DUTY;
        if (u_FR < -PWM_MAX_DUTY)
          u_FR = -PWM_MAX_DUTY;
        if (u_RL > PWM_MAX_DUTY)
          u_RL = PWM_MAX_DUTY;
        if (u_RL < -PWM_MAX_DUTY)
          u_RL = -PWM_MAX_DUTY;
        if (u_RR > PWM_MAX_DUTY)
          u_RR = PWM_MAX_DUTY;
        if (u_RR < -PWM_MAX_DUTY)
          u_RR = -PWM_MAX_DUTY;

        /* 11. Xuất xung điều khiển 8 kênh Dual-PWM (TIM1 & TIM2) ra 4 Driver
         * A4950 */
        Motor_Set_PWM(u_FL, u_FR, u_RL, u_RR);
      }
    } else {
      /* Trạng thái ngắt động cơ an toàn */
      smoothed_v_ref = 0.0f;
      smoothed_w_ref = 0.0f;
      prev_ref_FL = 0.0f;
      prev_ref_FR = 0.0f;
      prev_ref_RL = 0.0f;
      prev_ref_RR = 0.0f;
      filt_v_FL = 0.0f;
      filt_v_FR = 0.0f;
      filt_v_RL = 0.0f;
      filt_v_RR = 0.0f;
      heading_lock_integral = 0.0f;
      heading_lock_active = false;
      target_locked_heading = Get_Heading_Lock_Angle(&imu_snap);
      heading_lock_using_imu = imu_snap.is_initialized;
      Motor_Set_PWM(0.0f, 0.0f, 0.0f, 0.0f);
      PID_Reset(&pid_FL);
      PID_Reset(&pid_FR);
      PID_Reset(&pid_RL);
      PID_Reset(&pid_RR);
    }

    /* Chống trôi pha chu kỳ cứng 10ms (100Hz); việc đọc BNO055 đã tách sang
     * ImuTask độc lập */
    uint32_t current_tick = osKernelGetTickCount();
    if ((uint32_t)(current_tick - last_wake_tick) > 10U) {
      last_wake_tick = current_tick;
    }
    last_wake_tick += 10U;
    osDelayUntil(last_wake_tick); /* Chu kỳ cứng 10ms (100Hz) không trôi pha */
  }
  /* USER CODE END ControlTask */
}

/* USER CODE BEGIN Header_StartSafetyTask */
/**
 * @brief Function implementing the SafetyTask thread (Watchdog 300ms monitor).
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartSafetyTask */
void StartSafetyTask(void *argument)
{
  /* USER CODE BEGIN SafetyTask */
  /* Infinite loop */
  for (;;) {
    /* Giám sát Timeout Watchdog 300ms mất kết nối với Master
     * Sử dụng critical section bảo vệ robot_fsm khỏi race condition */
    taskENTER_CRITICAL();
    FSM_Update(&robot_fsm, HAL_GetTick());
    taskEXIT_CRITICAL();

    osDelay(10); /* Kiểm tra mỗi 10ms */
  }
  /* USER CODE END SafetyTask */
}

/* USER CODE BEGIN Header_StartCommTask */
/**
 * @brief Function implementing the CommTask thread (UART4 DMA 20Hz Telemetry &
 * Command Handler).
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartCommTask */
void StartCommTask(void *argument)
{
  /* USER CODE BEGIN CommTask */
  /*
   * Khởi động nhận DMA + Idle Line Detection cho UART4:
   * HAL_UARTEx_ReceiveToIdle_DMA sẽ kích hoạt callback khi nhận đủ
   * RX_PACKET_SIZE (14 bytes) hoặc khi phát hiện ngắt UART Idle Line.
   */
  HAL_UARTEx_ReceiveToIdle_DMA(&huart4, rx_dma_buf, RX_PACKET_SIZE);
  __HAL_DMA_DISABLE_IT(&handle_GPDMA1_Channel0, DMA_IT_HT);

  /* Infinite loop */
  for (;;) {
    /* Chờ cờ từ ngắt UART (FLAG_COMM_UART_RX = 0x01).
     * Timeout 50ms: Kể cả khi Rock 5C không gửi lệnh, sau 50ms task vẫn tự thức
     * dậy để gửi gói Telemetry 83 bytes định kỳ 20Hz lên Rock 5C. */
    uint32_t flags = osThreadFlagsWait(FLAG_COMM_UART_RX, osFlagsWaitAny, 50);

    Master_Cmd_Packet_t temp_cmd;
    temp_cmd.is_valid = false;

    /* Chỉ giải mã lệnh khi cờ ngắt hợp lệ (loại trừ mã lỗi timeout 0xFFFFFFFE
     * của FreeRTOS) */
    if ((flags & 0x80000000) == 0 && (flags & FLAG_COMM_UART_RX)) {
      Unpack_Master_Command(rx_packet_copy, &temp_cmd);
    }

    if (temp_cmd.is_valid) {
      /* Bảo vệ ghi master_cmd bằng Mutex (CMSIS_V2) */
      if (osMutexAcquire(cmd_mutexHandle, 1) == osOK) {
        master_cmd = temp_cmd;
        osMutexRelease(cmd_mutexHandle);
      }

      /* Nuôi Watchdog an toàn (critical section bảo vệ robot_fsm) */
      taskENTER_CRITICAL();
      FSM_Feed_Watchdog(&robot_fsm, HAL_GetTick());
      taskEXIT_CRITICAL();

      /* Xử lý các cờ CONTROL_FLAG */
      if (temp_cmd.control_flag & 0x02) { // Bit 1: E-STOP khẩn cấp
        taskENTER_CRITICAL();
        FSM_Trigger_Fault(&robot_fsm);
        taskEXIT_CRITICAL();
      } else if (temp_cmd.control_flag & 0x01) { // Bit 0: Reset lỗi
        taskENTER_CRITICAL();
        FSM_Reset_Fault(&robot_fsm, HAL_GetTick());
        taskEXIT_CRITICAL();
      }

      if (temp_cmd.control_flag & 0x04) { // Bit 2: Reset Odometry
        taskENTER_CRITICAL();
        Odometry_Init(&robot_odom);
        Odometry_Set_Calibration(&robot_odom, ODOM_CALIB_ALPHA_FL,
                                 ODOM_CALIB_ALPHA_FR, ODOM_CALIB_ALPHA_RL,
                                 ODOM_CALIB_ALPHA_RR, ODOM_CALIB_TRACK_WIDTH);
        total_enc_FL = 0;
        total_enc_FR = 0;
        total_enc_RL = 0;
        total_enc_RR = 0;
        last_cnt32_FL = __HAL_TIM_GET_COUNTER(&htim4);
        last_cnt32_FR = __HAL_TIM_GET_COUNTER(&htim3);
        last_cnt32_RL = __HAL_TIM_GET_COUNTER(&htim5);
        last_cnt32_RR = __HAL_TIM_GET_COUNTER(&htim8);
        target_locked_heading = Get_Heading_Lock_Angle(&bno055_data);
        heading_lock_integral = 0.0f;
        heading_lock_active = false;
        heading_lock_using_imu = bno055_data.is_initialized;
        taskEXIT_CRITICAL();
      }
    }

    /* Chuẩn bị Telemetry phản hồi lên Master (bảo vệ tránh torn read) */
    robot_fb.seq_id = master_cmd.seq_id;
    robot_fb.timestamp_ms = HAL_GetTick();

    taskENTER_CRITICAL();
    robot_fb.x = robot_odom.x;
    robot_fb.y = robot_odom.y;
    robot_fb.theta = robot_odom.theta;
    robot_fb.linear_v = robot_odom.linear_v;
    robot_fb.angular_w = robot_odom.angular_w;
    robot_fb.enc_FL = total_enc_FL;
    robot_fb.enc_FR = total_enc_FR;
    robot_fb.enc_RL = total_enc_RL;
    robot_fb.enc_RR = total_enc_RR;

    /* Cảm biến BNO055 IMU 9-DOF */
    robot_fb.imu_yaw = bno055_data.euler.x;
    robot_fb.imu_pitch = bno055_data.euler.z;
    robot_fb.imu_roll = bno055_data.euler.y;
    robot_fb.imu_gx = bno055_data.gyro.x;
    robot_fb.imu_gy = bno055_data.gyro.y;
    robot_fb.imu_gz = bno055_data.gyro.z;
    robot_fb.imu_ax = bno055_data.linear_acc.x;
    robot_fb.imu_ay = bno055_data.linear_acc.y;
    robot_fb.imu_az = bno055_data.linear_acc.z;
    robot_fb.imu_status =
        bno055_data.is_initialized ? BNO055_STAT_OK : bno055_data.init_code;
    taskEXIT_CRITICAL();

    robot_fb.state = (uint8_t)robot_fsm.state;

    /* LUÔN LUÔN gửi Telemetry 83 bytes định kỳ 20Hz qua UART4 DMA lên Rock 5C
     */
    if (uart_tx_busy == 0) {
      uart_tx_busy = 1;
      Pack_Robot_Feedback(&robot_fb, tx_buffer);
      if (HAL_UART_Transmit_DMA(&huart4, tx_buffer, TX_PACKET_SIZE) != HAL_OK) {
        uart_tx_busy = 0;
      }
    }
  }
  /* USER CODE END CommTask */
}

/* USER CODE BEGIN Header_StartImuTask */
/**
* @brief Function implementing the ImuTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartImuTask */
void StartImuTask(void *argument)
{
  /* USER CODE BEGIN ImuTask */
  uint32_t last_wake_tick = osKernelGetTickCount();
  uint32_t last_imu_retry_tick = 0;
  uint32_t imu_err_count = 0;
  uint32_t imu_zero_count = 0;
  const uint32_t zero_fault_limit =
      (IMU_ZERO_FAULT_MS + IMU_TASK_PERIOD_MS - 1U) / IMU_TASK_PERIOD_MS;

  /* Infinite loop */
  for (;;) {
    bool imu_ready = bno055_data.is_initialized;

    if (imu_ready) {
      bno055_vector_t tmp_euler = {0};
      bno055_vector_t tmp_gyro = {0};
      bno055_vector_t tmp_acc = {0};

      /* Đọc I2C vào biến cục bộ ngoài critical section để không chặn
       * ControlTask / SafetyTask / CommTask */
      if (bno055_readAllSensors(&tmp_euler, &tmp_gyro, &tmp_acc)) {
        imu_err_count = 0;

        taskENTER_CRITICAL();
        bno055_data.euler = tmp_euler;
        bno055_data.gyro = tmp_gyro;
        bno055_data.linear_acc = tmp_acc;
        taskEXIT_CRITICAL();

        /* Tự động phát hiện nếu chip bị rơi về CONFIG MODE (tất cả góc và
         * gyro đều bằng 0.00 liên tục IMU_ZERO_FAULT_MS ms) */
        if (tmp_euler.x == 0.0f && tmp_euler.y == 0.0f && tmp_euler.z == 0.0f &&
            tmp_gyro.x == 0.0f && tmp_gyro.y == 0.0f && tmp_gyro.z == 0.0f) {
          if (++imu_zero_count >= zero_fault_limit) {
            imu_zero_count = 0;
            taskENTER_CRITICAL();
            bno055_data.is_initialized = false;
            taskEXIT_CRITICAL();
          }
        } else {
          imu_zero_count = 0;
        }
      } else {
        if (++imu_err_count >= IMU_ERR_FAULT_COUNT) {
          /* Mất giao tiếp liên tiếp -> Đánh dấu mất kết nối để tự phục hồi bus
           * ở chu kỳ tiếp theo */
          imu_err_count = 0;
          imu_zero_count = 0;
          taskENTER_CRITICAL();
          bno055_data.is_initialized = false;
          bno055_data.init_code = BNO055_STAT_ERR_BUS_BUSY;
          taskEXIT_CRITICAL();
        }
      }

      /* Giữ chu kỳ lấy mẫu 100Hz (10ms) ổn định không trôi pha */
      uint32_t current_tick = osKernelGetTickCount();
      if ((uint32_t)(current_tick - last_wake_tick) > IMU_TASK_PERIOD_MS) {
        last_wake_tick = current_tick;
      }
      last_wake_tick += IMU_TASK_PERIOD_MS;
      osDelayUntil(last_wake_tick);
    } else {
      /* Tự động dò tìm & kết nối lại BNO055 IMU nếu chưa sẵn sàng (500ms/lần)
       */
      uint32_t now = HAL_GetTick();
      if ((uint32_t)(now - last_imu_retry_tick) >= IMU_RETRY_PERIOD_MS) {
        last_imu_retry_tick = now;
        uint8_t init_code = bno055_init_IMU(&hi2c3);

        taskENTER_CRITICAL();
        bno055_data.init_code = init_code;
        bno055_data.is_initialized = (init_code == BNO055_STAT_OK);
        taskEXIT_CRITICAL();

        imu_err_count = 0;
        imu_zero_count = 0;
      }

      osDelay(20);
      last_wake_tick = osKernelGetTickCount();
    }
  }
  /* USER CODE END ImuTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
/**
 * @brief  Callback DMA + Idle Line Detection cho UART4.
 *
 * Được gọi bởi HAL khi:
 *   - HAL_UART_RXEVENT_TC  : DMA nhận đủ 14 bytes
 *   - HAL_UART_RXEVENT_IDLE: Phát hiện ngắt Idle Line trên đường bus UART
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
  if (huart->Instance == UART4) {
    if (Size == RX_PACKET_SIZE) {
      /* Kiểm tra nhanh 2 bytes header và sao chép sang buffer riêng trước khi
       * khởi động lại DMA để tránh ghi đè dữ liệu khi CommTask đang giải mã */
      if (rx_dma_buf[0] == PACKET_HEADER_1 &&
          rx_dma_buf[1] == PACKET_HEADER_2) {
        memcpy(rx_packet_copy, rx_dma_buf, RX_PACKET_SIZE);
        if (CommTaskHandle != NULL) {
          osThreadFlagsSet(CommTaskHandle, FLAG_COMM_UART_RX);
        }
      }
    }

    /* Khởi động lại DMA nhận gói kế tiếp */
    HAL_UARTEx_ReceiveToIdle_DMA(&huart4, rx_dma_buf, RX_PACKET_SIZE);
    __HAL_DMA_DISABLE_IT(&handle_GPDMA1_Channel0, DMA_IT_HT);
  }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == UART4) {
    uart_tx_busy = 0; /* Giải phóng cờ bận DMA TX */
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == UART4) {
    uart_tx_busy = 0; /* Đảm bảo giải phóng cờ bận TX nếu có lỗi phần cứng */

    /* Xóa toàn bộ cờ lỗi phần cứng UART */
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_PEFLAG(huart);

    /* Khôi phục trạng thái RxState để tiếp tục nhận */
    huart->RxState = HAL_UART_STATE_READY;
    huart->ErrorCode = HAL_UART_ERROR_NONE;

    HAL_UARTEx_ReceiveToIdle_DMA(&huart4, rx_dma_buf, RX_PACKET_SIZE);
    __HAL_DMA_DISABLE_IT(&handle_GPDMA1_Channel0, DMA_IT_HT);
  }
}
/* USER CODE END Application */

