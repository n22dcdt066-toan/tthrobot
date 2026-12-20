#ifndef KINEMATICS_ODOMETRY_H_
#define KINEMATICS_ODOMETRY_H_

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

/* ========================================================
 * THÔNG SỐ CƠ KHÍ CỦA ROBOT (Skid-steer 4WD)
 * (Theo requirements.md và mô hình ICR Zuo et al.)
 * ======================================================== */
#define ROBOT_WHEEL_RADIUS (0.0325f) // Bán kính bánh xe r (m) - đường kính 65mm
#define ROBOT_TRACK_WIDTH_NOMINAL                                              \
  (0.150f) // Khoảng cách hình học 2 bên b_geo (m)
#define ROBOT_TRACK_WIDTH (ROBOT_TRACK_WIDTH_NOMINAL)

/* Khoảng cách hai bên hiệu dụng b† (ICR Skid-Steer Zuo et al.):
 * Do bánh 4WD bắt buộc phải trượt lê ngang khi quay, b† lớn hơn b_geo từ 20% -
 * 40% (180mm - 210mm)
 */
#define ROBOT_TRACK_WIDTH_EFF_DEFAULT (0.190f)

/* ========================================================
 * THÔNG SỐ ENCODER & ĐỘNG CƠ (L-Type 520, Tỷ số 1:40.5)
 * ======================================================== */
#define MOTOR_PPR (11)    // Xung cơ bản
#define ENCODER_MULTI (4) // Chế độ đếm Quadrature 4x của Timer
#define GEAR_RATIO                                                             \
  (40.5f) // Tỷ số truyền thực tế 1:40.5 (đo 5 vòng ~8914 xung -> 1782
          // xung/vòng)
#define ENCODER_RESOLUTION                                                     \
  ((float)MOTOR_PPR * (float)ENCODER_MULTI * GEAR_RATIO) // 1782 xung/vòng bánh

/* ========================================================
 * THÔNG SỐ ĐIỀU KHIỂN & LẤY MẪU
 * ======================================================== */
#define CONTROL_DT (0.01f) // Chu kỳ trích mẫu Ts = 10ms (100Hz)
#define MATH_PI (3.1415926535f)

typedef struct {
  float x;         // Vị trí trục X toàn cục (m)
  float y;         // Vị trí trục Y toàn cục (m)
  float theta;     // Góc hướng toàn cục (rad), quy về [-PI, PI)
  float linear_v;  // Vận tốc tịnh tiến thực tế thân xe (m/s)
  float angular_w; // Vận tốc góc thực tế thân xe (rad/s)

  /* Hệ số hiệu chuẩn động học nâng cao (Zuo et al. 2023) */
  float alpha_FL; // Hệ số tỉ lệ bánh Trước Trái (mặc định 1.0f)
  float alpha_FR; // Hệ số tỉ lệ bánh Trước Phải (mặc định 1.0f)
  float alpha_RL; // Hệ số tỉ lệ bánh Sau Trái (mặc định 1.0f)
  float alpha_RR; // Hệ số tỉ lệ bánh Sau Phải (mặc định 1.0f)
  float track_width_eff; // Khoảng cách hai bên hiệu dụng b† (m)
} Robot_Odometry_t;

/* Chuẩn hóa góc về khoảng [-PI, +PI] */
float Wrap_Angle(float angle);

/* Khởi tạo bộ nhớ Odometry */
void Odometry_Init(Robot_Odometry_t *odom);

/* Cài đặt tham số hiệu chuẩn động học 4 bánh và Track Width hiệu dụng b† */
void Odometry_Set_Calibration(Robot_Odometry_t *odom, float alpha_FL,
                              float alpha_FR, float alpha_RL, float alpha_RR,
                              float track_width_eff);

/* Động học nghịch 4WD Skid-steer với khoảng cách danh định */
void Kinematics_Inverse(float v_ref, float w_ref, float *v_ref_FL,
                        float *v_ref_FR, float *v_ref_RL, float *v_ref_RR);

/* Động học nghịch 4WD Skid-steer với Track Width hiệu dụng b† (Zuo et al.) */
void Kinematics_Inverse_Eff(float v_ref, float w_ref, float track_width_eff,
                            float *v_ref_FL, float *v_ref_FR, float *v_ref_RL,
                            float *v_ref_RR);

/* Giải thuật Ước lượng vị trí Odometry (Midpoint Approximation + ICR) cho 4WD
 * Skid-steer */
void Odometry_Update(Robot_Odometry_t *odom, int32_t delta_FL, int32_t delta_FR,
                     int32_t delta_RL, int32_t delta_RR);

/* Cập nhật ticks Encoder Timer 16-bit và 32-bit (xử lý tràn số và đảo chiều cực
 * tính) */
void Encoder_Update_16bit(int32_t *total_ticks, int32_t *delta_ticks,
                          uint32_t current_tim_count, uint32_t *last_tim_count,
                          bool invert);
void Encoder_Update_32bit(int32_t *total_ticks, int32_t *delta_ticks,
                          uint32_t current_tim_count, uint32_t *last_tim_count,
                          bool invert);
void Encoder_Update(int32_t *total_ticks, int32_t *delta_ticks,
                    uint32_t current_tim_count, uint32_t *last_tim_count);

#endif /* KINEMATICS_ODOMETRY_H_ */
