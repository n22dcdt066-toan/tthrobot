#include "pid_controller.h"

void PID_Init(PID_Controller_t *pid, float kp, float ki, float kv, float dt, float u_max, float u_min) {
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kv = kv;
    pid->dt = dt;
    pid->u_max = u_max;
    pid->u_min = u_min;
    pid->i_max = (u_max > 0.0f) ? u_max : -u_max;
    pid->integral = 0.0f;
}

void PID_Set_IMax(PID_Controller_t *pid, float i_max) {
    pid->i_max = (i_max >= 0.0f) ? i_max : -i_max;
    if (pid->integral > pid->i_max) {
        pid->integral = pid->i_max;
    } else if (pid->integral < -pid->i_max) {
        pid->integral = -pid->i_max;
    }
}

float PID_Compute(PID_Controller_t *pid, float ref_val, float actual_val) {
    float error = ref_val - actual_val;
    
    // 1. Khâu Tiên lượng Feedforward (2-DOF Control - Chương 11 Åström & Murray)
    float FF_out = pid->Kv * ref_val;

    // 2. Khâu Tỷ lệ (P)
    float P_out = pid->Kp * error;
    
    // 3. Tích phân thử nghiệm có kẹp biên riêng i_max (chống integral windup khi xoay trượt ngang)
    float temp_integral = pid->integral + pid->Ki * error * pid->dt;
    if (temp_integral > pid->i_max) {
        temp_integral = pid->i_max;
    } else if (temp_integral < -pid->i_max) {
        temp_integral = -pid->i_max;
    }
    
    // 4. Tổng tín hiệu điều khiển chưa bão hòa
    float u_unsat = FF_out + P_out + temp_integral;
    float u_out = u_unsat;
    
    // 5. Bộ hạn biên bão hòa (Saturation)
    if (u_out > pid->u_max) {
        u_out = pid->u_max;
    } else if (u_out < pid->u_min) {
        u_out = pid->u_min;
    }
    
    // 6. Anti-windup (Clamping/Conditional Integration theo chuẩn Åström)
    // Chỉ cập nhật tích phân nếu không bị bão hòa hoặc sai số kéo tín hiệu về vùng tuyến tính
    if (u_unsat == u_out || (error * u_out < 0.0f)) {
        pid->integral = temp_integral;
    }
    
    return u_out;
}

void PID_Reset(PID_Controller_t *pid) {
    pid->integral = 0.0f;
}
