#include "kinematics_odometry.h"

float Wrap_Angle(float angle) {
    while (angle > MATH_PI) angle -= 2.0f * MATH_PI;
    while (angle <= -MATH_PI) angle += 2.0f * MATH_PI;
    return angle;
}

void Odometry_Init(Robot_Odometry_t *odom) {
    odom->x = 0.0f;
    odom->y = 0.0f;
    odom->theta = 0.0f;
    odom->linear_v = 0.0f;
    odom->angular_w = 0.0f;

    odom->alpha_FL = 1.000f;
    odom->alpha_FR = 1.000f;
    odom->alpha_RL = 1.000f;
    odom->alpha_RR = 1.000f;
    odom->track_width_eff = ROBOT_TRACK_WIDTH_EFF_DEFAULT;
}

void Odometry_Set_Calibration(Robot_Odometry_t *odom, 
                              float alpha_FL, float alpha_FR, 
                              float alpha_RL, float alpha_RR, 
                              float track_width_eff) {
    odom->alpha_FL = alpha_FL;
    odom->alpha_FR = alpha_FR;
    odom->alpha_RL = alpha_RL;
    odom->alpha_RR = alpha_RR;
    if (track_width_eff > 0.05f) {
        odom->track_width_eff = track_width_eff;
    }
}

void Kinematics_Inverse_Eff(float v_ref, float w_ref, float track_width_eff, 
                            float *v_ref_FL, float *v_ref_FR, float *v_ref_RL, float *v_ref_RR) {
    float v_L = v_ref - (track_width_eff / 2.0f) * w_ref;
    float v_R = v_ref + (track_width_eff / 2.0f) * w_ref;

    // Phân phối vận tốc cho 4 bánh (4WD Skid-steer)
    *v_ref_FL = v_L;
    *v_ref_RL = v_L;
    *v_ref_FR = v_R;
    *v_ref_RR = v_R;
}

void Kinematics_Inverse(float v_ref, float w_ref, float *v_ref_FL, float *v_ref_FR, float *v_ref_RL, float *v_ref_RR) {
    Kinematics_Inverse_Eff(v_ref, w_ref, ROBOT_TRACK_WIDTH_NOMINAL, v_ref_FL, v_ref_FR, v_ref_RL, v_ref_RR);
}

void Odometry_Update(Robot_Odometry_t *odom, int32_t delta_FL, int32_t delta_FR, int32_t delta_RL, int32_t delta_RR) {
    // 1. Quãng đường lăn từng bánh có hệ số hiệu chuẩn alpha_i:
    // s_i = alpha_i * (2*pi*r / N) * delta_ticks
    float k_s = (2.0f * MATH_PI * ROBOT_WHEEL_RADIUS) / (float)ENCODER_RESOLUTION;
    
    float s_FL = odom->alpha_FL * k_s * (float)delta_FL;
    float s_FR = odom->alpha_FR * k_s * (float)delta_FR;
    float s_RL = odom->alpha_RL * k_s * (float)delta_RL;
    float s_RR = odom->alpha_RR * k_s * (float)delta_RR;

    // 2. Tổng hợp phản hồi hai sườn trái và phải (trung bình bánh trước và sau)
    float s_L = (s_FL + s_RL) / 2.0f;
    float s_R = (s_FR + s_RR) / 2.0f;

    // 3. Ước lượng dịch chuyển trung bình và góc xoay với track width hiệu dụng b†
    float delta_s = (s_R + s_L) / 2.0f;
    float delta_theta = (s_R - s_L) / odom->track_width_eff;

    // 4. Vận tốc thực tế thân xe
    odom->linear_v = delta_s / CONTROL_DT;
    odom->angular_w = delta_theta / CONTROL_DT;

    // 5. Cập nhật vị trí toàn cục (Midpoint Approximation)
    odom->x += delta_s * cosf(odom->theta + delta_theta / 2.0f);
    odom->y += delta_s * sinf(odom->theta + delta_theta / 2.0f);
    odom->theta = Wrap_Angle(odom->theta + delta_theta);
}

void Encoder_Update_16bit(int32_t *total_ticks, int32_t *delta_ticks, uint32_t current_tim_count, uint32_t *last_tim_count, bool invert) {
    int16_t diff = (int16_t)((uint16_t)current_tim_count - (uint16_t)*last_tim_count);
    *delta_ticks = invert ? -(int32_t)diff : (int32_t)diff;
    *last_tim_count = current_tim_count;
    *total_ticks += *delta_ticks;
}

void Encoder_Update_32bit(int32_t *total_ticks, int32_t *delta_ticks, uint32_t current_tim_count, uint32_t *last_tim_count, bool invert) {
    int32_t diff = (int32_t)(current_tim_count - *last_tim_count);
    *delta_ticks = invert ? -diff : diff;
    *last_tim_count = current_tim_count;
    *total_ticks += *delta_ticks;
}

void Encoder_Update(int32_t *total_ticks, int32_t *delta_ticks, uint32_t current_tim_count, uint32_t *last_tim_count) {
    Encoder_Update_32bit(total_ticks, delta_ticks, current_tim_count, last_tim_count, false);
}
