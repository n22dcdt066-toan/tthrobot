#ifndef PID_CONTROLLER_H_
#define PID_CONTROLLER_H_

#include <stdint.h>

typedef struct {
    float Kp;
    float Ki;
    float Kv;           // Hệ số Tiên lượng Feedforward (2-DOF Control theo Chương 11 Åström & Murray)
    float dt;           // Thời gian trích mẫu Ts (s)
    
    float u_min;        // Giới hạn dưới của tín hiệu điều khiển (ví dụ: -1749.3f)
    float u_max;        // Giới hạn trên của tín hiệu điều khiển (ví dụ: +1749.3f)
    float i_max;        // Giới hạn riêng cho khâu tích phân (chống integral windup)
    
    float integral;     // Trạng thái bộ tích phân (I)
} PID_Controller_t;

/* Khởi tạo thông số PID 2-DOF (kèm khâu Tiên lượng Feedforward Kv) */
void PID_Init(PID_Controller_t *pid, float kp, float ki, float kv, float dt, float u_max, float u_min);

/* Cài đặt giới hạn biên riêng cho khâu tích phân I (|integral| <= i_max) */
void PID_Set_IMax(PID_Controller_t *pid, float i_max);

/* Tính toán PID 2-DOF với Anti-windup (Clamping chuẩn Åström)
 * Trả về tín hiệu điều khiển u[k] (ngõ ra PWM ticks)
 */
float PID_Compute(PID_Controller_t *pid, float ref_val, float actual_val);

/* Xóa bộ nhớ tích phân khi dừng/lỗi để tránh giật cục khi khởi động lại */
void PID_Reset(PID_Controller_t *pid);

#endif /* PID_CONTROLLER_H_ */
