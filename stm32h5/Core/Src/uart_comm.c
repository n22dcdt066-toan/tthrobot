#include "uart_comm.h"
#include <string.h>

static void float_to_bytes(float val, uint8_t *buf) {
    memcpy(buf, &val, 4);
}

static float bytes_to_float(const uint8_t *buf) {
    float val;
    memcpy(&val, buf, 4);
    return val;
}

static void uint32_to_bytes(uint32_t val, uint8_t *buf) {
    memcpy(buf, &val, 4);
}

static void int32_to_bytes(int32_t val, uint8_t *buf) {
    memcpy(buf, &val, 4);
}

uint16_t Calculate_CRC16(const uint8_t *data, uint16_t length) {
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < length; i++) {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x0001) {
                crc = (crc >> 1) ^ 0xA001;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

void Unpack_Master_Command(const uint8_t *rx_buf, Master_Cmd_Packet_t *cmd) {
    cmd->is_valid = false;
    
    // 1. Kiểm tra 2 bytes Header [0xAA, 0x55]
    if (rx_buf[0] != PACKET_HEADER_1 || rx_buf[1] != PACKET_HEADER_2) {
        return; 
    }
    
    // 2. Kiểm tra CRC16
    uint16_t received_crc = rx_buf[RX_PACKET_SIZE - 2] | (rx_buf[RX_PACKET_SIZE - 1] << 8);
    uint16_t calculated_crc = Calculate_CRC16(rx_buf, RX_PACKET_SIZE - 2);
    
    if (received_crc != calculated_crc) {
        return; // CRC không khớp
    }
    
    // 3. Trích xuất payload
    cmd->seq_id = rx_buf[2];
    cmd->v_ref = bytes_to_float(&rx_buf[3]);
    cmd->w_ref = bytes_to_float(&rx_buf[7]);
    cmd->control_flag = rx_buf[11];
    cmd->is_valid = true;
}

void Pack_Robot_Feedback(const Robot_Feedback_Packet_t *fb, uint8_t *tx_buf) {
    // 1. Header [0x55, 0xAA]
    tx_buf[0] = PACKET_RSP_HEADER_1;
    tx_buf[1] = PACKET_RSP_HEADER_2;
    
    // 2. Payload cơ bản (Odometry + Encoders + FSM State)
    tx_buf[2] = fb->seq_id;
    uint32_to_bytes(fb->timestamp_ms, &tx_buf[3]);
    
    float_to_bytes(fb->x, &tx_buf[7]);
    float_to_bytes(fb->y, &tx_buf[11]);
    float_to_bytes(fb->theta, &tx_buf[15]);
    
    float_to_bytes(fb->linear_v, &tx_buf[19]);
    float_to_bytes(fb->angular_w, &tx_buf[23]);
    
    int32_to_bytes(fb->enc_FL, &tx_buf[27]);
    int32_to_bytes(fb->enc_FR, &tx_buf[31]);
    int32_to_bytes(fb->enc_RL, &tx_buf[35]);
    int32_to_bytes(fb->enc_RR, &tx_buf[39]);
    
    tx_buf[43] = fb->state;
    
    // 3. Payload Cảm biến BNO055 IMU 9-DOF (37 bytes)
    float_to_bytes(fb->imu_yaw,   &tx_buf[44]);
    float_to_bytes(fb->imu_pitch, &tx_buf[48]);
    float_to_bytes(fb->imu_roll,  &tx_buf[52]);
    
    float_to_bytes(fb->imu_gx,    &tx_buf[56]);
    float_to_bytes(fb->imu_gy,    &tx_buf[60]);
    float_to_bytes(fb->imu_gz,    &tx_buf[64]);
    
    float_to_bytes(fb->imu_ax,    &tx_buf[68]);
    float_to_bytes(fb->imu_ay,    &tx_buf[72]);
    float_to_bytes(fb->imu_az,    &tx_buf[76]);
    
    tx_buf[80] = fb->imu_status;
    
    // 4. Tính và chèn CRC16 (2 bytes cuối: tx_buf[81] và tx_buf[82])
    uint16_t crc = Calculate_CRC16(tx_buf, TX_PACKET_SIZE - 2);
    tx_buf[81] = (uint8_t)(crc & 0xFF);
    tx_buf[82] = (uint8_t)((crc >> 8) & 0xFF);
}
