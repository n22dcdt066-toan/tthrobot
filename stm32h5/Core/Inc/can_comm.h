#ifndef CAN_COMM_H_
#define CAN_COMM_H_

#include <stdint.h>
#include <stdbool.h>
#include "main.h"
#include "uart_comm.h" /* Tái sử dụng struct Master_Cmd_Packet_t và Robot_Feedback_Packet_t */

/* ========================================================
 * ĐỊNH NGHĨA CAN IDENTIFIER (11-BIT STANDARD ID)
 * ======================================================== */
#define CAN_ID_MASTER_CMD       0x100   /* ID Master gửi lệnh xuống STM32 */
#define CAN_ID_ROBOT_FEEDBACK   0x200   /* ID STM32 phản hồi Telemetry lên Master */

/* Độ dài Payload thực tế */
#define CAN_CMD_PAYLOAD_SIZE    10      /* seq_id (1) + v_ref (4) + w_ref (4) + flag (1) */
#define CAN_FB_PAYLOAD_SIZE     42      /* seq_id (1) + time (4) + odom (20) + enc (16) + state (1) */

/* Cờ thông báo cho FreeRTOS CommTask */
#define FLAG_COMM_UART_RX       0x01
#define FLAG_COMM_CAN_RX        0x02

/* Buffer nhận dữ liệu CAN toàn cục */
extern uint8_t can_rx_buffer[64];
extern uint32_t can_rx_dlc;      /* Độ dài thực tế của gói tin nhận được từ CAN */

/* ========================================================
 * CÁC HÀM GIAO TIẾP CAN-FD
 * ======================================================== */

/* Khởi tạo Bộ lọc (Filter) và kích hoạt FDCAN1 */
HAL_StatusTypeDef CAN_Comm_Init(void);

/* Giải mã gói dữ liệu nhận được từ Master qua CAN */
void CAN_Unpack_Master_Command(const uint8_t *rx_buf, uint32_t dlc_bytes, Master_Cmd_Packet_t *cmd);

/* Đóng gói và phát gói tin Telemetry (42 bytes) lên bus CAN-FD */
HAL_StatusTypeDef CAN_Send_Feedback(const Robot_Feedback_Packet_t *fb);

#endif /* CAN_COMM_H_ */
