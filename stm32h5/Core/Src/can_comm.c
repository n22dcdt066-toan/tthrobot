#include "can_comm.h"
#include "cmsis_os2.h"
#include <string.h>

/* Ngoại vi FDCAN1 từ CubeMX */
extern FDCAN_HandleTypeDef hfdcan1;

/* Handle của CommTask trong FreeRTOS */
extern osThreadId_t CommTaskHandle;

/* Bộ đệm nhận CAN-FD toàn cục */
uint8_t can_rx_buffer[64];
uint32_t can_rx_dlc = 0; /* Độ dài thực tế nhận được, đọc trong CommTask */

/* ========================================================
 * KHỞI TẠO BỘ LỌC VÀ BẬT FDCAN
 * ======================================================== */
HAL_StatusTypeDef CAN_Comm_Init(void) {
    FDCAN_FilterTypeDef sFilterConfig;

    /* 
     * Cấu hình Filter: Chỉ nhận tin nhắn có ID = CAN_ID_MASTER_CMD (0x100)
     * Đưa dữ liệu vào Rx FIFO 0
     */
    sFilterConfig.IdType = FDCAN_STANDARD_ID;
    sFilterConfig.FilterIndex = 0;
    sFilterConfig.FilterType = FDCAN_FILTER_MASK;
    sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    sFilterConfig.FilterID1 = CAN_ID_MASTER_CMD; // ID cơ sở: 0x100
    sFilterConfig.FilterID2 = 0x7FF;             // Mask = 0x7FF: Khớp chính xác 100% ID 0x100

    if (HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilterConfig) != HAL_OK) {
        return HAL_ERROR;
    }

    /* Các ID khác không nằm trong bộ lọc sẽ bị từ chối (Drop) để giảm tải cho CPU */
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, 
                                     FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK) {
        return HAL_ERROR;
    }

    /* Kích hoạt ngắt khi có tin nhắn mới vào Rx FIFO 0 */
    if (HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK) {
        return HAL_ERROR;
    }

    /* Bắt đầu chạy ngoại vi FDCAN1 */
    return HAL_FDCAN_Start(&hfdcan1);
}

/* ========================================================
 * GIẢI MÃ LỆNH NHẬN ĐƯỢC TỪ MASTER
 * ======================================================== */
void CAN_Unpack_Master_Command(const uint8_t *rx_buf, uint32_t dlc_bytes, Master_Cmd_Packet_t *cmd) {
    cmd->is_valid = false;

    if (dlc_bytes < CAN_CMD_PAYLOAD_SIZE) {
        return; /* Không đủ độ dài gói lệnh */
    }

    /* Trích xuất payload (10 bytes) */
    cmd->seq_id = rx_buf[0];
    memcpy(&cmd->v_ref, &rx_buf[1], 4);
    memcpy(&cmd->w_ref, &rx_buf[5], 4);
    cmd->control_flag = rx_buf[9];
    cmd->is_valid = true;
}

/* ========================================================
 * ĐÓNG GÓI VÀ GỬI TELEMETRY (42 BYTES) QUA CAN-FD
 * ======================================================== */
HAL_StatusTypeDef CAN_Send_Feedback(const Robot_Feedback_Packet_t *fb) {
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t tx_buf[48]; /* CAN-FD hỗ trợ nấc 48 bytes (chứa trọn 42 bytes) */

    memset(tx_buf, 0, sizeof(tx_buf));

    /* 1. Đóng gói dữ liệu Telemetry vào mảng bytes */
    tx_buf[0] = fb->seq_id;
    memcpy(&tx_buf[1],  &fb->timestamp_ms, 4);
    memcpy(&tx_buf[5],  &fb->x, 4);
    memcpy(&tx_buf[9],  &fb->y, 4);
    memcpy(&tx_buf[13], &fb->theta, 4);
    memcpy(&tx_buf[17], &fb->linear_v, 4);
    memcpy(&tx_buf[21], &fb->angular_w, 4);
    memcpy(&tx_buf[25], &fb->enc_FL, 4);
    memcpy(&tx_buf[29], &fb->enc_FR, 4);
    memcpy(&tx_buf[33], &fb->enc_RL, 4);
    memcpy(&tx_buf[37], &fb->enc_RR, 4);
    tx_buf[41] = fb->state;

    /* 2. Cấu hình Frame Header */
    TxHeader.Identifier = CAN_ID_ROBOT_FEEDBACK;    // 0x200
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_48;        // Chọn DLC 48 bytes
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_OFF;          // Tốc độ không đổi
    TxHeader.FDFormat = FDCAN_FD_CAN;               // Chế độ CAN-FD
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    /* 3. Đưa vào hàng đợi phát của FDCAN */
    return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, tx_buf);
}

/* Bảng ánh xạ mã DLC sang số bytes thực tế của chuẩn CAN-FD (DLC 0..15 -> 0..64 bytes) */
static const uint8_t DLC_TO_BYTES[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};

/* ========================================================
 * HÀM NGẮT KHI CÓ TIN NHẮN ĐẾN (RX FIFO 0 CALLBACK)
 * ======================================================== */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs) {
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != 0) {
        FDCAN_RxHeaderTypeDef RxHeader;

        /* Lấy gói tin ra khỏi FIFO 0 */
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, can_rx_buffer) == HAL_OK) {
            
            /* Kiểm tra đúng ID Master gửi tới (0x100) */
            if (RxHeader.Identifier == CAN_ID_MASTER_CMD) {
                /* Chuyển đổi mã DLC sang số byte thực tế để CommTask giải mã */
                can_rx_dlc = DLC_TO_BYTES[RxHeader.DataLength & 0x0F];

                /* Đánh thức CommTask trong FreeRTOS bằng cờ FLAG_COMM_CAN_RX (0x02) */
                if (CommTaskHandle != NULL) {
                    osThreadFlagsSet(CommTaskHandle, FLAG_COMM_CAN_RX);
                }
            }
        }
    }
}
