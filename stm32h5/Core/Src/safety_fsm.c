#include "safety_fsm.h"

void FSM_Init(Safety_FSM_t *fsm) {
    fsm->state = STATE_INIT;
    fsm->last_cmd_tick = 0;
}

void FSM_Update(Safety_FSM_t *fsm, uint32_t current_tick_ms) {
    switch (fsm->state) {
        case STATE_INIT:
            fsm->state = STATE_READY;
            break;
            
        case STATE_READY:
            break;
            
        case STATE_RUNNING:
            if ((current_tick_ms - fsm->last_cmd_tick) > TIMEOUT_CMD_MS) {
                // Quá hạn 300ms không có lệnh từ Master -> Chuyển sang FAULT_STOP
                fsm->state = STATE_FAULT_STOP;
            }
            break;
            
        case STATE_FAULT_STOP:
            break;
    }
}

void FSM_Feed_Watchdog(Safety_FSM_t *fsm, uint32_t current_tick_ms) {
    fsm->last_cmd_tick = current_tick_ms;
    
    if (fsm->state == STATE_READY) {
        fsm->state = STATE_RUNNING;
    }
}

void FSM_Trigger_Fault(Safety_FSM_t *fsm) {
    fsm->state = STATE_FAULT_STOP;
}

void FSM_Reset_Fault(Safety_FSM_t *fsm, uint32_t current_tick_ms) {
    /* Chỉ reset khi đang ở trạng thái lỗi để tránh ép STATE_RUNNING quay lại STATE_READY */
    if (fsm->state == STATE_FAULT_STOP) {
        fsm->last_cmd_tick = current_tick_ms; /* Reset watchdog timestamp để không bị timeout ngay lập tức */
        fsm->state = STATE_READY;
    }
}

bool FSM_Is_Running(Safety_FSM_t *fsm) {
    return (fsm->state == STATE_RUNNING);
}
