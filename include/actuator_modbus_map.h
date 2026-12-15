#ifndef ACTUATOR_MODBUS_MAP_H
#define ACTUATOR_MODBUS_MAP_H

#include <stdbool.h>
#include <stdint.h>

#include "actuator_fsm.h"
#include "modbus_rtu.h"
#include "nvm_store.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ACTUATOR_FW_VERSION_U16 0x0200U

/* Holding Register addresses (FC03 / FC06 / FC16) */
typedef enum {
    MB_HR_CTRL_WORD       = 0,
    MB_HR_TARGET_PERMILLE = 1,
    MB_HR_PID_KP_MILLI    = 2,
    MB_HR_PID_KI_MILLI    = 3,
    MB_HR_PID_KD_MILLI    = 4,
    MB_HR_PID_DEADBAND    = 5,
    MB_HR_PID_MIN_DRIVE   = 6,
    MB_HR_PID_MAX_SLEW    = 7,
    MB_HR_ARRIVAL_TOL     = 8,
    MB_HR_REENGAGE_TOL    = 9,
    MB_HR_SLAVE_ADDR      = 10,
    MB_HR_BAUD_CODE       = 11,
    MB_HR_COMM_TIMEOUT_MS = 12,
    MB_HR_TRAVEL_TO_MS    = 13,
    MB_HR_RATED_CURR_MA   = 14,
    MB_HR_HARD_CURR_MA    = 15,
    MB_HR_COUNT           = 16
} actuator_hr_addr_t;

/* Input Register addresses (FC04) */
typedef enum {
    MB_IR_FW_VERSION       = 0,
    MB_IR_FSM_STATE        = 1,
    MB_IR_CAL_PHASE        = 2,
    MB_IR_POS_PERMILLE     = 3,
    MB_IR_ACTIVE_TARGET    = 4,
    MB_IR_MOTOR_DRIVE_S16  = 5,
    MB_IR_FEEDBACK_MV      = 6,
    MB_IR_CURRENT_MA       = 7,
    MB_IR_I2T_LOAD         = 8,
    MB_IR_ACTIVE_FAULTS_LO = 9,
    MB_IR_ACTIVE_FAULTS_HI = 10,
    MB_IR_LATCH_FAULTS_LO  = 11,
    MB_IR_LATCH_FAULTS_HI  = 12,
    MB_IR_STATUS_FLAGS     = 13,
    MB_IR_CYCLE_COUNT_LO   = 14,
    MB_IR_CYCLE_COUNT_HI   = 15,
    MB_IR_UPTIME_S_LO      = 16,
    MB_IR_UPTIME_S_HI      = 17,
    MB_IR_LOOP_WCET_US     = 18,
    MB_IR_MB_FRAMES_OK     = 19,
    MB_IR_MB_CRC_ERRORS    = 20,
    MB_IR_MB_FRAMING_ERRS  = 21,
    MB_IR_NVM_SEQ_LO       = 22,
    MB_IR_BLACKBOX_COUNT   = 23,
    MB_IR_COUNT            = 24
} actuator_ir_addr_t;

/* Control Word (MB_HR_CTRL_WORD) bit definitions */
#define MB_CTRL_MOVE_ENABLE    (1U << 0)
#define MB_CTRL_CALIBRATE_REQ  (1U << 1)
#define MB_CTRL_FAULT_RESET    (1U << 2)
#define MB_CTRL_SAFE_STOP      (1U << 3)
#define MB_CTRL_NVM_SAVE       (1U << 4)
#define MB_CTRL_BLACKBOX_CLR   (1U << 5)

/* Status Flags (MB_IR_STATUS_FLAGS) bit definitions */
#define MB_STAT_BRAKE_ENGAGED  (1U << 0)
#define MB_STAT_CALIBRATED     (1U << 1)
#define MB_STAT_CAL_INVERTED   (1U << 2)
#define MB_STAT_NVM_VALID      (1U << 3)

/**
 * @brief Integrated bridge tying FSM, Modbus RTU context, and NVM together.
 */
typedef struct {
    actuator_fsm_t   *fsm;
    modbus_rtu_ctx_t *mb_ctx;
    modbus_rtu_rx_t  *mb_rx;
    nvm_store_t      *nvm;
    nvm_payload_t    *nvm_payload;
    uint16_t          holding_regs[MB_HR_COUNT];
    uint16_t          input_regs[MB_IR_COUNT];
    bool              nvm_save_req;
    bool              blackbox_clear_req;
} actuator_modbus_map_t;

/**
 * @brief Initialize register map from active FSM/NVM state and wire Modbus hooks.
 */
bool actuator_mb_map_init(actuator_modbus_map_t *map,
                          actuator_fsm_t *fsm,
                          modbus_rtu_ctx_t *mb_ctx,
                          modbus_rtu_rx_t *mb_rx,
                          nvm_store_t *nvm,
                          nvm_payload_t *nvm_payload);

/**
 * @brief Atomically extract command inputs & clear edge-triggered control bits.
 *
 * Also applies any pending safe runtime configuration edits (PID, timeouts)
 * when the actuator is not actively moving or calibrating.
 */
void actuator_mb_extract_command(actuator_modbus_map_t *map,
                                 actuator_command_t *cmd,
                                 bool *nvm_save_requested,
                                 bool *blackbox_clear_requested);

/**
 * @brief Atomically publish coherent 16-bit and split 32-bit telemetry registers.
 */
void actuator_mb_publish_telemetry(actuator_modbus_map_t *map,
                                   const actuator_output_t *out,
                                   const actuator_sensor_data_t *sensors,
                                   uint32_t uptime_s,
                                   uint16_t wcet_us,
                                   uint32_t uart_hw_errors);

/**
 * @brief Sync FSM/PID/NVM payload back from live runtime state before NVM save.
 */
void actuator_mb_export_nvm_payload(const actuator_modbus_map_t *map,
                                    nvm_payload_t *payload);

#ifdef __cplusplus
}
#endif

#endif /* ACTUATOR_MODBUS_MAP_H */
