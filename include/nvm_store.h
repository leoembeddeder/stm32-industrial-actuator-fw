#ifndef NVM_STORE_H
#define NVM_STORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "actuator_types.h"
#include "pid_controller.h"

#ifdef __cplusplus
extern "C" {
#endif

#define NVM_BLACKBOX_CAP 8U
#define NVM_MAGIC        0x41435456U /* "ACTV" */
#define NVM_VERSION      0x0001U
#define NVM_COMMIT_MARK  0xCAFEBABEU

/**
 * @brief Persistent fault blackbox entry (16 bytes).
 */
typedef struct {
    uint32_t timestamp_ms;
    uint32_t fault_mask;
    uint16_t state_before;
    uint16_t position_permille;
    uint16_t target_permille;
    uint16_t current_ma;
} nvm_blackbox_entry_t;

/**
 * @brief Persistent actuator configuration, calibration, and fault blackbox.
 */
typedef struct {
    uint8_t              slave_addr;
    uint8_t              baud_code;
    uint16_t             reserved0;
    pid_config_t         pid;
    actuator_cal_data_t  cal;
    uint16_t             rated_current_ma;
    uint16_t             hard_current_ma;
    uint32_t             comm_timeout_ms;
    uint32_t             travel_timeout_ms;
    uint32_t             cycle_count;
    nvm_blackbox_entry_t blackbox[NVM_BLACKBOX_CAP];
    uint8_t              blackbox_head;
    uint8_t              blackbox_count;
    uint16_t             reserved1;
} nvm_payload_t;

/**
 * @brief Result of booting / loading from multi-bank Flash storage.
 */
typedef enum {
    NVM_LOAD_OK = 0,               /**< Latest bank valid; all other banks valid or cleanly erased. */
    NVM_LOAD_RECOVERED_ONE_BANK,   /**< Torn/corrupt bank detected; recovered from latest intact bank. */
    NVM_LOAD_DEFAULTS              /**< No valid bank found; factory defaults loaded. */
} nvm_load_status_t;

/**
 * @brief N-bank round-robin wear-leveled NVM manager state (zero heap).
 */
typedef struct {
    uint8_t  active_bank;
    uint8_t  bank_count;
    uint32_t seq_num;
    bool     has_valid_bank;
} nvm_store_t;

/**
 * @brief Compute IEEE 802.3 CRC-32 (polynomial 0xEDB88320 reflected).
 */
uint32_t nvm_crc32(const void *data, size_t len);

/**
 * @brief Populate factory default NVM payload.
 */
void nvm_payload_set_defaults(nvm_payload_t *payload);

/**
 * @brief Load latest valid payload across banks [0 .. N-1], falling back to defaults.
 */
nvm_load_status_t nvm_load(nvm_store_t *store, nvm_payload_t *payload);

/**
 * @brief Atomically persist payload to the next Flash bank in the wear-leveling ring and verify readback.
 */
bool nvm_save(nvm_store_t *store, const nvm_payload_t *payload);

/**
 * @brief Append a fault event into the blackbox ring buffer inside payload.
 */
void nvm_blackbox_push(nvm_payload_t *payload, const nvm_blackbox_entry_t *entry);

/**
 * @brief Clear all fault blackbox entries in payload.
 */
void nvm_blackbox_clear(nvm_payload_t *payload);

/**
 * @brief Map baud_code [0..4] to standard Modbus baudrate [9600..115200].
 */
uint32_t nvm_baud_from_code(uint8_t baud_code);

#ifdef __cplusplus
}
#endif

#endif /* NVM_STORE_H */
