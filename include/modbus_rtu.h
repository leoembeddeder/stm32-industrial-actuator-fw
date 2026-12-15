#ifndef MODBUS_RTU_H
#define MODBUS_RTU_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ring_buffer.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MODBUS_RTU_MAX_FRAME_LEN       256U
#define MODBUS_RTU_MIN_FRAME_LEN       4U
#define MODBUS_RTU_MAX_READ_REGS       125U
#define MODBUS_RTU_MAX_WRITE_MULTI_REG 123U
#define MODBUS_RTU_BROADCAST_ADDR      0U

/**
 * @brief Standard Modbus RTU function codes supported by the actuator.
 */
typedef enum {
    MODBUS_FC_READ_HOLDING_REGS = 0x03U,
    MODBUS_FC_READ_INPUT_REGS   = 0x04U,
    MODBUS_FC_WRITE_SINGLE_REG  = 0x06U,
    MODBUS_FC_WRITE_MULTI_REGS  = 0x10U
} modbus_fc_t;

/**
 * @brief Standard Modbus exception codes.
 */
typedef enum {
    MODBUS_EX_NONE                 = 0x00U,
    MODBUS_EX_ILLEGAL_FUNCTION     = 0x01U,
    MODBUS_EX_ILLEGAL_DATA_ADDRESS = 0x02U,
    MODBUS_EX_ILLEGAL_DATA_VALUE   = 0x03U,
    MODBUS_EX_SLAVE_DEVICE_FAIL    = 0x04U,
    MODBUS_EX_SLAVE_DEVICE_BUSY    = 0x06U
} modbus_exception_t;

/**
 * @brief Frame processing status returned by dispatcher.
 */
typedef enum {
    MODBUS_STATUS_OK = 0,          /**< Normal response built (or broadcast applied). */
    MODBUS_STATUS_EXCEPTION,       /**< Exception response built. */
    MODBUS_STATUS_IGNORED_ADDR,    /**< Frame addressed to another slave. */
    MODBUS_STATUS_ERR_CRC,         /**< CRC-16 verification failed. */
    MODBUS_STATUS_ERR_LENGTH,      /**< Frame too short or malformed. */
    MODBUS_STATUS_ERR_ARG          /**< Invalid pointer or buffer size. */
} modbus_status_t;

/**
 * @brief RTU receiver T1.5 / T3.5 framing state machine states.
 */
typedef enum {
    MB_RX_IDLE = 0,
    MB_RX_RECEIVING,
    MB_RX_FRAME_READY,
    MB_RX_ERR_WAIT_T35
} modbus_rx_state_t;

/**
 * @brief Bus diagnostic counters for RS-485 field health telemetry.
 */
typedef struct {
    uint32_t frames_ok;
    uint32_t broadcast_ok;
    uint32_t crc_errors;
    uint32_t t15_errors;
    uint32_t overflow_errors;
    uint32_t exceptions_sent;
    uint32_t tx_frames;
} modbus_diag_t;

/**
 * @brief RTU frame assembly & T1.5/T3.5 timing tracker.
 */
typedef struct {
    uint8_t           buf[MODBUS_RTU_MAX_FRAME_LEN];
    size_t            len;
    modbus_rx_state_t state;
    uint32_t          t15_us;
    uint32_t          t35_us;
    uint32_t          last_byte_us;
    modbus_diag_t     diag;
} modbus_rtu_rx_t;

/**
 * @brief Legacy simple write validation callback (returns true or 0x03 exception).
 */
typedef bool (*modbus_write_validate_fn)(uint16_t reg_addr,
                                         uint16_t value,
                                         void *user_ctx);

/**
 * @brief Extended write validation callback returning exact Modbus exception code.
 */
typedef modbus_exception_t (*modbus_write_check_ex_fn)(uint16_t reg_addr,
                                                       uint16_t value,
                                                       void *user_ctx);

/**
 * @brief Optional RS-485 DE/RE direction control callback.
 */
typedef void (*modbus_rs485_dir_fn)(bool tx_enable, void *user_ctx);

/**
 * @brief Optional UART transmit callback for Modbus replies.
 */
typedef bool (*modbus_uart_tx_fn)(const uint8_t *data, size_t len, void *user_ctx);

/**
 * @brief Optional critical-section lock/unlock hooks to prevent register tearing.
 */
typedef uint32_t (*modbus_lock_fn)(void *user_ctx);
typedef void     (*modbus_unlock_fn)(uint32_t state, void *user_ctx);

/**
 * @brief Modbus RTU slave context (zero dynamic allocation).
 */
typedef struct {
    uint8_t                   slave_addr;
    uint16_t                 *holding_regs;
    size_t                    num_holding_regs;
    const uint16_t           *input_regs;
    size_t                    num_input_regs;
    modbus_write_validate_fn  write_validate;
    modbus_write_check_ex_fn  write_check_ex;
    modbus_rs485_dir_fn       rs485_dir_cb;
    modbus_uart_tx_fn         uart_tx_cb;
    modbus_lock_fn            lock_cb;
    modbus_unlock_fn          unlock_cb;
    void                     *user_ctx;
    bool                      use_async_hal_tx;
} modbus_rtu_ctx_t;

/**
 * @brief Compute standard Modbus RTU CRC-16 (poly 0xA001, seed 0xFFFF).
 */
uint16_t modbus_crc16(const uint8_t *data, size_t len);

/**
 * @brief Validate CRC-16 at the tail of an incoming RTU frame.
 */
bool modbus_validate_crc(const uint8_t *frame, size_t len);

/**
 * @brief Calculate standard Modbus RTU T1.5 and T3.5 character timeouts in us.
 */
void modbus_rtu_calc_timings_us(uint32_t baudrate, uint32_t *t15_us, uint32_t *t35_us);

/**
 * @brief Initialize Modbus RTU slave context.
 */
bool modbus_rtu_init(modbus_rtu_ctx_t *ctx,
                     uint8_t slave_addr,
                     uint16_t *holding_regs,
                     size_t num_holding_regs,
                     const uint16_t *input_regs,
                     size_t num_input_regs);

/**
 * @brief Initialize RTU framing state machine for a given baudrate.
 */
void modbus_rtu_rx_init(modbus_rtu_rx_t *rx, uint32_t baudrate);

/**
 * @brief Feed one received UART byte with microsecond timestamp into RTU framer.
 */
void modbus_rtu_rx_feed_byte(modbus_rtu_rx_t *rx, uint8_t byte, uint32_t timestamp_us);

/**
 * @brief Advance T3.5 silence detection on RTU framer.
 *
 * @return true when a complete frame is ready in rx->buf[0..rx->len-1].
 */
bool modbus_rtu_rx_poll_timeout(modbus_rtu_rx_t *rx, uint32_t now_us);

/**
 * @brief Reset framer to idle after consuming a ready frame.
 */
void modbus_rtu_rx_reset(modbus_rtu_rx_t *rx);

/**
 * @brief Drain RX ring buffer, evaluate T1.5/T3.5 framing, and process ready frame.
 *
 * @return true if a valid frame addressed to this slave (or broadcast) executed.
 */
bool modbus_rtu_poll_ring(modbus_rtu_ctx_t *ctx,
                          modbus_rtu_rx_t *rx,
                          ring_buffer_t *rx_rb,
                          uint32_t now_us,
                          modbus_status_t *last_status);

/**
 * @brief Parse and dispatch a received Modbus RTU frame, building response.
 */
modbus_status_t modbus_rtu_process_frame(modbus_rtu_ctx_t *ctx,
                                         const uint8_t *req,
                                         size_t req_len,
                                         uint8_t *resp,
                                         size_t resp_max_len,
                                         size_t *resp_len);

/**
 * @brief Process frame and transmit response with RS-485 DE/RE direction control.
 */
modbus_status_t modbus_rtu_handle_and_reply(modbus_rtu_ctx_t *ctx,
                                            const uint8_t *req,
                                            size_t req_len);

#ifdef __cplusplus
}
#endif

#endif /* MODBUS_RTU_H */
