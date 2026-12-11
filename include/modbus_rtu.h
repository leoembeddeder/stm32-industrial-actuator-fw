#ifndef MODBUS_RTU_H
#define MODBUS_RTU_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MODBUS_RTU_MAX_FRAME_LEN  256U
#define MODBUS_RTU_MIN_FRAME_LEN  4U
#define MODBUS_RTU_MAX_READ_REGS  125U

/**
 * @brief Standard Modbus RTU function codes supported by the actuator.
 */
typedef enum {
    MODBUS_FC_READ_HOLDING_REGS = 0x03U,
    MODBUS_FC_READ_INPUT_REGS   = 0x04U,
    MODBUS_FC_WRITE_SINGLE_REG  = 0x06U
} modbus_fc_t;

/**
 * @brief Standard Modbus exception codes.
 */
typedef enum {
    MODBUS_EX_ILLEGAL_FUNCTION     = 0x01U,
    MODBUS_EX_ILLEGAL_DATA_ADDRESS = 0x02U,
    MODBUS_EX_ILLEGAL_DATA_VALUE   = 0x03U
} modbus_exception_t;

/**
 * @brief Frame processing status returned by dispatcher.
 */
typedef enum {
    MODBUS_STATUS_OK = 0,          /**< Normal response built. */
    MODBUS_STATUS_EXCEPTION,       /**< Exception response built. */
    MODBUS_STATUS_IGNORED_ADDR,    /**< Frame addressed to another slave. */
    MODBUS_STATUS_ERR_CRC,         /**< CRC-16 verification failed. */
    MODBUS_STATUS_ERR_LENGTH,      /**< Frame too short or malformed. */
    MODBUS_STATUS_ERR_ARG          /**< Invalid pointer or buffer size. */
} modbus_status_t;

/**
 * @brief Optional hook to validate holding register writes (FC06).
 *
 * @param reg_addr Register address being written.
 * @param value    Proposed 16-bit register value.
 * @param user_ctx Caller context pointer.
 * @return true if value is valid, false to trigger Exception 0x03.
 */
typedef bool (*modbus_write_validate_fn)(uint16_t reg_addr,
                                         uint16_t value,
                                         void *user_ctx);

/**
 * @brief Optional RS-485 DE/RE direction control callback.
 *
 * @param tx_enable true to drive DE/RE high (TX), false for RX.
 * @param user_ctx  Caller context pointer.
 */
typedef void (*modbus_rs485_dir_fn)(bool tx_enable, void *user_ctx);

/**
 * @brief Optional UART transmit callback for Modbus replies.
 */
typedef bool (*modbus_uart_tx_fn)(const uint8_t *data, size_t len, void *user_ctx);

/**
 * @brief Modbus RTU slave context (zero dynamic allocation).
 */
typedef struct {
    uint8_t                  slave_addr;
    uint16_t                *holding_regs;
    size_t                   num_holding_regs;
    const uint16_t          *input_regs;
    size_t                   num_input_regs;
    modbus_write_validate_fn write_validate;
    modbus_rs485_dir_fn      rs485_dir_cb;
    modbus_uart_tx_fn        uart_tx_cb;
    void                    *user_ctx;
} modbus_rtu_ctx_t;

/**
 * @brief Compute standard Modbus RTU CRC-16 (poly 0xA001, seed 0xFFFF).
 *
 * @param data Pointer to frame bytes excluding CRC.
 * @param len  Number of bytes.
 * @return 16-bit CRC (low byte is transmitted first on wire).
 */
uint16_t modbus_crc16(const uint8_t *data, size_t len);

/**
 * @brief Validate CRC-16 at the tail of an incoming RTU frame.
 *
 * @param frame Complete frame including 2-byte CRC.
 * @param len   Total frame length in bytes (>= 4).
 * @return true if CRC matches, false otherwise.
 */
bool modbus_validate_crc(const uint8_t *frame, size_t len);

/**
 * @brief Initialize Modbus RTU slave context.
 *
 * @param ctx              Context pointer.
 * @param slave_addr       Slave address in [1..247].
 * @param holding_regs     Backing array for FC03/FC06.
 * @param num_holding_regs Number of holding registers.
 * @param input_regs       Backing array for FC04.
 * @param num_input_regs   Number of input registers.
 * @return true on valid configuration, false otherwise.
 */
bool modbus_rtu_init(modbus_rtu_ctx_t *ctx,
                     uint8_t slave_addr,
                     uint16_t *holding_regs,
                     size_t num_holding_regs,
                     const uint16_t *input_regs,
                     size_t num_input_regs);

/**
 * @brief Parse and dispatch a received Modbus RTU frame, building response.
 *
 * @param ctx          Modbus RTU context.
 * @param req          Incoming request bytes including CRC.
 * @param req_len      Length of incoming request in bytes.
 * @param resp         Caller buffer for response frame (>= MODBUS_RTU_MAX_FRAME_LEN).
 * @param resp_max_len Capacity of resp buffer.
 * @param resp_len     Output length of response frame (0 if no reply).
 * @return Processing status code.
 */
modbus_status_t modbus_rtu_process_frame(modbus_rtu_ctx_t *ctx,
                                         const uint8_t *req,
                                         size_t req_len,
                                         uint8_t *resp,
                                         size_t resp_max_len,
                                         size_t *resp_len);

/**
 * @brief Process frame and transmit response with RS-485 DE/RE direction control.
 *
 * @param ctx     Modbus RTU context (uses rs485_dir_cb/uart_tx_cb or HAL defaults).
 * @param req     Incoming request bytes including CRC.
 * @param req_len Length of incoming request in bytes.
 * @return Processing status code.
 */
modbus_status_t modbus_rtu_handle_and_reply(modbus_rtu_ctx_t *ctx,
                                            const uint8_t *req,
                                            size_t req_len);

#ifdef __cplusplus
}
#endif

#endif /* MODBUS_RTU_H */
