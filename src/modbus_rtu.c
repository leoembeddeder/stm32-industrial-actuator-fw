#include "modbus_rtu.h"
#include "hal_stm32_port.h"

#include <string.h>

static uint16_t read_u16_be(const uint8_t *buf)
{
    return (uint16_t)(((uint16_t)buf[0] << 8) | (uint16_t)buf[1]);
}

static void write_u16_be(uint8_t *buf, uint16_t val)
{
    buf[0] = (uint8_t)((val >> 8) & 0xFFU);
    buf[1] = (uint8_t)(val & 0xFFU);
}

static void append_crc(uint8_t *frame, size_t payload_len)
{
    uint16_t crc = modbus_crc16(frame, payload_len);
    frame[payload_len]      = (uint8_t)(crc & 0xFFU);
    frame[payload_len + 1U] = (uint8_t)((crc >> 8) & 0xFFU);
}

static uint32_t ctx_lock(const modbus_rtu_ctx_t *ctx)
{
    if ((ctx != NULL) && (ctx->lock_cb != NULL)) {
        return ctx->lock_cb(ctx->user_ctx);
    }
    return 0U;
}

static void ctx_unlock(const modbus_rtu_ctx_t *ctx, uint32_t state)
{
    if ((ctx != NULL) && (ctx->unlock_cb != NULL)) {
        ctx->unlock_cb(state, ctx->user_ctx);
    }
}

static modbus_exception_t validate_write(const modbus_rtu_ctx_t *ctx,
                                         uint16_t reg_addr,
                                         uint16_t value)
{
    if (ctx->write_check_ex != NULL) {
        return ctx->write_check_ex(reg_addr, value, ctx->user_ctx);
    }
    if (ctx->write_validate != NULL) {
        return ctx->write_validate(reg_addr, value, ctx->user_ctx)
                   ? MODBUS_EX_NONE
                   : MODBUS_EX_ILLEGAL_DATA_VALUE;
    }
    return MODBUS_EX_NONE;
}

static modbus_status_t build_exception(uint8_t slave_addr,
                                       uint8_t fc,
                                       modbus_exception_t ex_code,
                                       bool is_broadcast,
                                       uint8_t *resp,
                                       size_t resp_max_len,
                                       size_t *resp_len)
{
    if (is_broadcast) {
        *resp_len = 0U;
        return MODBUS_STATUS_EXCEPTION;
    }
    if (resp_max_len < 5U) {
        *resp_len = 0U;
        return MODBUS_STATUS_ERR_ARG;
    }

    resp[0] = slave_addr;
    resp[1] = (uint8_t)(fc | 0x80U);
    resp[2] = (uint8_t)ex_code;
    append_crc(resp, 3U);
    *resp_len = 5U;
    return MODBUS_STATUS_EXCEPTION;
}

uint16_t modbus_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFU;
    if (data == NULL) {
        return crc;
    }

    for (size_t i = 0U; i < len; i++) {
        crc ^= (uint16_t)data[i];
        for (uint8_t bit = 0U; bit < 8U; bit++) {
            if ((crc & 0x0001U) != 0U) {
                crc = (uint16_t)((crc >> 1) ^ 0xA001U);
            } else {
                crc = (uint16_t)(crc >> 1);
            }
        }
    }
    return crc;
}

bool modbus_validate_crc(const uint8_t *frame, size_t len)
{
    if ((frame == NULL) || (len < MODBUS_RTU_MIN_FRAME_LEN)) {
        return false;
    }

    uint16_t calc = modbus_crc16(frame, len - 2U);
    uint16_t recv = (uint16_t)frame[len - 2U] |
                    ((uint16_t)frame[len - 1U] << 8);
    return calc == recv;
}

void modbus_rtu_calc_timings_us(uint32_t baudrate, uint32_t *t15_us, uint32_t *t35_us)
{
    uint32_t b = (baudrate == 0U) ? 9600U : baudrate;
    uint32_t t15;
    uint32_t t35;

    if (b <= 19200U) {
        /* 11 bits per RTU character: 1.5 char = 16.5 bit-times, 3.5 char = 38.5 bit-times. */
        t15 = 16500000U / b;
        t35 = 38500000U / b;
    } else {
        /* Modbus Serial Line Spec V1.02 fixed timers above 19200 bps. */
        t15 = 750U;
        t35 = 1750U;
    }

    if (t15_us != NULL) {
        *t15_us = t15;
    }
    if (t35_us != NULL) {
        *t35_us = t35;
    }
}

bool modbus_rtu_init(modbus_rtu_ctx_t *ctx,
                     uint8_t slave_addr,
                     uint16_t *holding_regs,
                     size_t num_holding_regs,
                     const uint16_t *input_regs,
                     size_t num_input_regs)
{
    if ((ctx == NULL) || (slave_addr < 1U) || (slave_addr > 247U)) {
        return false;
    }
    if ((num_holding_regs > 0U) && (holding_regs == NULL)) {
        return false;
    }
    if ((num_input_regs > 0U) && (input_regs == NULL)) {
        return false;
    }

    ctx->slave_addr = slave_addr;
    ctx->holding_regs = holding_regs;
    ctx->num_holding_regs = num_holding_regs;
    ctx->input_regs = input_regs;
    ctx->num_input_regs = num_input_regs;
    ctx->write_validate = NULL;
    ctx->write_check_ex = NULL;
    ctx->rs485_dir_cb = NULL;
    ctx->uart_tx_cb = NULL;
    ctx->lock_cb = NULL;
    ctx->unlock_cb = NULL;
    ctx->user_ctx = NULL;
    ctx->use_async_hal_tx = false;
    return true;
}

void modbus_rtu_rx_init(modbus_rtu_rx_t *rx, uint32_t baudrate)
{
    if (rx == NULL) {
        return;
    }
    (void)memset(rx, 0, sizeof(*rx));
    modbus_rtu_calc_timings_us(baudrate, &rx->t15_us, &rx->t35_us);
    rx->state = MB_RX_IDLE;
}

void modbus_rtu_rx_reset(modbus_rtu_rx_t *rx)
{
    if (rx == NULL) {
        return;
    }
    rx->len = 0U;
    rx->state = MB_RX_IDLE;
}

void modbus_rtu_rx_feed_byte(modbus_rtu_rx_t *rx, uint8_t byte, uint32_t timestamp_us)
{
    if (rx == NULL) {
        return;
    }

    uint32_t dt_us = timestamp_us - rx->last_byte_us;

    switch (rx->state) {
    case MB_RX_IDLE:
        rx->len = 0U;
        rx->buf[rx->len++] = byte;
        rx->last_byte_us = timestamp_us;
        rx->state = MB_RX_RECEIVING;
        break;

    case MB_RX_RECEIVING:
        if (dt_us >= rx->t35_us) {
            /* Prior frame ended silently and a new frame just started. */
            rx->len = 0U;
            rx->buf[rx->len++] = byte;
            rx->last_byte_us = timestamp_us;
        } else if (dt_us > rx->t15_us) {
            /* Inter-character gap violated T1.5 -> discard frame until T3.5 idle. */
            rx->diag.t15_errors++;
            rx->len = 0U;
            rx->last_byte_us = timestamp_us;
            rx->state = MB_RX_ERR_WAIT_T35;
        } else if (rx->len >= MODBUS_RTU_MAX_FRAME_LEN) {
            rx->diag.overflow_errors++;
            rx->len = 0U;
            rx->last_byte_us = timestamp_us;
            rx->state = MB_RX_ERR_WAIT_T35;
        } else {
            rx->buf[rx->len++] = byte;
            rx->last_byte_us = timestamp_us;
        }
        break;

    case MB_RX_ERR_WAIT_T35:
        if (dt_us >= rx->t35_us) {
            rx->len = 0U;
            rx->buf[rx->len++] = byte;
            rx->last_byte_us = timestamp_us;
            rx->state = MB_RX_RECEIVING;
        } else {
            rx->last_byte_us = timestamp_us;
        }
        break;

    case MB_RX_FRAME_READY:
    default:
        /* Drop incoming byte if caller has not consumed previous frame yet. */
        rx->diag.overflow_errors++;
        break;
    }
}

bool modbus_rtu_rx_poll_timeout(modbus_rtu_rx_t *rx, uint32_t now_us)
{
    if (rx == NULL) {
        return false;
    }

    uint32_t idle_us = now_us - rx->last_byte_us;

    if (rx->state == MB_RX_RECEIVING) {
        if (idle_us >= rx->t35_us) {
            rx->state = MB_RX_FRAME_READY;
            return true;
        }
    } else if (rx->state == MB_RX_ERR_WAIT_T35) {
        if (idle_us >= rx->t35_us) {
            rx->len = 0U;
            rx->state = MB_RX_IDLE;
        }
    }

    return (rx->state == MB_RX_FRAME_READY);
}

bool modbus_rtu_poll_ring(modbus_rtu_ctx_t *ctx,
                          modbus_rtu_rx_t *rx,
                          ring_buffer_t *rx_rb,
                          uint32_t now_us,
                          modbus_status_t *last_status)
{
    if ((ctx == NULL) || (rx == NULL) || (rx_rb == NULL)) {
        return false;
    }

    uint8_t byte = 0U;
    while ((rx->state != MB_RX_FRAME_READY) && rb_pop(rx_rb, &byte)) {
        modbus_rtu_rx_feed_byte(rx, byte, now_us);
    }

    if (!modbus_rtu_rx_poll_timeout(rx, now_us)) {
        return false;
    }

    modbus_status_t st = modbus_rtu_handle_and_reply(ctx, rx->buf, rx->len);
    if (last_status != NULL) {
        *last_status = st;
    }

    bool valid_for_us = false;
    if (st == MODBUS_STATUS_OK) {
        if (rx->buf[0] == MODBUS_RTU_BROADCAST_ADDR) {
            rx->diag.broadcast_ok++;
        } else {
            rx->diag.frames_ok++;
            rx->diag.tx_frames++;
        }
        valid_for_us = true;
    } else if (st == MODBUS_STATUS_EXCEPTION) {
        if (rx->buf[0] != MODBUS_RTU_BROADCAST_ADDR) {
            rx->diag.exceptions_sent++;
            rx->diag.tx_frames++;
        }
    } else if (st == MODBUS_STATUS_ERR_CRC) {
        rx->diag.crc_errors++;
    }

    modbus_rtu_rx_reset(rx);
    return valid_for_us;
}

static modbus_status_t handle_read_regs(const modbus_rtu_ctx_t *ctx,
                                        uint8_t fc,
                                        const uint16_t *regs,
                                        size_t num_regs,
                                        const uint8_t *req,
                                        size_t req_len,
                                        uint8_t *resp,
                                        size_t resp_max_len,
                                        size_t *resp_len)
{
    if (req_len != 8U) {
        return build_exception(ctx->slave_addr, fc,
                               MODBUS_EX_ILLEGAL_DATA_VALUE,
                               false, resp, resp_max_len, resp_len);
    }

    uint16_t start_addr = read_u16_be(&req[2]);
    uint16_t qty = read_u16_be(&req[4]);

    if ((qty == 0U) || (qty > MODBUS_RTU_MAX_READ_REGS)) {
        return build_exception(ctx->slave_addr, fc,
                               MODBUS_EX_ILLEGAL_DATA_VALUE,
                               false, resp, resp_max_len, resp_len);
    }

    if (((size_t)start_addr >= num_regs) ||
        ((size_t)qty > (num_regs - (size_t)start_addr))) {
        return build_exception(ctx->slave_addr, fc,
                               MODBUS_EX_ILLEGAL_DATA_ADDRESS,
                               false, resp, resp_max_len, resp_len);
    }

    size_t byte_count = (size_t)qty * 2U;
    size_t total_len = 3U + byte_count + 2U;
    if (resp_max_len < total_len) {
        *resp_len = 0U;
        return MODBUS_STATUS_ERR_ARG;
    }

    resp[0] = ctx->slave_addr;
    resp[1] = fc;
    resp[2] = (uint8_t)byte_count;

    uint32_t lock_state = ctx_lock(ctx);
    for (uint16_t i = 0U; i < qty; i++) {
        write_u16_be(&resp[3U + ((size_t)i * 2U)],
                     regs[(size_t)start_addr + (size_t)i]);
    }
    ctx_unlock(ctx, lock_state);

    append_crc(resp, 3U + byte_count);
    *resp_len = total_len;
    return MODBUS_STATUS_OK;
}

static modbus_status_t handle_write_single(modbus_rtu_ctx_t *ctx,
                                           bool is_broadcast,
                                           const uint8_t *req,
                                           size_t req_len,
                                           uint8_t *resp,
                                           size_t resp_max_len,
                                           size_t *resp_len)
{
    if (req_len != 8U) {
        return build_exception(ctx->slave_addr,
                               (uint8_t)MODBUS_FC_WRITE_SINGLE_REG,
                               MODBUS_EX_ILLEGAL_DATA_VALUE,
                               is_broadcast, resp, resp_max_len, resp_len);
    }

    uint16_t reg_addr = read_u16_be(&req[2]);
    uint16_t value = read_u16_be(&req[4]);

    if ((size_t)reg_addr >= ctx->num_holding_regs) {
        return build_exception(ctx->slave_addr,
                               (uint8_t)MODBUS_FC_WRITE_SINGLE_REG,
                               MODBUS_EX_ILLEGAL_DATA_ADDRESS,
                               is_broadcast, resp, resp_max_len, resp_len);
    }

    modbus_exception_t ex = validate_write(ctx, reg_addr, value);
    if (ex != MODBUS_EX_NONE) {
        return build_exception(ctx->slave_addr,
                               (uint8_t)MODBUS_FC_WRITE_SINGLE_REG,
                               ex, is_broadcast, resp, resp_max_len, resp_len);
    }

    if (!is_broadcast && (resp_max_len < 8U)) {
        *resp_len = 0U;
        return MODBUS_STATUS_ERR_ARG;
    }

    uint32_t lock_state = ctx_lock(ctx);
    ctx->holding_regs[reg_addr] = value;
    ctx_unlock(ctx, lock_state);

    if (is_broadcast) {
        *resp_len = 0U;
        return MODBUS_STATUS_OK;
    }

    resp[0] = ctx->slave_addr;
    resp[1] = (uint8_t)MODBUS_FC_WRITE_SINGLE_REG;
    write_u16_be(&resp[2], reg_addr);
    write_u16_be(&resp[4], value);
    append_crc(resp, 6U);
    *resp_len = 8U;
    return MODBUS_STATUS_OK;
}

static modbus_status_t handle_write_multi(modbus_rtu_ctx_t *ctx,
                                          bool is_broadcast,
                                          const uint8_t *req,
                                          size_t req_len,
                                          uint8_t *resp,
                                          size_t resp_max_len,
                                          size_t *resp_len)
{
    if (req_len < 11U) {
        return build_exception(ctx->slave_addr,
                               (uint8_t)MODBUS_FC_WRITE_MULTI_REGS,
                               MODBUS_EX_ILLEGAL_DATA_VALUE,
                               is_broadcast, resp, resp_max_len, resp_len);
    }

    uint16_t start_addr = read_u16_be(&req[2]);
    uint16_t qty = read_u16_be(&req[4]);
    uint8_t byte_count = req[6];

    if ((qty == 0U) || (qty > MODBUS_RTU_MAX_WRITE_MULTI_REG) ||
        ((size_t)byte_count != ((size_t)qty * 2U)) ||
        (req_len != (9U + (size_t)byte_count))) {
        return build_exception(ctx->slave_addr,
                               (uint8_t)MODBUS_FC_WRITE_MULTI_REGS,
                               MODBUS_EX_ILLEGAL_DATA_VALUE,
                               is_broadcast, resp, resp_max_len, resp_len);
    }

    if (((size_t)start_addr >= ctx->num_holding_regs) ||
        ((size_t)qty > (ctx->num_holding_regs - (size_t)start_addr))) {
        return build_exception(ctx->slave_addr,
                               (uint8_t)MODBUS_FC_WRITE_MULTI_REGS,
                               MODBUS_EX_ILLEGAL_DATA_ADDRESS,
                               is_broadcast, resp, resp_max_len, resp_len);
    }

    /* Pass 1: validate every register before committing any write (atomic). */
    for (uint16_t i = 0U; i < qty; i++) {
        uint16_t val = read_u16_be(&req[7U + ((size_t)i * 2U)]);
        modbus_exception_t ex = validate_write(ctx, (uint16_t)(start_addr + i), val);
        if (ex != MODBUS_EX_NONE) {
            return build_exception(ctx->slave_addr,
                                   (uint8_t)MODBUS_FC_WRITE_MULTI_REGS,
                                   ex, is_broadcast, resp, resp_max_len, resp_len);
        }
    }

    if (!is_broadcast && (resp_max_len < 8U)) {
        *resp_len = 0U;
        return MODBUS_STATUS_ERR_ARG;
    }

    /* Pass 2: atomic write commit inside critical section. */
    uint32_t lock_state = ctx_lock(ctx);
    for (uint16_t i = 0U; i < qty; i++) {
        uint16_t val = read_u16_be(&req[7U + ((size_t)i * 2U)]);
        ctx->holding_regs[(size_t)start_addr + (size_t)i] = val;
    }
    ctx_unlock(ctx, lock_state);

    if (is_broadcast) {
        *resp_len = 0U;
        return MODBUS_STATUS_OK;
    }

    resp[0] = ctx->slave_addr;
    resp[1] = (uint8_t)MODBUS_FC_WRITE_MULTI_REGS;
    write_u16_be(&resp[2], start_addr);
    write_u16_be(&resp[4], qty);
    append_crc(resp, 6U);
    *resp_len = 8U;
    return MODBUS_STATUS_OK;
}

modbus_status_t modbus_rtu_process_frame(modbus_rtu_ctx_t *ctx,
                                         const uint8_t *req,
                                         size_t req_len,
                                         uint8_t *resp,
                                         size_t resp_max_len,
                                         size_t *resp_len)
{
    if ((ctx == NULL) || (req == NULL) || (resp == NULL) || (resp_len == NULL)) {
        if (resp_len != NULL) {
            *resp_len = 0U;
        }
        return MODBUS_STATUS_ERR_ARG;
    }

    *resp_len = 0U;

    if ((req_len < MODBUS_RTU_MIN_FRAME_LEN) ||
        (req_len > MODBUS_RTU_MAX_FRAME_LEN)) {
        return MODBUS_STATUS_ERR_LENGTH;
    }

    if (!modbus_validate_crc(req, req_len)) {
        return MODBUS_STATUS_ERR_CRC;
    }

    bool is_broadcast = (req[0] == MODBUS_RTU_BROADCAST_ADDR);
    if (!is_broadcast && (req[0] != ctx->slave_addr)) {
        return MODBUS_STATUS_IGNORED_ADDR;
    }

    uint8_t fc = req[1];
    switch (fc) {
    case MODBUS_FC_READ_HOLDING_REGS:
        if (is_broadcast) {
            return MODBUS_STATUS_IGNORED_ADDR;
        }
        return handle_read_regs(ctx, fc,
                                ctx->holding_regs, ctx->num_holding_regs,
                                req, req_len, resp, resp_max_len, resp_len);

    case MODBUS_FC_READ_INPUT_REGS:
        if (is_broadcast) {
            return MODBUS_STATUS_IGNORED_ADDR;
        }
        return handle_read_regs(ctx, fc,
                                ctx->input_regs, ctx->num_input_regs,
                                req, req_len, resp, resp_max_len, resp_len);

    case MODBUS_FC_WRITE_SINGLE_REG:
        return handle_write_single(ctx, is_broadcast, req, req_len,
                                   resp, resp_max_len, resp_len);

    case MODBUS_FC_WRITE_MULTI_REGS:
        return handle_write_multi(ctx, is_broadcast, req, req_len,
                                  resp, resp_max_len, resp_len);

    default:
        return build_exception(ctx->slave_addr, fc,
                               MODBUS_EX_ILLEGAL_FUNCTION,
                               is_broadcast, resp, resp_max_len, resp_len);
    }
}

modbus_status_t modbus_rtu_handle_and_reply(modbus_rtu_ctx_t *ctx,
                                            const uint8_t *req,
                                            size_t req_len)
{
    uint8_t resp[MODBUS_RTU_MAX_FRAME_LEN];
    size_t resp_len = 0U;

    modbus_status_t status = modbus_rtu_process_frame(ctx, req, req_len,
                                                      resp, sizeof(resp),
                                                      &resp_len);

    if (((status == MODBUS_STATUS_OK) || (status == MODBUS_STATUS_EXCEPTION)) &&
        (resp_len > 0U)) {
        if (ctx->use_async_hal_tx && (ctx->uart_tx_cb == NULL)) {
            /* Non-blocking TX: hal_uart_tx_async asserts DE/RE and clears it in TC ISR. */
            (void)hal_uart_tx_async(resp, resp_len);
        } else {
            if (ctx->rs485_dir_cb != NULL) {
                ctx->rs485_dir_cb(true, ctx->user_ctx);
            } else {
                hal_rs485_set_dir(true);
            }

            if (ctx->uart_tx_cb != NULL) {
                (void)ctx->uart_tx_cb(resp, resp_len, ctx->user_ctx);
            } else {
                (void)hal_uart_tx(resp, resp_len);
            }

            if (ctx->rs485_dir_cb != NULL) {
                ctx->rs485_dir_cb(false, ctx->user_ctx);
            } else {
                hal_rs485_set_dir(false);
            }
        }
    }

    return status;
}
