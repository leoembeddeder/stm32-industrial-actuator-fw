#include "modbus_rtu.h"
#include "hal_stm32_port.h"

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

static modbus_status_t build_exception(uint8_t slave_addr,
                                       uint8_t fc,
                                       modbus_exception_t ex_code,
                                       uint8_t *resp,
                                       size_t resp_max_len,
                                       size_t *resp_len)
{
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
    ctx->rs485_dir_cb = NULL;
    ctx->uart_tx_cb = NULL;
    ctx->user_ctx = NULL;
    return true;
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
                               resp, resp_max_len, resp_len);
    }

    uint16_t start_addr = read_u16_be(&req[2]);
    uint16_t qty = read_u16_be(&req[4]);

    if ((qty == 0U) || (qty > MODBUS_RTU_MAX_READ_REGS)) {
        return build_exception(ctx->slave_addr, fc,
                               MODBUS_EX_ILLEGAL_DATA_VALUE,
                               resp, resp_max_len, resp_len);
    }

    if (((size_t)start_addr >= num_regs) ||
        ((size_t)qty > (num_regs - (size_t)start_addr))) {
        return build_exception(ctx->slave_addr, fc,
                               MODBUS_EX_ILLEGAL_DATA_ADDRESS,
                               resp, resp_max_len, resp_len);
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

    for (uint16_t i = 0U; i < qty; i++) {
        write_u16_be(&resp[3U + ((size_t)i * 2U)],
                     regs[(size_t)start_addr + (size_t)i]);
    }

    append_crc(resp, 3U + byte_count);
    *resp_len = total_len;
    return MODBUS_STATUS_OK;
}

static modbus_status_t handle_write_single(modbus_rtu_ctx_t *ctx,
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
                               resp, resp_max_len, resp_len);
    }

    uint16_t reg_addr = read_u16_be(&req[2]);
    uint16_t value = read_u16_be(&req[4]);

    if ((size_t)reg_addr >= ctx->num_holding_regs) {
        return build_exception(ctx->slave_addr,
                               (uint8_t)MODBUS_FC_WRITE_SINGLE_REG,
                               MODBUS_EX_ILLEGAL_DATA_ADDRESS,
                               resp, resp_max_len, resp_len);
    }

    if (ctx->write_validate != NULL) {
        if (!ctx->write_validate(reg_addr, value, ctx->user_ctx)) {
            return build_exception(ctx->slave_addr,
                                   (uint8_t)MODBUS_FC_WRITE_SINGLE_REG,
                                   MODBUS_EX_ILLEGAL_DATA_VALUE,
                                   resp, resp_max_len, resp_len);
        }
    }

    if (resp_max_len < 8U) {
        *resp_len = 0U;
        return MODBUS_STATUS_ERR_ARG;
    }

    ctx->holding_regs[reg_addr] = value;

    resp[0] = ctx->slave_addr;
    resp[1] = (uint8_t)MODBUS_FC_WRITE_SINGLE_REG;
    write_u16_be(&resp[2], reg_addr);
    write_u16_be(&resp[4], value);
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

    if (req[0] != ctx->slave_addr) {
        return MODBUS_STATUS_IGNORED_ADDR;
    }

    uint8_t fc = req[1];
    switch (fc) {
    case MODBUS_FC_READ_HOLDING_REGS:
        return handle_read_regs(ctx, fc,
                                ctx->holding_regs, ctx->num_holding_regs,
                                req, req_len, resp, resp_max_len, resp_len);

    case MODBUS_FC_READ_INPUT_REGS:
        return handle_read_regs(ctx, fc,
                                ctx->input_regs, ctx->num_input_regs,
                                req, req_len, resp, resp_max_len, resp_len);

    case MODBUS_FC_WRITE_SINGLE_REG:
        return handle_write_single(ctx, req, req_len,
                                   resp, resp_max_len, resp_len);

    default:
        return build_exception(ctx->slave_addr, fc,
                               MODBUS_EX_ILLEGAL_FUNCTION,
                               resp, resp_max_len, resp_len);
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

    return status;
}
