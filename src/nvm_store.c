#include "nvm_store.h"
#include "hal_stm32_port.h"

#include <stddef.h>
#include <string.h>

typedef struct {
    uint32_t      magic;
    uint16_t      version;
    uint16_t      reserved;
    uint32_t      seq_num;
    nvm_payload_t payload;
    uint32_t      crc32;
    uint32_t      commit_marker;
} nvm_record_t;

_Static_assert(sizeof(nvm_record_t) <= HAL_NVM_BANK_SIZE,
               "nvm_record_t exceeds Flash bank capacity");

uint32_t nvm_crc32(const void *data, size_t len)
{
    if (data == NULL) {
        return 0U;
    }
    const uint8_t *bytes = (const uint8_t *)data;
    uint32_t crc = 0xFFFFFFFFU;
    for (size_t i = 0U; i < len; i++) {
        crc ^= (uint32_t)bytes[i];
        for (uint8_t b = 0U; b < 8U; b++) {
            uint32_t mask = (uint32_t)(-(int32_t)(crc & 1U));
            crc = (crc >> 1) ^ (0xEDB88320U & mask);
        }
    }
    return ~crc;
}

uint32_t nvm_baud_from_code(uint8_t baud_code)
{
    switch (baud_code) {
    case 0U:  return 9600U;
    case 1U:  return 19200U;
    case 2U:  return 38400U;
    case 3U:  return 57600U;
    case 4U:  return 115200U;
    default:  return 19200U;
    }
}

void nvm_payload_set_defaults(nvm_payload_t *payload)
{
    if (payload == NULL) {
        return;
    }
    (void)memset(payload, 0, sizeof(*payload));

    payload->slave_addr = 1U;
    payload->baud_code  = 1U; /* 19200 bps */

    payload->pid.kp = 3.5f;
    payload->pid.ki = 0.8f;
    payload->pid.kd = 0.08f;
    payload->pid.dt_s = 0.01f;
    payload->pid.out_min = -1000.0f;
    payload->pid.out_max = 1000.0f;
    payload->pid.integral_min = -400.0f;
    payload->pid.integral_max = 400.0f;
    payload->pid.deadband = 4.0f;
    payload->pid.d_filter_alpha = 0.35f;
    payload->pid.min_effective_drive = 140.0f;
    payload->pid.max_slew_per_step = 150.0f;

    payload->cal.min_mv = 300U;
    payload->cal.max_mv = 3000U;
    payload->cal.valid = false;
    payload->cal.inverted = false;

    payload->rated_current_ma = 1500U;
    payload->hard_current_ma  = 4500U;
    payload->comm_timeout_ms  = 2000U;
    payload->travel_timeout_ms = 4000U;
    payload->cycle_count = 0U;
}

static bool record_is_valid(const nvm_record_t *rec)
{
    if ((rec->magic != NVM_MAGIC) ||
        (rec->version != NVM_VERSION) ||
        (rec->seq_num == 0U) ||
        (rec->commit_marker != NVM_COMMIT_MARK)) {
        return false;
    }

    uint32_t expected_crc = nvm_crc32(rec, offsetof(nvm_record_t, crc32));
    if (rec->crc32 != expected_crc) {
        return false;
    }

    if ((rec->payload.slave_addr < 1U) || (rec->payload.slave_addr > 247U) ||
        (rec->payload.baud_code > 4U) ||
        !pid_config_is_valid(&rec->payload.pid) ||
        (rec->payload.rated_current_ma == 0U) ||
        (rec->payload.hard_current_ma < rec->payload.rated_current_ma)) {
        return false;
    }

    return true;
}

static bool bank_is_erased(uint8_t bank)
{
    uint32_t head[4];
    if (!hal_flash_read(bank, 0U, head, sizeof(head))) {
        return false;
    }
    return (head[0] == 0xFFFFFFFFU) && (head[1] == 0xFFFFFFFFU) &&
           (head[2] == 0xFFFFFFFFU) && (head[3] == 0xFFFFFFFFU);
}

nvm_load_status_t nvm_load(nvm_store_t *store, nvm_payload_t *payload)
{
    if ((store == NULL) || (payload == NULL)) {
        return NVM_LOAD_DEFAULTS;
    }

    nvm_record_t rec0;
    nvm_record_t rec1;
    bool ok0 = hal_flash_read(0U, 0U, &rec0, sizeof(rec0)) && record_is_valid(&rec0);
    bool ok1 = hal_flash_read(1U, 0U, &rec1, sizeof(rec1)) && record_is_valid(&rec1);

    if (ok0 && ok1) {
        if ((int32_t)(rec1.seq_num - rec0.seq_num) > 0) {
            store->active_bank = 1U;
            store->seq_num = rec1.seq_num;
            *payload = rec1.payload;
        } else {
            store->active_bank = 0U;
            store->seq_num = rec0.seq_num;
            *payload = rec0.payload;
        }
        store->has_valid_bank = true;
        return NVM_LOAD_OK;
    }

    if (ok0 || ok1) {
        uint8_t valid_bank = ok0 ? 0U : 1U;
        uint8_t other_bank = ok0 ? 1U : 0U;
        const nvm_record_t *valid_rec = ok0 ? &rec0 : &rec1;

        store->active_bank = valid_bank;
        store->seq_num = valid_rec->seq_num;
        store->has_valid_bank = true;
        *payload = valid_rec->payload;

        /* If the other bank is not clean/erased, it was torn during an interrupted write. */
        return bank_is_erased(other_bank) ? NVM_LOAD_OK : NVM_LOAD_RECOVERED_ONE_BANK;
    }

    store->active_bank = 0U;
    store->seq_num = 0U;
    store->has_valid_bank = false;
    nvm_payload_set_defaults(payload);
    return NVM_LOAD_DEFAULTS;
}

bool nvm_save(nvm_store_t *store, const nvm_payload_t *payload)
{
    if ((store == NULL) || (payload == NULL)) {
        return false;
    }

    uint8_t target_bank = store->has_valid_bank ? (uint8_t)(store->active_bank ^ 1U) : 0U;
    uint32_t next_seq = store->seq_num + 1U;
    if (next_seq == 0U) {
        next_seq = 1U;
    }

    nvm_record_t rec;
    (void)memset(&rec, 0, sizeof(rec));
    rec.magic = NVM_MAGIC;
    rec.version = NVM_VERSION;
    rec.reserved = 0U;
    rec.seq_num = next_seq;
    rec.payload = *payload;
    rec.crc32 = nvm_crc32(&rec, offsetof(nvm_record_t, crc32));
    rec.commit_marker = NVM_COMMIT_MARK;

    if (!hal_flash_erase_bank(target_bank)) {
        return false;
    }

    /* Program record body first, then commit marker last for torn-write safety. */
    size_t body_len = offsetof(nvm_record_t, commit_marker);
    if (!hal_flash_program(target_bank, 0U, &rec, body_len)) {
        return false;
    }
    if (!hal_flash_program(target_bank,
                           (uint32_t)offsetof(nvm_record_t, commit_marker),
                           &rec.commit_marker,
                           sizeof(rec.commit_marker))) {
        return false;
    }

    nvm_record_t verify;
    if (!hal_flash_read(target_bank, 0U, &verify, sizeof(verify))) {
        return false;
    }
    if (!record_is_valid(&verify) || (memcmp(&rec, &verify, sizeof(rec)) != 0)) {
        return false;
    }

    store->active_bank = target_bank;
    store->seq_num = next_seq;
    store->has_valid_bank = true;
    return true;
}

void nvm_blackbox_push(nvm_payload_t *payload, const nvm_blackbox_entry_t *entry)
{
    if ((payload == NULL) || (entry == NULL)) {
        return;
    }
    uint8_t idx = (uint8_t)(payload->blackbox_head % NVM_BLACKBOX_CAP);
    payload->blackbox[idx] = *entry;
    payload->blackbox_head = (uint8_t)((idx + 1U) % NVM_BLACKBOX_CAP);
    if (payload->blackbox_count < NVM_BLACKBOX_CAP) {
        payload->blackbox_count++;
    }
}

void nvm_blackbox_clear(nvm_payload_t *payload)
{
    if (payload == NULL) {
        return;
    }
    (void)memset(payload->blackbox, 0, sizeof(payload->blackbox));
    payload->blackbox_head = 0U;
    payload->blackbox_count = 0U;
}
