#include "nvm_store.h"
#include "hal_stm32_port.h"

#include <stddef.h>
#include <string.h>

#define NVM_FLASH_LINE_SIZE 16U

typedef struct {
    uint32_t      magic;
    uint16_t      version;
    uint16_t      reserved;
    uint32_t      seq_num;
    nvm_payload_t payload;
    uint32_t      crc32;
    /* Dedicated 16-byte aligned commit line with commit_marker as the very
       last 4 bytes of nvm_record_t so neither 64/128-bit ECC lines nor
       sub-line power cuts can commit an incomplete write. */
    _Alignas(NVM_FLASH_LINE_SIZE) uint32_t commit_pad[3];
    uint32_t      commit_marker;
} nvm_record_t;

_Static_assert(sizeof(nvm_record_t) <= HAL_NVM_BANK_SIZE,
               "nvm_record_t exceeds Flash bank capacity");
_Static_assert((offsetof(nvm_record_t, commit_pad) % NVM_FLASH_LINE_SIZE) == 0U,
               "commit line must align to 16-byte Flash line");
_Static_assert((offsetof(nvm_record_t, commit_marker) + sizeof(uint32_t)) == sizeof(nvm_record_t),
               "commit_marker must be the final 4 bytes of nvm_record_t");
_Static_assert((sizeof(nvm_record_t) % NVM_FLASH_LINE_SIZE) == 0U,
               "nvm_record_t must be a multiple of 16 bytes");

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
    payload->hard_current_ma  = 6500U;
    payload->comm_timeout_ms  = 2000U;
    payload->travel_timeout_ms = 2500U;
    payload->cycle_count = 0U;
}

static bool payload_is_valid(const nvm_payload_t *p)
{
    if (p == NULL) {
        return false;
    }
    if ((p->slave_addr < 1U) || (p->slave_addr > 247U) ||
        (p->baud_code > 4U) ||
        !pid_config_is_valid(&p->pid) ||
        (p->rated_current_ma == 0U) ||
        (p->hard_current_ma < p->rated_current_ma) ||
        (p->blackbox_head >= NVM_BLACKBOX_CAP) ||
        (p->blackbox_count > NVM_BLACKBOX_CAP) ||
        (p->cal.valid && (p->cal.min_mv == p->cal.max_mv))) {
        return false;
    }
    return true;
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

    return payload_is_valid(&rec->payload);
}

static bool seq_is_newer(uint32_t cand, uint32_t curr)
{
    uint32_t diff = cand - curr;
    return (diff != 0U) && (diff < 0x80000000U);
}

static bool bank_is_erased(uint8_t bank)
{
    uint8_t buf[64];
    size_t offset = 0U;
    while (offset < HAL_NVM_BANK_SIZE) {
        size_t chunk = HAL_NVM_BANK_SIZE - offset;
        if (chunk > sizeof(buf)) {
            chunk = sizeof(buf);
        }
        if (!hal_flash_read(bank, (uint32_t)offset, buf, chunk)) {
            return false;
        }
        for (size_t i = 0U; i < chunk; i++) {
            if (buf[i] != 0xFFU) {
                return false;
            }
        }
        offset += chunk;
    }
    return true;
}

static bool flash_matches_record(uint8_t bank, const nvm_record_t *expected)
{
    const uint8_t *exp_bytes = (const uint8_t *)expected;
    uint8_t buf[64];
    size_t offset = 0U;

    while (offset < sizeof(*expected)) {
        size_t chunk = sizeof(*expected) - offset;
        if (chunk > sizeof(buf)) {
            chunk = sizeof(buf);
        }
        if (!hal_flash_read(bank, (uint32_t)offset, buf, chunk)) {
            return false;
        }
        if (memcmp(exp_bytes + offset, buf, chunk) != 0) {
            return false;
        }
        offset += chunk;
    }
    return true;
}

nvm_load_status_t nvm_load(nvm_store_t *store, nvm_payload_t *payload)
{
    if ((store == NULL) || (payload == NULL)) {
        return NVM_LOAD_DEFAULTS;
    }

    uint8_t bank_count = hal_flash_bank_count();
    store->active_bank = 0U;
    store->bank_count = bank_count;
    store->seq_num = 0U;
    store->has_valid_bank = false;

    if (bank_count == 0U) {
        nvm_payload_set_defaults(payload);
        return NVM_LOAD_DEFAULTS;
    }

    nvm_record_t rec;
    bool found_valid = false;
    uint8_t best_bank = 0U;
    uint32_t best_seq = 0U;
    bool any_torn = false;

    for (uint8_t b = 0U; b < bank_count; b++) {
        if (hal_flash_read(b, 0U, &rec, sizeof(rec)) && record_is_valid(&rec)) {
            if (!found_valid || seq_is_newer(rec.seq_num, best_seq)) {
                best_bank = b;
                best_seq = rec.seq_num;
                found_valid = true;
            }
        } else {
            if (!bank_is_erased(b)) {
                any_torn = true;
            }
        }
    }

    if (!found_valid) {
        nvm_payload_set_defaults(payload);
        return NVM_LOAD_DEFAULTS;
    }

    if (!hal_flash_read(best_bank, 0U, &rec, sizeof(rec)) || !record_is_valid(&rec)) {
        nvm_payload_set_defaults(payload);
        return NVM_LOAD_DEFAULTS;
    }

    store->active_bank = best_bank;
    store->seq_num = best_seq;
    store->has_valid_bank = true;
    *payload = rec.payload;

    return any_torn ? NVM_LOAD_RECOVERED_ONE_BANK : NVM_LOAD_OK;
}

bool nvm_save(nvm_store_t *store, const nvm_payload_t *payload)
{
    if ((store == NULL) || (payload == NULL) || !payload_is_valid(payload)) {
        return false;
    }

    uint8_t bank_count = hal_flash_bank_count();
    store->bank_count = bank_count;
    if (bank_count < 2U) {
        return false;
    }

    size_t align = hal_flash_prog_align();
    if ((align == 0U) || ((NVM_FLASH_LINE_SIZE % align) != 0U)) {
        return false;
    }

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

    bool have_active = store->has_valid_bank && (store->active_bank < bank_count);
    uint8_t start_bank = have_active
                             ? (uint8_t)(((uint16_t)store->active_bank + 1U) % bank_count)
                             : 0U;
    uint8_t max_attempts = have_active ? (uint8_t)(bank_count - 1U) : bank_count;
    uint8_t target_bank = start_bank;
    bool erased = false;

    for (uint8_t attempt = 0U; attempt < max_attempts; attempt++) {
        uint8_t cand = (uint8_t)(((uint16_t)start_bank + (uint16_t)attempt) % bank_count);
        if (have_active && (cand == store->active_bank)) {
            continue;
        }
        if (hal_flash_erase_bank(cand)) {
            target_bank = cand;
            erased = true;
            break;
        }
    }

    if (!erased) {
        return false;
    }

    /* Program record body first, then the dedicated 16-byte commit line last
       (with commit_marker as the final 4 bytes) for torn-write and ECC safety. */
    size_t body_len = offsetof(nvm_record_t, commit_pad);
    if (!hal_flash_program(target_bank, 0U, &rec, body_len)) {
        return false;
    }
    uint32_t commit_off = (uint32_t)offsetof(nvm_record_t, commit_pad);
    size_t commit_len = sizeof(nvm_record_t) - (size_t)commit_off;
    if (!hal_flash_program(target_bank, commit_off, &rec.commit_pad[0], commit_len)) {
        return false;
    }

    if (!flash_matches_record(target_bank, &rec)) {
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
