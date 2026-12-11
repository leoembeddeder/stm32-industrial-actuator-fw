#include "ring_buffer.h"

bool rb_init(ring_buffer_t *rb, uint8_t *storage, size_t capacity)
{
    if ((rb == NULL) || (storage == NULL) ||
        (capacity == 0U) || (capacity > (SIZE_MAX / 2U))) {
        return false;
    }

    rb->buffer = storage;
    rb->capacity = capacity;
    rb->head = 0U;
    rb->tail = 0U;
    return true;
}

bool rb_push(ring_buffer_t *rb, uint8_t byte)
{
    if ((rb == NULL) || (rb->buffer == NULL) || (rb->capacity == 0U)) {
        return false;
    }

    if (rb_free_space(rb) == 0U) {
        return false;
    }

    size_t h = rb->head;
    size_t idx = (h >= rb->capacity) ? (h - rb->capacity) : h;
    rb->buffer[idx] = byte;

    size_t next_h = h + 1U;
    if (next_h >= (2U * rb->capacity)) {
        next_h = 0U;
    }
    rb->head = next_h;
    return true;
}

bool rb_pop(ring_buffer_t *rb, uint8_t *byte)
{
    if ((rb == NULL) || (rb->buffer == NULL) ||
        (byte == NULL) || (rb->capacity == 0U)) {
        return false;
    }

    if (rb_available(rb) == 0U) {
        return false;
    }

    size_t t = rb->tail;
    size_t idx = (t >= rb->capacity) ? (t - rb->capacity) : t;
    *byte = rb->buffer[idx];

    size_t next_t = t + 1U;
    if (next_t >= (2U * rb->capacity)) {
        next_t = 0U;
    }
    rb->tail = next_t;
    return true;
}

size_t rb_available(const ring_buffer_t *rb)
{
    if ((rb == NULL) || (rb->capacity == 0U)) {
        return 0U;
    }

    size_t h = rb->head;
    size_t t = rb->tail;
    if (h >= t) {
        return h - t;
    }
    return ((2U * rb->capacity) - t) + h;
}

size_t rb_free_space(const ring_buffer_t *rb)
{
    if ((rb == NULL) || (rb->capacity == 0U)) {
        return 0U;
    }

    size_t used = rb_available(rb);
    if (used >= rb->capacity) {
        return 0U;
    }
    return rb->capacity - used;
}

void rb_clear(ring_buffer_t *rb)
{
    if (rb == NULL) {
        return;
    }
    rb->head = 0U;
    rb->tail = 0U;
}
