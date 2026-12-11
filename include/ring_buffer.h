#ifndef RING_BUFFER_H
#define RING_BUFFER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Lock-free single-producer / single-consumer (SPSC) byte ring buffer.
 *
 * Designed for ISR-to-main-loop (RX) and main-loop-to-ISR (TX) UART transfers
 * without dynamic memory allocation. `head` is updated exclusively by the
 * producer; `tail` is updated exclusively by the consumer.
 */
typedef struct {
    uint8_t        *buffer;
    size_t          capacity;
    volatile size_t head;
    volatile size_t tail;
} ring_buffer_t;

/**
 * @brief Initialize ring buffer over caller-provided static storage.
 *
 * @param rb       Pointer to ring buffer instance.
 * @param storage  Backing byte array.
 * @param capacity Size of backing array in bytes (must be >= 1 and <= SIZE_MAX/2).
 * @return true on valid initialization, false otherwise.
 */
bool rb_init(ring_buffer_t *rb, uint8_t *storage, size_t capacity);

/**
 * @brief Push one byte into the ring buffer (producer side).
 *
 * @param rb   Pointer to ring buffer instance.
 * @param byte Byte to enqueue.
 * @return true if enqueued, false if buffer is full or invalid.
 */
bool rb_push(ring_buffer_t *rb, uint8_t byte);

/**
 * @brief Pop one byte from the ring buffer (consumer side).
 *
 * @param rb   Pointer to ring buffer instance.
 * @param byte Destination for dequeued byte.
 * @return true if dequeued, false if buffer is empty or invalid.
 */
bool rb_pop(ring_buffer_t *rb, uint8_t *byte);

/**
 * @brief Return number of bytes currently available to read.
 */
size_t rb_available(const ring_buffer_t *rb);

/**
 * @brief Return remaining free capacity in bytes.
 */
size_t rb_free_space(const ring_buffer_t *rb);

/**
 * @brief Reset buffer indices to empty (call only when producer/consumer idle).
 */
void rb_clear(ring_buffer_t *rb);

#ifdef __cplusplus
}
#endif

#endif /* RING_BUFFER_H */
