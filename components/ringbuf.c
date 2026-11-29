#include "ringbuf.h"

void RingBuf_Init(RingBuf *rb, uint8_t *storage, uint16_t size)
{
    rb->buf  = storage;
    rb->size = size;
    rb->head = 0U;
    rb->tail = 0U;
}

bool RingBuf_Push(RingBuf *rb, uint8_t byte)
{
    const uint16_t next = (uint16_t)((rb->head + 1U) % rb->size);

    if (next == rb->tail) {         /* 满了：丢新字节，保证已入队的帧还是完整的 */
        return false;
    }
    rb->buf[rb->head] = byte;
    rb->head = next;
    return true;
}

bool RingBuf_Pop(RingBuf *rb, uint8_t *byte)
{
    if (rb->tail == rb->head) {
        return false;
    }
    *byte = rb->buf[rb->tail];
    rb->tail = (uint16_t)((rb->tail + 1U) % rb->size);
    return true;
}
