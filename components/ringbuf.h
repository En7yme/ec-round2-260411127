#ifndef RINGBUF_H
#define RINGBUF_H

#include <stdbool.h>
#include <stdint.h>

/* 单生产者/单消费者环形缓冲：中断里 Push，主循环里 Pop。
 * head/tail 用 volatile 保证编译器每次都真的去内存取值；
 * Cortex-M4 上 16 位对齐变量的读写在单核下是原子的，所以不需要关中断。 */
typedef struct {
    uint8_t *buf;
    uint16_t size;
    volatile uint16_t head;   /* 写指针（中断侧） */
    volatile uint16_t tail;   /* 读指针（主循环侧） */
} RingBuf;

void RingBuf_Init(RingBuf *rb, uint8_t *storage, uint16_t size);
bool RingBuf_Push(RingBuf *rb, uint8_t byte);   /* 满了返回 false 并丢弃新字节 */
bool RingBuf_Pop(RingBuf *rb, uint8_t *byte);   /* 空返回 false */

#endif /* RINGBUF_H */
