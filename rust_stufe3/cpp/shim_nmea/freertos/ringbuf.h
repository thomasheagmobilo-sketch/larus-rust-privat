#pragma once
#include <stdint.h>
#include <stddef.h>
typedef void *RingbufHandle_t;
typedef struct { int d; } StaticRingbuffer_t;
typedef uint8_t StackType_t;
typedef struct { int d; } StaticTask_t;
typedef int BaseType_t;
typedef void *TaskHandle_t;
typedef void (*TaskFunction_t) (void *);
#define RINGBUF_TYPE_BYTEBUF 2
#define portMAX_DELAY 0xffffffffu
#define pdTRUE 1
RingbufHandle_t xRingbufferCreateStatic (size_t size, int type, uint8_t *storage, StaticRingbuffer_t *s);
BaseType_t xRingbufferSend (RingbufHandle_t h, const void *data, size_t len, uint32_t wait);
void *xRingbufferReceiveUpTo (RingbufHandle_t h, size_t *len, uint32_t wait, size_t maxlen);
void vRingbufferReturnItem (RingbufHandle_t h, void *item);
TaskHandle_t xTaskCreateStatic (TaskFunction_t fn, const char *name, uint32_t stack, void *arg, unsigned prio, StackType_t *sb, StaticTask_t *tcb);
