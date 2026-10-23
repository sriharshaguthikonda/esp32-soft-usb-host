#pragma once
// Time trace for profiling: ring buffer of events (us, code, argument).
// "trace on" records until the buffer is full, "trace dump" prints it to the console.
#include <stdint.h>
#include <stdbool.h>

enum {
    TR_PASS = 1,     // worker task pass started
    TR_STEP_B,       // URB step: arg = ep | dir << 4
    TR_STEP_E,       // step done: arg = 1 if the URB completed
    TR_LOCKED,       // bus acquired
    TR_UNLOCK,       // bus released, priority is being lowered
    TR_RESUMED,      // task got the CPU back after lowering its priority
    TR_IN_P1,        // IN pass 1 done: arg = PID
    TR_IN_ACK,       // pass 2 with ACK done
    TR_IN_DEC,       // data decoded
    TR_OUT,          // OUT/SETUP transaction done: arg = response PID
    TR_SOF,          // SOF sent: arg = 1 from the SOF task, 0 from a transaction
    TR_YIELD,        // taskYIELD
    TR_DELAY,        // vTaskDelay(1)
    TR_WAKE,         // after yield/delay
    TR_SUBMIT,       // SUBMIT received: arg = ep | dir << 4
    TR_RET,          // sending a batch of RETs: arg = bytes
    TR_RET_DONE,     // batch sent
};

extern volatile bool g_trace_on;
void trace_ev_slow(uint8_t code, uint16_t arg);
static inline void trace_ev(uint8_t code, uint16_t arg)
{
    if (g_trace_on) {
        trace_ev_slow(code, arg);
    }
}
void trace_init(void);
