#ifndef G9_PERF_H
#define G9_PERF_H
#include <stdint.h>
typedef struct {
    uint32_t last_cycles,max_cycles,overruns,phase_max_cycles[8],interval_max_cycles;
    uint16_t stack_free_bytes,stack_size_bytes,stack_flags; /* bit0 scanned, bit1 bottom touched */
} Perf_t;
extern volatile Perf_t Perf;
extern volatile uint32_t FlightMillis;
void Perf_Init(void);
uint32_t Perf_Begin(void);
void Perf_End(uint32_t start,uint8_t phase);
/* Foreground only: at most 32 pattern words per call. Never paints a live stack. */
void Perf_StackPoll(void);
void Perf_DelayUs(uint32_t us);
void Perf_DelayCycles(uint32_t cycles);
#endif
