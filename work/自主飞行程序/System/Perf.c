#include "Perf.h"
#include <string.h>
#ifdef G9_PERF_HOST
extern volatile uint32_t PerfTestCycle,PerfTestTrace,PerfTestControl,PerfTestStack[768];
#define CYCLE_COUNTER PerfTestCycle
#define TRACE_CONTROL PerfTestTrace
#define DWT_CONTROL PerfTestControl
#define STACK_BASE PerfTestStack
#define STACK_BYTES sizeof(PerfTestStack)
#define __NOP() ((void)0)
#else
#include "stm32f10x.h"
#define CYCLE_COUNTER (*(volatile uint32_t *)0xE0001004UL)
#define TRACE_CONTROL (*(volatile uint32_t *)0xE000EDFCUL)
#define DWT_CONTROL (*(volatile uint32_t *)0xE0001000UL)
extern uint32_t __stack_base, __initial_sp;
#define STACK_BASE ((volatile uint32_t *)&__stack_base)
#define STACK_BYTES ((uintptr_t)&__initial_sp-(uintptr_t)&__stack_base)
#endif
volatile Perf_t Perf;
volatile uint32_t FlightMillis;
static uint32_t previous,remainder;
static uint16_t stack_cursor;
static uint8_t have_previous;
void Perf_Init(void) {
    memset((void *)&Perf,0,sizeof(Perf));
    TRACE_CONTROL |= 1UL<<24;
    CYCLE_COUNTER=0;
    DWT_CONTROL |= 1UL;
    previous=remainder=FlightMillis=0;
    have_previous=0;stack_cursor=0;
    Perf.stack_free_bytes=0xffffU;Perf.stack_size_bytes=(uint16_t)STACK_BYTES;
}
void Perf_StackPoll(void) {
    uint16_t limit=(uint16_t)((Perf.stack_flags&1U?Perf.stack_free_bytes:Perf.stack_size_bytes)/4U);
    if(STACK_BASE[0]!=0xa5a5a5a5UL)Perf.stack_flags|=2U;
    for(unsigned budget=0;budget<32;++budget) {
        if(stack_cursor>=limit || STACK_BASE[stack_cursor]!=0xa5a5a5a5UL) {
            Perf.stack_free_bytes=(uint16_t)(stack_cursor*4U);Perf.stack_flags|=1U;stack_cursor=0;return;
        }
        ++stack_cursor;
    }
}
uint32_t Perf_Begin(void) {
    uint32_t now=CYCLE_COUNTER,elapsed=(uint32_t)(now-previous);
    previous=now;
    if(have_previous && elapsed>Perf.interval_max_cycles)Perf.interval_max_cycles=elapsed;
    have_previous=1;
    /* At least once each control interrupt, so cycle wrap (~59.6 s) is harmless. */
    FlightMillis+=elapsed/72000UL;
    remainder+=elapsed%72000UL;
    if(remainder>=72000UL) { ++FlightMillis;remainder-=72000UL; }
    return now;
}
void Perf_End(uint32_t start,uint8_t phase) {
    uint32_t elapsed=(uint32_t)(CYCLE_COUNTER-start);
    Perf.last_cycles=elapsed;
    if(elapsed>Perf.max_cycles) Perf.max_cycles=elapsed;
    if(elapsed>Perf.phase_max_cycles[phase&7U]) Perf.phase_max_cycles[phase&7U]=elapsed;
    if(elapsed>=72000UL) ++Perf.overruns;
}
void Perf_DelayUs(uint32_t us) {
    Perf_DelayCycles(us*72UL);
}
void Perf_DelayCycles(uint32_t cycles) {
    uint32_t start=CYCLE_COUNTER;
    while((uint32_t)(CYCLE_COUNTER-start)<cycles) { __NOP(); }
}
