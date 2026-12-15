/* Execute authoritative Perf.c against registers and reset-painted RAM.
 * Does not claim to execute Cortex-M reset assembly or real interrupt timing. */
#include "Perf.h"
#include <stdio.h>
#include <stdlib.h>
volatile uint32_t PerfTestCycle,PerfTestTrace,PerfTestControl,PerfTestStack[768];
static unsigned checks;
#define CHECK(x) do{++checks;if(!(x)){fprintf(stderr,"FAIL perf line %d: %s\n",__LINE__,#x);exit(1);}}while(0)
int main(void) {
    for(unsigned i=0;i<768;++i)PerfTestStack[i]=0xa5a5a5a5UL;
    Perf_Init();CHECK(Perf.stack_size_bytes==3072&&Perf.stack_free_bytes==65535);
    CHECK(PerfTestTrace==(1UL<<24)&&PerfTestControl==1);
    PerfTestStack[767]=0;
    for(unsigned i=0;i<23;++i)Perf_StackPoll();
    CHECK(!(Perf.stack_flags&1)); // bounded scan must not have read the far end
    Perf_StackPoll();CHECK(Perf.stack_free_bytes==3068&&(Perf.stack_flags&1));
    PerfTestStack[200]=0;
    for(unsigned i=0;i<7;++i)Perf_StackPoll();
    CHECK(Perf.stack_free_bytes==800);
    PerfTestStack[200]=0xa5a5a5a5UL; // restoring words cannot increase recorded free space
    for(unsigned i=0;i<30;++i)Perf_StackPoll();
    CHECK(Perf.stack_free_bytes==800);
    PerfTestStack[0]=0;Perf_StackPoll();
    CHECK(Perf.stack_flags&2);
    for(unsigned i=0;i<8;++i)Perf_StackPoll();
    CHECK(Perf.stack_free_bytes==0); // guard diagnostic, not a memory protection unit
    Perf_Init();PerfTestCycle=72000;uint32_t start=Perf_Begin();
    CHECK(FlightMillis==1&&Perf.interval_max_cycles==0);
    PerfTestCycle=start+144000;Perf_End(start,3);
    CHECK(Perf.last_cycles==144000&&Perf.max_cycles==144000&&Perf.phase_max_cycles[3]==144000&&Perf.overruns==1);
    start=Perf_Begin();CHECK(FlightMillis==3&&Perf.interval_max_cycles==144000);
    PerfTestCycle=start+36000;Perf_Begin();CHECK(FlightMillis==3);
    PerfTestCycle+=36000;Perf_Begin();CHECK(FlightMillis==4);
    Perf_Init();PerfTestCycle=0xfffffff0UL;Perf_Begin();uint32_t before=FlightMillis;
    PerfTestCycle=(uint32_t)(PerfTestCycle+72000UL);Perf_Begin();CHECK(FlightMillis==before+1&&Perf.interval_max_cycles==72000);
    start=0xfffffff0UL;PerfTestCycle=0x20;Perf_End(start,7);CHECK(Perf.last_cycles==48&&Perf.phase_max_cycles[7]==48);
    printf("PASS actual Perf register/stack model: %u checks\n",checks);return 0;
}
