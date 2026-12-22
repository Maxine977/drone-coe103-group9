#include "FlightSupervisor.h"
#include <stdio.h>
#include <stdlib.h>

#define CHECK(e) do { if(!(e)) { fprintf(stderr,"line %d: %s\n",__LINE__,#e); exit(1); } } while(0)

static void exercise(uint32_t start, uint8_t mode) {
    FlightSupervisor f = {.mode=mode, .selected=mode};
    FlightInput in = {.connected=1, .vertical=1, .horizontal=1, .lift=50};
    CHECK(flight_run(&f)==STATE_STOP);
    flight_prepare(&f,start);
    CHECK(flight_run(&f)==STATE_READY);
    flight_start(&f,start,0,1,0);
    CHECK(f.phase==PhaseTakeoff && flight_run(&f)==STATE_RUNNING);
    in.now=start+220;
    in.vertical=0;
    in.baro=-2.3f;
    CHECK(flight_step(&f,&in)==StopNone);
    CHECK(f.phase==(mode==MODE_STAB ? PhaseTakeoff : PhaseInertial));
    in.vertical=1;
    in.range_valid=1;
    in.height=.09f;
    in.now=start+550;
    CHECK(flight_step(&f,&in)==StopNone && !f.launch_allowed);
    in.height=.3f;
    in.now=start+900;
    CHECK(flight_step(&f,&in)==StopNone && f.phase==PhaseFlight);
    in.horizontal=0;
    CHECK(flight_step(&f,&in)==StopNone && f.selected==mode);
    if(mode==MODE_POS) {
        CHECK(f.mode==MODE_POS && f.cause==CauseHorizontal);
        in.now+=2000;
        CHECK(flight_step(&f,&in)==StopNone && f.mode==MODE_POS);
        in.horizontal=1;++in.now;
        CHECK(flight_step(&f,&in)==StopNone && f.mode==MODE_POS && f.cause==CauseNone);
        in.horizontal=0;++in.now;
        CHECK(flight_step(&f,&in)==StopNone && f.mode==MODE_POS && f.cause==CauseHorizontal);
    }
    in.horizontal=1;
    in.lift=-20;
    CHECK(flight_step(&f,&in)==StopNone && f.phase==PhaseDescent);
    CHECK(f.mode==mode);
    for(unsigned i=0;i<62;i++)CHECK(flight_contact(&f,1)==StopNone);
    CHECK(flight_contact(&f,0)==StopNone);
    for(unsigned i=0;i<62;i++)CHECK(flight_contact(&f,1)==StopNone);
    CHECK(flight_contact(&f,1)==StopLanding);
    flight_stop(&f,in.now,StopLanding);
    flight_stop(&f,in.now,StopRemote);
    CHECK(f.stop==StopLanding && f.mode==mode && flight_run(&f)==STATE_STOP);

    flight_prepare(&f,start);
    CHECK(f.stop==StopNone);
    flight_start(&f,start,1,1,0);
    in.mission=1;
    in.lift=0;
    in.now=start+300;
    in.connected=0;
    CHECK(flight_step(&f,&in)==StopNone && f.phase==PhaseSafeLand && f.cause==CauseRadio);
    in.connected=1;
    in.lift=90;
    CHECK(flight_step(&f,&in)==StopNone && f.phase==PhaseSafeLand);
    in.vertical=0;
    CHECK(flight_step(&f,&in)==StopNone && f.phase==PhaseLimited);
    in.vertical=1;
    in.now+=1999;
    CHECK(flight_step(&f,&in)==StopNone && f.phase==PhaseLimited);
    ++in.now;
    CHECK(flight_step(&f,&in)==StopVertical);
    flight_stop(&f,in.now,StopVertical);
    CHECK(f.mode==mode && f.stop==StopVertical);

    flight_prepare(&f,start);
    flight_start(&f,start,0,0,0);
    in.mission=0;
    in.low=1;
    in.now=start+400;
    CHECK(flight_step(&f,&in)==StopNone && f.cause==CauseBattery);
    CHECK(f.phase==(mode==MODE_STAB ? PhaseLimited : PhaseSafeLand));
}

static void laser_handover(void) {
    FlightSupervisor f={.selected=MODE_POS};
    FlightInput in={.connected=1,.now=3000,.lift=15,.range=.018f,.baro=-2};
    flight_prepare(&f,0);
    flight_start(&f,10,0,1,0);
    CHECK(flight_step(&f,&in)==StopNone && f.phase==PhaseInertial && f.launch_allowed);
    in.vertical=1;
    CHECK(flight_step(&f,&in)==StopNone && f.launch_allowed);
    in.range_valid=1;
    CHECK(flight_step(&f,&in)==StopNone && !f.launch_allowed);
    in.range_valid=in.vertical=0;
    CHECK(flight_step(&f,&in)==StopNone && f.phase==PhaseLimited);
    flight_stop(&f,3001,StopRemote);
    flight_prepare(&f,3002);
    flight_start(&f,3003,1,1,0);
    in.now=3020;in.mission=1;in.lift=0;
    f.blind_duty=BlindDutyBudget;
    CHECK(flight_step(&f,&in)==StopNone && f.phase==PhaseLimited);
}

static void blind_parity(void) {
    for(unsigned automatic=0;automatic<=1;automatic++) {
        FlightSupervisor f={.selected=MODE_POS};
        FlightInput in={.now=240,.baro_age=80,.range_age=110,.vertical=1,
                        .connected=1,.mission=automatic,.lift=automatic?0:30,.baro=-2};
        flight_start(&f,0,automatic,1,0);
        CHECK(flight_step(&f,&in)==StopNone&&f.phase==PhaseTakeoff&&f.launch_allowed);
        in.vertical=0;
        CHECK(flight_step(&f,&in)==StopNone&&f.phase==PhaseLimited&&!f.launch_allowed);
        flight_start(&f,0,automatic,1,0);
        in.range_age=RawRangeMs;in.baro_age=RawBaroMs;
        CHECK(flight_step(&f,&in)==StopNone&&f.phase==PhaseInertial);
        in.connected=0;
        CHECK(flight_step(&f,&in)==StopNone&&f.phase==PhaseLimited&&f.cause==CauseRadio);
        flight_start(&f,0,automatic,1,0);
        in.connected=1;in.vertical=1;in.low=1;
        CHECK(flight_step(&f,&in)==StopNone&&f.phase==PhaseSafeLand&&f.cause==CauseBattery);
        flight_start(&f,0,automatic,1,0);
        in.low=0;in.connected=0;
        CHECK(flight_step(&f,&in)==StopNone&&f.phase==PhaseSafeLand&&f.cause==CauseRadio);
    }
}

static void protections(void) {
    FlightSupervisor f = {.selected=MODE_ALT};
    FlightInput in = {.connected=1, .now=200, .lift=70, .baro=-2};
    flight_prepare(&f,0);
    flight_start(&f,10,0,1,0);
    CHECK(flight_step(&f,&in)==StopNone && f.phase==PhaseInertial);
    in.climb=.85f;
    CHECK(flight_step(&f,&in)==StopNone && f.phase==PhaseLimited);
    flight_stop(&f,210,StopRemote);
    flight_prepare(&f,220);
    flight_start(&f,240,0,1,0);
    in.now=250;
    in.vertical=1;
    in.connected=0;
    CHECK(flight_step(&f,&in)==StopNone && f.phase==PhaseSafeLand && !f.launch_allowed);
    in.connected=1;
    in.now+=SafeLandMs;
    CHECK(flight_step(&f,&in)==StopNone && f.phase==PhaseLimited);
    in.now+=LimitedMs;
    CHECK(flight_step(&f,&in)==StopRc);
}

int main(void) {
    for(unsigned automatic=0;automatic<=1;++automatic){
        for(unsigned event=0;event<4;++event){
            FlightSupervisor f={.selected=MODE_POS};
            FlightInput in={.connected=1,.now=360,.vertical=1,.mission=automatic,.lift=automatic?0:55};
            flight_start(&f,0,automatic,1,0);
            if(event==0)in.height=.16f;
            if(event==1)in.climb=.82f;
            if(event==2)in.range=.21f;
            if(event==3)f.blind_duty=BlindDutyBudget;
            CHECK(flight_step(&f,&in)==StopNone && !flight_protected(&f));
            CHECK(!f.launch_allowed && f.mode==MODE_POS);
        }
    }
    blind_parity();
    protections();
    laser_handover();
    for(uint8_t m=MODE_STAB;m<=MODE_POS;m++) {
        exercise(100,m);
        exercise(0xffffff00U,m);
    }
    return 0;
}
