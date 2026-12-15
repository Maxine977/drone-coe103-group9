#include "Journal.hpp"
#include "Protocol.hpp"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
using namespace g9;
using namespace g9::wire;
#define CHECK(x) do{if(!(x)){fprintf(stderr,"FAIL journal %d: %s\n",__LINE__,#x);exit(1);}}while(0)
int main() {
    Configuration c;uint8_t config[Configuration::EncodedSize];c.encode(config);
    uint16_t legacy[16]={0xc5c5,1,2,3,4,5,6};uint8_t a[1024],b[1024],next[Journal::RecordSize];memset(a,0xff,sizeof(a));memset(b,0xff,sizeof(b));
    CHECK(Journal::choose(a,b)==-1);Journal::prepare(a,0xffffffffUL,legacy,config);CHECK(!Journal::valid(a));put16(a+14,Journal::Commit);CHECK(Journal::valid(a));CHECK(Journal::choose(a,b)==0);
    c.set(1,1);c.encode(config);Journal::prepare(next,0,legacy,config);
    for(unsigned cutoff=0;cutoff<=Journal::RecordSize;cutoff+=2) {
        memset(b,0xff,sizeof(b));
        for(unsigned i=0;i<cutoff;i+=2)if(i!=14){b[i]=next[i];b[i+1]=next[i+1];}
        CHECK(Journal::choose(a,b)==0); // every simulated power cut before final commit
    }
    put16(b+14,Journal::Commit);CHECK(Journal::choose(a,b)==1);CHECK(Journal::generation(b)==0);
    for(unsigned bit=0;bit<Journal::RecordSize*8;++bit) {
        b[bit/8]^=uint8_t(1U<<(bit%8));CHECK(!Journal::valid(b));CHECK(Journal::choose(a,b)==0);b[bit/8]^=uint8_t(1U<<(bit%8));
    }
    // A schema-1 page has no appended fields. Import preserves all original
    // bytes and initializes the delayed path DISABLED; next save writes schema 2.
    memset(a,0xff,sizeof(a));put32(a,0x46433947UL);put16(a+4,1);put16(a+6,Journal::OldPayloadSize);put32(a+8,20);
    for(unsigned i=0;i<16;++i)put16(a+16+i*2,legacy[i]);
    memcpy(a+48,config,Configuration::LegacyEncodedSize);put16(a+12,crc16(a+16,Journal::OldPayloadSize,crc16(a,12)));put16(a+14,Journal::Commit);
    CHECK(Journal::valid(a));uint8_t migrated[Configuration::EncodedSize];CHECK(Journal::configuration(a,migrated));
    CHECK(memcmp(migrated,config,Configuration::LegacyEncodedSize)==0);Configuration restored;CHECK(restored.decode(migrated));
    float value;CHECK(restored.get(21,value)&&value==0);CHECK(restored.get(22,value)&&value==0);
    CHECK(restored.get(23,value)&&value==100);CHECK(restored.get(24,value)&&value==40);
    Journal::prepare(next,21,legacy,migrated);
    for(unsigned cutoff=0;cutoff<=Journal::RecordSize;cutoff+=2){
        memset(b,0xff,sizeof(b));for(unsigned i=0;i<cutoff;i+=2)if(i!=14){b[i]=next[i];b[i+1]=next[i+1];}
        CHECK(Journal::choose(a,b)==0);
    }
    put16(b+14,Journal::Commit);CHECK(Journal::choose(a,b)==1);
    CHECK(!restored.read_ver(config,3));put16(a+6,Journal::PayloadSize);CHECK(!Journal::valid(a));
    puts("PASS dual-page journal: every halfword power-cut point and every bit corruption; generation wrap");return 0;
}
