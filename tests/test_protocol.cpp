#include "Protocol.hpp"
#include "Bridge.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
using namespace g9::wire;
static unsigned checks;
#define CHECK(x) do{++checks;if(!(x)){fprintf(stderr,"FAIL protocol line %d: %s\n",__LINE__,#x);exit(1);}}while(0)
int main(int argc,char **argv) {
    Frame f;f.kind=Request;f.type=Command;f.length=3;f.payload[0]=2;f.payload[1]=0xab;f.payload[2]=0xcd;
    f.sequence=0xfffe;f.time_ms=0x12345678;f.session=0xbeef;
    uint8_t bytes[32];CHECK(encode(f,bytes));
    if(argc==2&&strcmp(argv[1],"--golden")==0){for(unsigned i=0;i<32;++i)printf("%02x",bytes[i]);puts("");return 0;}
    if(argc==2 && !strcmp(argv[1],"--usb")) {
        bridge_pack(bytes);
        for(unsigned i=0;i<32;++i)printf("%02x",bytes[i]);
        puts("");
        return 0;
    }
    CHECK(crc16((const uint8_t *)"123456789",9)==0x29b1);
    Frame out;CHECK(decode(bytes,out));CHECK(out.sequence==f.sequence&&out.time_ms==f.time_ms&&out.payload[2]==0xcd);
    for(unsigned i=0;i<256;++i) {
        uint8_t broken[32];memcpy(broken,bytes,32);broken[i/8]^=uint8_t(1U<<(i%8));CHECK(!decode(broken,out));
    }
    for(unsigned cut=0;cut<32;++cut) {
        StreamDecoder decoder;for(unsigned i=0;i<cut;++i)CHECK(!decoder.feed(bytes[i],out));
        decoder.feed(0, out);
        unsigned found=0;for(unsigned i=0;i<32;++i) if(decoder.feed(bytes[i],out))++found;
        CHECK(found==1);
    }
    Transactions tx;CHECK(!tx.open(0,true));CHECK(tx.open(0xbeef,true));CHECK(tx.inspect(f,out)==NewRequest);
    Frame response=f;response.kind=Result;response.length=1;response.payload[0]=Ok;
    tx.remember(f,response);CHECK(tx.inspect(f,out)==Replay);CHECK(out.kind==Result);
    f.payload[0]=3;CHECK(tx.inspect(f,out)==RejectConflict);f.payload[0]=2;
    CHECK(!tx.open(4,false));CHECK(tx.open(0xbeef,false));CHECK(tx.inspect(f,out)==Replay);
    for(unsigned i=0;i<12;++i){f.sequence=uint16_t(f.sequence+1U);CHECK(tx.inspect(f,out)==NewRequest);tx.remember(f,response);}
    f.sequence=0xfffe;CHECK(tx.inspect(f,out)==RejectStale);
    CHECK(tx.open(4,true));CHECK(tx.inspect(f,out)==RejectSession);
    printf("PASS wire protocol: %u checks\n",checks);return 0;
}
