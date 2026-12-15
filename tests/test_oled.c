#include "stm32f10x.h"
#include "OLED.h"
#include "StatusDisplay.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <float.h>
extern uint8_t OLED_DisplayBuf[8][128];
static unsigned checks;
#define CHECK(x) do{++checks;if(!(x)){fprintf(stderr,"FAIL OLED %d: %s\n",__LINE__,#x);exit(1);}}while(0)
typedef struct {unsigned count;uint8_t bytes[130];} Packet;
static Packet packets[32];
static unsigned packetCount,bitCount,currentByte,pinWrites;
static uint8_t scl=1,sda=1,active;
void GPIO_WriteBit(int port,uint16_t pin,BitAction value){
    CHECK(port==GPIOB&&(pin==GPIO_Pin_8||pin==GPIO_Pin_9));++pinWrites;
    if(pin==GPIO_Pin_9){
        if(scl&&sda&&!value){CHECK(!active&&packetCount<32);active=1;bitCount=currentByte=0;}
        if(scl&&!sda&&value&&active){active=0;++packetCount;}
        sda=(uint8_t)value;
    }else{
        if(!scl&&value&&active){
            if(bitCount<8){currentByte=(currentByte<<1)|sda;++bitCount;
                if(bitCount==8){Packet* p=&packets[packetCount];CHECK(p->count<130);p->bytes[p->count++]=(uint8_t)currentByte;}}
            else {bitCount=currentByte=0;}
        }
        scl=(uint8_t)value;
    }
}
void GPIO_Init(int p,GPIO_InitTypeDef* v){(void)p;(void)v;}
void RCC_APB2PeriphClockCmd(uint32_t p,int enabled){(void)p;(void)enabled;}
static void reset_bus(void){CHECK(!active);memset(packets,0,sizeof(packets));packetCount=bitCount=currentByte=pinWrites=0;scl=sda=1;}
static void commands(unsigned page,unsigned x){
    const unsigned expected[3]={0xb0U|page,0x10U|(x>>4),x&15U};
    for(unsigned i=0;i<3;++i){CHECK(packets[i].count==3);CHECK(packets[i].bytes[0]==0x78&&packets[i].bytes[1]==0&&packets[i].bytes[2]==expected[i]);}
}
static void slices(void){
    uint8_t collected[8][128],before[8][128];
    for(unsigned page=0;page<8;++page)for(unsigned x=0;x<128;++x)OLED_DisplayBuf[page][x]=(uint8_t)((page*37U+x)^0xa5U);
    memcpy(before,OLED_DisplayBuf,sizeof(before));memset(collected,0,sizeof(collected));
    for(unsigned slice=0;slice<64;++slice){
        reset_bus();OLED_UpdateSlice((uint8_t)slice);CHECK(packetCount==4&&!active&&scl&&sda&&pinWrites==730);
        unsigned page=slice>>3,x=(slice&7U)*16U;commands(page,x);
        CHECK(packets[3].count==18&&packets[3].bytes[0]==0x78&&packets[3].bytes[1]==0x40);
        CHECK(memcmp(packets[3].bytes+2,before[page]+x,16)==0);
        memcpy(collected[page]+x,packets[3].bytes+2,16);
        CHECK(memcmp(OLED_DisplayBuf,before,sizeof(before))==0);
    }
    CHECK(memcmp(collected,before,sizeof(before))==0);
    reset_bus();OLED_UpdateSlice(64);OLED_UpdateSlice(255);CHECK(!packetCount&&!pinWrites);
    reset_bus();OLED_Update();CHECK(packetCount==32&&pinWrites==29136);
    for(unsigned page=0;page<8;++page){Packet* p=&packets[page*4U+3U];CHECK(p->count==130&&memcmp(p->bytes+2,collected[page],128)==0);}
}
static void fields(void){
    struct {uint32_t before;char text[4][17];uint32_t after;} out;
    StatusDisplayState s={3.9f,12.5f,-2.5f,179.4f,47.7f,100,1,"TAKEOFF"};
    out.before=0x12345678;out.after=0x9abcdef0;
    StatusDisplay_Format(out.text,&s);
    CHECK(strcmp(out.text[0],"3.90V TAKEOFF   ")==0);
    CHECK(strcmp(out.text[1],"R:+013 P:-003   ")==0);
    CHECK(strcmp(out.text[2],"Y:+179 T:100    ")==0);
    CHECK(strcmp(out.text[3],"H:+047.7 IMU OK ")==0);
    s.battery=NAN;s.roll=INFINITY;s.pitch=-INFINITY;s.yaw=FLT_MAX;s.height=-FLT_MAX;s.throttle=-1;s.imu_ready=0;
    s.mission="ABCDEFGHIJKLMNOPQRST";StatusDisplay_Format(out.text,&s);
    CHECK(strcmp(out.text[0],"----V ABCDEFGHIJ")==0);
    CHECK(strcmp(out.text[1],"R:---- P:----   ")==0);
    CHECK(strcmp(out.text[2],"Y:---- T:---    ")==0);
    CHECK(strcmp(out.text[3],"H:------ IMU ERR")==0);
    s.battery=9.999f;s.roll=999.5f;s.height=999.95f;s.mission=0;StatusDisplay_Format(out.text,&s);
    CHECK(strncmp(out.text[0],"----V ",6)==0&&strncmp(out.text[1],"R:----",6)==0&&strncmp(out.text[3],"H:------",8)==0);
    uint32_t random=23;
    for(unsigned i=0;i<20000;++i){
        random=random*1664525U+1013904223U;float value;memcpy(&value,&random,4);
        s.battery=s.roll=s.pitch=s.yaw=s.height=value;StatusDisplay_Format(out.text,&s);
        CHECK(out.before==0x12345678&&out.after==0x9abcdef0);
        for(unsigned row=0;row<4;++row){CHECK(out.text[row][16]==0);for(unsigned col=0;col<16;++col)CHECK(out.text[row][col]>=32&&out.text[row][col]<=126);}
    }
    OLED_Clear();for(unsigned row=0;row<4;++row)OLED_ShowString(0,(int16_t)(row*16U),out.text[row],OLED_8X16);
    unsigned nonzero=0;for(unsigned page=0;page<8;++page)for(unsigned x=0;x<128;++x)nonzero+=OLED_DisplayBuf[page][x]!=0;
    CHECK(nonzero>0);
    uint8_t reference[8][128];
    memcpy(reference,OLED_DisplayBuf,sizeof(reference));
    OLED_Clear();
    for(unsigned row=0;row<4;++row)
        for(unsigned col=0;col<16;++col)
            OLED_ShowChar((int16_t)(8*col),(int16_t)(16*row),out.text[row][col],OLED_8X16);
    CHECK(memcmp(reference,OLED_DisplayBuf,sizeof(reference))==0);
}
int main(void){slices();fields();printf("PASS %u OLED checks; slice=27 bytes/730 GPIO writes, full=29136 GPIO writes\n",checks);return 0;}
