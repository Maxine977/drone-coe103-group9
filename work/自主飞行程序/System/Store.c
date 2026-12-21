#include "stm32f10x.h"
#include "Store.h"
#include "ConfigJournal.h"
#include "FlightCore.h"
#include <string.h>
#define PAGE_A 0x0800F800UL
#define PAGE_B 0x0800FC00UL
uint16_t Store_Data[CJ_LEGACY_WORDS];
volatile uint8_t Store_Busy;
extern uint8_t Flight_Stopped(void);
static uint8_t record[CJ_RECORD_SIZE],configuration[FC_CONFIG_BYTES];
static const uint8_t *page(uint32_t address) { return (const uint8_t *)address; }
void Store_Init(void) {
    const uint8_t *a=page(PAGE_A),*b=page(PAGE_B),*p;
    int chosen=CJ_Choose(a,b);memset(Store_Data,0,sizeof(Store_Data));Store_Data[0]=0xc5c5;
    if(chosen>=0) {
        p=chosen==0?a:b;
        memcpy(Store_Data,p+16,sizeof(Store_Data));
        if(CJ_Configuration(p,configuration))FC_ImportConfiguration(configuration);
    } else if(*(const uint16_t *)PAGE_B==0xc5c5) {
        /* Read legacy factory offsets/trims, but do not erase anything on boot. */
        memcpy(Store_Data,(const void *)PAGE_B,sizeof(Store_Data));
    }
}
uint8_t Store_SaveChecked(void) {
    uint32_t mask=__get_PRIMASK(),address,generation=1;int chosen;uint8_t ok=1;
    __disable_irq();
    if(!Flight_Stopped()||Store_Busy) { __set_PRIMASK(mask);return 0; }
    Store_Busy=1;__set_PRIMASK(mask);
    chosen=CJ_Choose(page(PAGE_A),page(PAGE_B));
    address=chosen==0?PAGE_B:PAGE_A;
    if(chosen>=0)generation=CJ_Generation(page(chosen==0?PAGE_A:PAGE_B))+1U;
    Store_Data[0]=0xc5c5;FC_ExportConfiguration(configuration);
    CJ_Prepare(record,generation,Store_Data,configuration);
    FLASH_Unlock();FLASH_ClearFlag(FLASH_FLAG_EOP|FLASH_FLAG_PGERR|FLASH_FLAG_WRPRTERR);
    if(FLASH_ErasePage(address)!=FLASH_COMPLETE)ok=0;
    for(uint32_t i=0;ok&&i<CJ_RECORD_SIZE;i+=2) {
        if(i==14)continue;
        uint16_t value=(uint16_t)record[i]|((uint16_t)record[i+1]<<8);
        if(FLASH_ProgramHalfWord(address+i,value)!=FLASH_COMPLETE||*(const uint16_t *)(address+i)!=value)ok=0;
    }
    if(ok && FLASH_ProgramHalfWord(address+14,CJ_COMMIT)!=FLASH_COMPLETE)ok=0;
    FLASH_Lock();if(ok&&!CJ_Valid(page(address)))ok=0;
    Store_Busy=0;return ok;
}
void Store_Save(void) { (void)Store_SaveChecked(); }
void Store_Clear(void) { for(unsigned i=1;i<CJ_LEGACY_WORDS;++i)Store_Data[i]=0;Store_Save(); }
