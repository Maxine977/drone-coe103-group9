#ifndef __STORE_H
#define __STORE_H

extern uint16_t Store_Data[];

void Store_Init(void);
void Store_Save(void);
uint8_t Store_SaveChecked(void);
extern volatile uint8_t Store_Busy;
void Store_Clear(void);

#endif
