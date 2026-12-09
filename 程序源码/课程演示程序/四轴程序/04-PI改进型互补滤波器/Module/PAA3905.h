#ifndef __PAA3905_H
#define __PAA3905_H

void PAA3905_Init(void);
uint8_t PAA3905_GetID(void);
void PAA3905_GetData(int16_t *DeltaX, int16_t *DeltaY);

#endif
