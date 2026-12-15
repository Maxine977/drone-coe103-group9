#ifndef __SPA06_H
#define __SPA06_H

void SPA06_Init(void);
uint8_t SPA06_InitChecked(void);
uint8_t SPA06_GetID(void);
void SPA06_GetData(float *P, float *T);
uint8_t SPA06_GetDataChecked(float *P,float *T);

#endif
