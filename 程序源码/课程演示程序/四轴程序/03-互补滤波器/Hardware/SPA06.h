#ifndef __SPA06_H
#define __SPA06_H

void SPA06_Init(void);
uint8_t SPA06_GetID(void);
void SPA06_GetData(float *Pcomp, float *Tcomp);

#endif
