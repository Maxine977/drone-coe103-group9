#ifndef G9_OLED_REGISTER_STUB_H
#define G9_OLED_REGISTER_STUB_H
#include <stdint.h>
typedef enum {Bit_RESET=0,Bit_SET=1} BitAction;
typedef struct {uint16_t GPIO_Pin;uint32_t GPIO_Mode,GPIO_Speed;} GPIO_InitTypeDef;
#define GPIOB 2
#define GPIO_Pin_8 256
#define GPIO_Pin_9 512
#define GPIO_Mode_Out_OD 1
#define GPIO_Speed_50MHz 50
#define RCC_APB2Periph_GPIOA 4
#define RCC_APB2Periph_GPIOB 8
#define ENABLE 1
void GPIO_WriteBit(int,uint16_t,BitAction);
void GPIO_Init(int,GPIO_InitTypeDef*);
void RCC_APB2PeriphClockCmd(uint32_t,int);
#endif
