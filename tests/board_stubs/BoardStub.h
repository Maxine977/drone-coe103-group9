#ifndef G9_BOARD_STUB_H
#define G9_BOARD_STUB_H
#include <stdint.h>
#define SET 1
#define TIM1 1
#define TIM_IT_Update 1
#define OLED_8X16 1
#define LED_FLASH 2
#define LED_OFF 0
#define LED_ON 1
#define KEY_1 1
#define KEY_LONG 1
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t);
int TIM_GetITStatus(int,int);
void TIM_ClearITPendingBit(int,int);
void PWM_Init(void);
void PWM_SetCompare1(uint16_t);
void PWM_SetCompare2(uint16_t);
void PWM_SetCompare3(uint16_t);
void PWM_SetCompare4(uint16_t);
void OLED_Init(void);
void OLED_Clear(void);
void OLED_Printf(int,int,int,const char*,...);
void OLED_Update(void);
void OLED_UpdateSlice(uint8_t);
void OLED_ShowChar(int16_t,int16_t,char,uint8_t);
void LED_Init(void);
void LED_Tick(void);
void LED_SetMode(int,int);
void Key_Init(void);
void Key_Tick(void);
void AD_Init(void);
float AD_GetBatteryVoltage(void);
void Timer_Init(void);
void QMI8658_Init(void);
void QMC6309_Init(void);
void SPA06_Init(void);
void VL53L1X_Init(void);
void PAA3905_Init(void);
static inline uint8_t PAA3905_InitFault(void) { return 0; }
void NRF24L01_Init(void);
uint8_t NRF24L01_SendPoll(uint32_t);
uint8_t NRF24L01_IsBusy(void);
uint8_t NRF24L01_SendStart(uint32_t);
uint8_t NRF24L01_Receive(void);
extern uint8_t NRF24L01_TxAddress[5],NRF24L01_PcAddress[5],NRF24L01_RxAddress[5];
extern uint8_t NRF24L01_TxPacket[32],NRF24L01_RxPacket[32],NRF24L01_RxPipe;
void Serial_Init(uint32_t);
void Serial_ChangeMode(uint8_t);
uint8_t Serial_TryWrite(const uint8_t*,uint16_t);
uint8_t Serial_ReadRaw(uint8_t*);
extern volatile uint32_t Serial_Errors,Serial_TxErrors,Serial_RxDropped;
void Store_Init(void);
void LoadParam(void);
uint8_t Store_SaveChecked(void);
extern uint16_t Store_Data[16];
extern volatile uint8_t Store_Busy;
#endif
