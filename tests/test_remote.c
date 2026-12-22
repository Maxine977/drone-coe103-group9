/* Exercise the handheld's actual key scanner, timer and transmit path.
 * Build with tests/driver_stubs plus the remote User, Hardware, System
 * and the aircraft User (Pair.h) include directories. */
#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include "stm32f10x.h"
#undef GPIO_Init
#define GPIO_Init(port, config) ((void)(config))
#define GPIO_Pin_0 1U
#define GPIO_Pin_1 2U
#define GPIO_Pin_2 4U
#define TIM_GetITStatus(...) SET
#define TIM_ClearITPendingBit(...) ((void)0)
enum { ADC_Channel_0, ADC_Channel_1, ADC_Channel_2, ADC_Channel_3 };
#define main handheld_main
#include "main.c"
#undef main
#include "Key.c"

GPIO_TypeDef stub_a, stub_b;
uint32_t stub_mask;
uint8_t NRF24L01_TxPacket[32], NRF24L01_RxPacket[32];
static unsigned attempts;
static uint8_t result = 1;
uint8_t NRF24L01_Send(void) {
    ++attempts;
    assert(NRF24L01_TxPacket[0] == 0x11 || NRF24L01_TxPacket[0] == 0x10);
    return result;
}
uint8_t GPIO_ReadInputDataBit(GPIO_TypeDef *port, uint16_t pin) {
    return (port->IDR & pin) != 0;
}
uint8_t NRF24L01_ReadReg(uint8_t reg) { (void)reg; return G9_RF_CH; }
uint8_t NRF24L01_Receive(void) { return 0; }
void NRF24L01_Init(void) {}
void AD_Init(void) {}
uint16_t AD_GetValue(uint8_t channel) { (void)channel; return 2048; }
void Timer_Init(void) {}
void OLED_Clear(void) {}
void OLED_Init(void) {}
void OLED_Update(void) {}
void OLED_UpdateArea(int16_t x, int16_t y, uint8_t w, uint8_t h) {
    (void)x; (void)y; (void)w; (void)h;
}
void OLED_ShowString(int16_t x, int16_t y, char *s, uint8_t font) {
    (void)x; (void)y; (void)s; (void)font;
}
void OLED_Printf(int16_t x, int16_t y, uint8_t font, char *s, ...) {
    (void)x; (void)y; (void)s; (void)font;
}

static void sample(unsigned ms, unsigned a, unsigned b) {
    stub_a.IDR = ~a;
    stub_b.IDR = ~b;
    while (ms--) TIM1_UP_IRQHandler();
}

static void expect_key(unsigned count, uint8_t key) {
    send_controls();
    assert(attempts == count);
    assert(NRF24L01_TxPacket[5] == key);
    if (key != G9_RC_ZERO) assert(NRF24L01_TxPacket[6] == 0);
}

int main(void) {
    const unsigned k1 = GPIO_Pin_6, k2 = GPIO_Pin_7, k4 = GPIO_Pin_1;
    /* Pending K1 is replaced on the first scan with K2 held, even if
     * both keys are down. No wait for key-up or the 100 ms heartbeat. */
    sample(20, k1, 0);
    sample(20, 0, 0);
    send_controls();
    assert(!attempts && KEY == 1);
    sample(20, k1 | k2, 0);
    result = 2;
    expect_key(1, 2);
    sample(39, k1 | k2, 0);
    expect_key(1, 2);
    result = 3;
    sample(1, k1, 0);
    expect_key(2, 2);
    /* The release of K1 and a later mode event cannot replace STOP. */
    sample(20, 0, 0);
    sample(20, 0, k4);
    sample(60, 0, 0);
    result = 4;
    RH = -75;
    expect_key(3, 2);
    assert((int8_t)NRF24L01_TxPacket[3] == -75);
    for (unsigned i = 0; i < 30; ++i) {
        sample(100, 0, 0);
        result = (uint8_t)(2 + i % 3);
        expect_key(4 + i, 2);
    }
    sample(100, k1, 0);
    result = 1;
    expect_key(34, 2);
    sample(80, k1, 0);
    sample(20, 0, 0);
    expect_key(35, 0);
    puts("PASS K2 preempts K1 on press, survives 33 failures and clears only on ACK");

    /* K2 stays pending across a stalled foreground loop and a full
     * press/release of K4. No repeat after ACK or release of held K2. */
    page = Waiting;
    sample(20, k2, 0);
    sample(20, 0, k4);
    sample(20, 0, 0);
    stub_mask = 1;
    expect_key(36, 2);
    assert(stub_mask == 1 && page == Normal);
    stub_mask = 0;
    sample(40, 0, 0);
    expect_key(37, 0);
    sample(20, k2, 0);
    expect_key(38, 2);
    sample(80, k2, 0);
    expect_key(39, 0);
    sample(100, 0, 0);
    expect_key(40, 0);
    puts("PASS stalled foreground, held K2, maintenance cancellation and IRQ mask restore");

    /* Normal K4 remains release-triggered and is never replayed on loss. */
    result = 2;
    sample(100, 0, k4);
    expect_key(41, 0);
    sample(100, 0, 0);
    expect_key(42, 4);
    sample(100, 0, 0);
    expect_key(43, 0);
    for (uint8_t key = 1; key <= 8; ++key) {
        if (key == 2) continue;
        key_event(key);
        Flag = 1;
        send_controls();
        assert(NRF24L01_TxPacket[5] == key);
        Flag = 1;
        send_controls();
        assert(NRF24L01_TxPacket[5] == 0);
    }
    KEY = G9_RC_ZERO;
    token = 17;
    Flag = 1;
    send_controls();
    assert(NRF24L01_TxPacket[5] == G9_RC_ZERO && NRF24L01_TxPacket[6] == token);
    Flag = 1;
    send_controls();
    assert(!NRF24L01_TxPacket[5] && !NRF24L01_TxPacket[6]);
    while (Flag != StatusSlot) sample(1,0,0);
    send_controls();
    unsigned previous=attempts;
    for(unsigned ms=1;ms<=1000;++ms){
        if(ms%100==1) key_event(4);
        LV=(int8_t)(ms%91);
        sample(1,0,0);
        send_controls();
        assert(attempts==previous+ms/50);
        if(ms%50==0){
            assert(NRF24L01_TxPacket[0]==(ms%100 ? 0x10 : 0x11));
            assert(NRF24L01_TxPacket[2]==(uint8_t)LV);
            assert(NRF24L01_TxPacket[5]==(ms%100 ? 0 : 4));
        }
    }
    result=2;
    key_event(2);
    send_controls();
    sample(50,0,0);
    result=1;
    send_controls();
    assert(NRF24L01_TxPacket[5]==2 && KEY==0);
    puts("PASS 20 Hz fresh sticks, 10 Hz status and STOP on next slot");
    return 0;
}
