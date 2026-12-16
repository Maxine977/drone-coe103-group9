#include "stm32f10x.h" // Device header
#include "Delay.h"
#include "OLED.h"
#include "Timer.h"
#include "Key.h"
#include "AD.h"
#include "NRF24L01.h"
#include "Pair.h"
#include <string.h>

uint8_t KeyNum;

uint16_t AD_LH, AD_LV, AD_RH, AD_RV;
int8_t LH, LV, RH, RV;
uint8_t KEY;

volatile uint8_t Flag;
static volatile uint32_t ticks;
static uint8_t MessageIndex;
static volatile uint16_t MessageCount;
static uint32_t last_rx, entered;
static uint8_t sticks, page, token, seen, run, zero, echo;
static uint8_t fly_mode, radio_ok;
static int16_t throttle;
static float batt, roll, pitch, yaw, height;

static int linked (void) {
    return seen && ticks - last_rx < 400;
}

enum { Normal, Confirm, Waiting, Report };

static void key_event (uint8_t key) {
    if (key == 2) {
        KEY = MessageIndex = key;
        MessageCount = 500;
        page = Normal;
        return;
    }
    if (KEY == 2) return;
    if (page == Normal) {
        if (key == 9)
            sticks = !sticks;
        else if (key == 10) {
            if (linked () && run) return;
            page = Confirm;
            entered = ticks;
            KEY = 0;
            MessageCount = 0;
        } else if (key && key <= 8) {
            KEY = MessageIndex = key;
            MessageCount = 500;
        }
    } else if (page == Confirm) {
        if (key == 9 || ticks - entered > 10000 || (linked () && run))
            page = Normal;
        else if (key == 10 && linked () && !run && zero != ZeroSample &&
                 zero != ZeroWrite && !LH && !LV && !RH && !RV) {
            token = echo == 255 ? 1 : echo + 1;
            KEY = G9_RC_ZERO;
            entered = ticks;
            page = Waiting;
        }
    } else if (page == Waiting) {
        if (seen && echo == token && zero >= ZeroSaved)
            page = Report;
        else if (ticks - entered > 6000) {
            zero = ZeroIdle;
            page = Report;
        }
    } else if (key == 9 || key == 10)
        page = Normal;
}

static void show_zero (void) {
    static const char *const msg[] = {"NO RESULT",       "SAMPLING", "WRITING",     "SAVED",
                                      "CHECK LEVEL/IMU", "DENIED",   "FLASH ERROR", "CANCELLED"};
    OLED_Clear ();
    OLED_Printf (0, 0, OLED_8X16, "IMU ZERO + TRIM");
    if (page == Confirm) {
        OLED_Printf (0, 16, OLED_8X16, "LEVEL / NO PROPS");
        const char *status = !linked ()           ? "NO LINK"
                             : run                                     ? "STOP FIRST"
                             : LH || LV || RH || RV                    ? "CENTER STICKS"
                             : zero == ZeroSample || zero == ZeroWrite ? "BUSY"
                                                                       : "K10 OVERWRITE";
        OLED_Printf (0, 32, OLED_8X16, "%s", status);
        OLED_Printf (0, 48, OLED_8X16, "K9 BACK");
    } else {
        const char *status = page == Waiting && echo != token
                                 ? "WAITING"
                                 : msg[zero <= ZeroCancel ? zero : ZeroIdle];
        OLED_Printf (0, 24, OLED_8X16, "%s", status);
        OLED_Printf (0, 48, OLED_8X16, page == Waiting ? "KEEP STILL" : "K9 BACK");
    }
}

uint8_t SendFlag;
uint8_t SuccessRatio;

int8_t DataProcess (uint16_t ADValue);
uint8_t CalculateSuccessRatio (uint8_t SendFlag);

static void recv_status (void) {
    const uint8_t *p = NRF24L01_RxPacket;
    if (NRF24L01_Receive () != 1 || p[0] != 0x12 || p[1] > 2 || p[26] > 2) return;
    fly_mode = p[1];
    memcpy (&throttle, p + 2, 2);
    memcpy (&batt, p + 4, 4);
    memcpy (&roll, p + 8, 4);
    memcpy (&pitch, p + 12, 4);
    memcpy (&yaw, p + 16, 4);
    memcpy (&height, p + 20, 4);
    if (page != Report) zero = p[24];
    echo = p[25];
    run = p[26];
    seen = 1;
    last_rx = ticks;
}

static void draw_status (void) {
    static const char *const state[] = {"STOP", "READY", "RUN"};
    static const char *const mode[] = {"STAB", "ALT", "POS"};
    static const char *const keys[] = {"", "START", "STOP", "MODE-", "MODE+",
                                       "TRIM F", "TRIM B", "TRIM L", "TRIM R"};
    const int live = linked ();
    OLED_Clear ();
    if (live)
        OLED_Printf (0, 0, OLED_8X16, "%s %s %.2fV", state[run], mode[fly_mode], batt);
    else
        OLED_Printf (0, 0, OLED_8X16, "G9 CH%02d %s", G9_RF_CH, radio_ok ? "NO LINK" : "RF ERR");

    if (sticks || !live) {
        OLED_Printf (0, 16, OLED_8X16, "LH%+04d  RH%+04d", LH, RH);
        OLED_Printf (0, 32, OLED_8X16, "LV%+04d  RV%+04d", LV, RV);
    } else {
        OLED_Printf (0, 16, OLED_8X16, "R%+04.0f P%+04.0f", roll, pitch);
        OLED_Printf (0, 32, OLED_8X16, "Y%+04.0f H%.0fcm", yaw, height);
    }
    if (MessageCount)
        OLED_Printf (0, 48, OLED_8X16, "KEY %s", keys[MessageIndex]);
    else if (live)
        OLED_Printf (0, 48, OLED_8X16, "T%03d ACK %d/10", throttle, SuccessRatio);
    else
        OLED_Printf (0, 48, OLED_8X16, "RC ON %lus", (unsigned long)(ticks / 1000));
}

static void start_screen (void) {
    OLED_Clear ();
    OLED_ShowString (0, 0, "G9 REMOTE", OLED_8X16);
    OLED_ShowString (0, 16, "OLED OK", OLED_8X16);
    OLED_ShowString (0, 32, "INIT RF / ADC", OLED_8X16);
    OLED_Update ();
}

int main (void) {
    uint32_t draw_ms = 0;
    uint8_t slice = 64;
    OLED_Init ();
    start_screen ();
    NRF24L01_Init ();
    Key_Init ();
    AD_Init ();
    Timer_Init ();

    /* Wait for deliberate local confirmation before transmitting controls. */
    do {
        radio_ok = NRF24L01_ReadReg (NRF24L01_RF_CH) == G9_RF_CH;
        OLED_Clear ();
        OLED_Printf (0, 0, OLED_8X16, "G9 RC  CH%02d", G9_RF_CH);
        OLED_Printf (0, 16, OLED_8X16, "RF %s  %lus", radio_ok ? "OK" : "ERR",
                     (unsigned long)(ticks / 1000));
        OLED_ShowString (0, 32, "TX OFF", OLED_8X16);
        OLED_ShowString (0, 48, "K10 CONNECT", OLED_8X16);
        OLED_Update ();
    } while (Key_GetNum () != 10);

    while (1) {
        KeyNum = Key_GetNum ();
        AD_LH = AD_GetValue (ADC_Channel_0);
        AD_LV = AD_GetValue (ADC_Channel_1);
        AD_RH = AD_GetValue (ADC_Channel_2);
        AD_RV = AD_GetValue (ADC_Channel_3);

        LH = DataProcess (AD_LH);
        LV = DataProcess (AD_LV);
        RH = DataProcess (AD_RH);
        RV = DataProcess (AD_RV);

        recv_status ();
        key_event (KeyNum);
        if (Flag == 1) {
            Flag = 0;
            NRF24L01_TxPacket[0] = 0x11;
            NRF24L01_TxPacket[1] = LH;
            NRF24L01_TxPacket[2] = LV;
            NRF24L01_TxPacket[3] = RH;
            NRF24L01_TxPacket[4] = RV;
            NRF24L01_TxPacket[5] = KEY;
            NRF24L01_TxPacket[6] = KEY == G9_RC_ZERO ? token : 0;

            SendFlag = NRF24L01_Send ();

            SuccessRatio = CalculateSuccessRatio (SendFlag);

            KEY = 0;
            radio_ok = NRF24L01_ReadReg (NRF24L01_RF_CH) == G9_RF_CH;
        }

        /* Transfer 16 columns per pass so the radio runs between I2C bursts. */
        if (slice == 64 && ticks - draw_ms >= 100) {
            draw_ms = ticks;
            if (page == Normal) draw_status ();
            else show_zero ();
            slice = 0;
        }
        if (slice < 64) {
            OLED_UpdateArea ((slice % 8) * 16, (slice / 8) * 8, 16, 8);
            ++slice;
        }
    }
}

int8_t DataProcess (uint16_t ADValue) {
    int16_t Value;

    Value = ADValue - 2048;

    //-2048 ~ 2047

    if (Value > 100) {
        Value -= 100;
    } else if (Value < -100) {
        Value += 100;
    } else {
        Value = 0;
    }

    //-1948 ~ 1947

    Value = Value * 101 / 1949;

    //-100 ~ 100

    return Value;
}

uint8_t CalculateSuccessRatio (uint8_t SendFlag) {
    static uint8_t SendFlagArray[10];
    static uint8_t p;
    uint8_t i, SuccessCount;

    SendFlagArray[p] = SendFlag;
    p++;
    p %= 10;

    SuccessCount = 0;
    for (i = 0; i < 10; i++) {
        if (SendFlagArray[i] == 1) {
            SuccessCount++;
        }
    }

    return SuccessCount;
}

void TIM1_UP_IRQHandler (void) {
    static uint16_t Count;

    if (TIM_GetITStatus (TIM1, TIM_IT_Update) == SET) {
        ++ticks;
        Key_Tick ();

        if (MessageCount > 0) {
            MessageCount--;
        }

        Count++;
        if (Count >= 100) {
            Count = 0;

            Flag = 1;
        }

        TIM_ClearITPendingBit (TIM1, TIM_IT_Update);
    }
}
