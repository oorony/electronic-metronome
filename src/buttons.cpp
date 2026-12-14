// buttons.cpp : 버튼 2개를 PCINT0 그룹 핀 변화 인터럽트로 처리 (3차시 방식)
// D10 = PB2 = PCINT2,  D11 = PB3 = PCINT3   (둘 다 PCINT0_vect 하나로 들어옴)
// 버튼은 GND 로 연결, 내부 풀업 -> 누르면 0 (Active Low)
#include "config.h"
#include "hw.h"

#define DEBOUNCE_MS 30

static volatile uint8_t  s_prev = 0xFF;          // 이전 PINB 값
static volatile uint32_t s_down_ms[2];           // 눌린 시각
static volatile uint32_t s_last_ms[2];           // 마지막 엣지 시각 (디바운스용)
static volatile uint8_t  s_event[2];             // 0=없음 1=짧게 2=길게

void buttons_init()
{
    DDRB  &= ~((1 << BTN1_BIT) | (1 << BTN2_BIT));   // 입력
    PORTB |=  ((1 << BTN1_BIT) | (1 << BTN2_BIT));   // 내부 풀업
    s_prev = PINB;

    PCMSK0 |= (1 << PCINT2) | (1 << PCINT3);         // D10, D11 만 감시
    PCIFR   = (1 << PCIF0);                          // 남은 플래그 지우기
    PCICR  |= (1 << PCIE0);                          // PCINT0 그룹 허용
}

static void handle(uint8_t i, uint8_t bit, uint8_t now, uint8_t changed, uint32_t t)
{
    if (!(changed & (1 << bit))) return;
    if (t - s_last_ms[i] < DEBOUNCE_MS) return;     // 채터링 무시
    s_last_ms[i] = t;

    if (!(now & (1 << bit))) {                      // 1 -> 0 : 눌림
        s_down_ms[i] = t;
    } else {                                        // 0 -> 1 : 뗌
        s_event[i] = (t - s_down_ms[i] >= LONG_PRESS_MS) ? 2 : 1;
    }
}

ISR(PCINT0_vect)
{
    uint8_t now = PINB;
    uint8_t changed = now ^ s_prev;                 // 바뀐 비트만 1
    s_prev = now;
    uint32_t t = millis();
    handle(0, BTN1_BIT, now, changed, t);
    handle(1, BTN2_BIT, now, changed, t);
}

static uint8_t take(uint8_t i)
{
    noInterrupts();
    uint8_t e = s_event[i];
    s_event[i] = 0;
    interrupts();
    return e;
}

uint8_t btn1_event() { return take(0); }
uint8_t btn2_event() { return take(1); }
