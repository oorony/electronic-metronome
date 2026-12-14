// servo_t1.cpp : Timer1 로 서보 펄스 만들기 (10차시 방식)
// 주기 20ms 동안
//   COMPA (TCNT1 == OCR1A, 주기 끝)  -> A0 HIGH  (펄스 시작)
//   COMPB (TCNT1 == OCR1B, 펄스 폭)  -> A0 LOW   (펄스 끝)
#include "config.h"
#include "hw.h"

volatile uint8_t g_servo_frame = 0;

// 분주비 8 -> 16MHz / 8 = 2MHz -> 1틱 = 0.5us
// 20ms = 40000틱 -> OCR1A = 39999
void servo_init()
{
    PORTC &= ~(1 << SERVO_BIT);     // LOW 로 시작
    DDRC  |=  (1 << SERVO_BIT);     // A0 출력

    TCCR1A = 0;
    TCCR1B = (1 << WGM12) | (1 << CS11);   // CTC(TOP=OCR1A), 분주 8
    OCR1A  = 39999;
    OCR1B  = 2900 - 1;                     // 약 1.45ms (90도)
    TCNT1  = 0;
    TIMSK1 = (1 << OCIE1A) | (1 << OCIE1B);// 두 비교 인터럽트 허용
}

// 각도 -> 펄스 폭 : 0.5ms + 각도 x 1.9 / 180  (SG90 기준)
void servo_write_deg(float deg)
{
    if (deg < 0) deg = 0;
    if (deg > 180) deg = 180;
    uint16_t us = 500 + (uint16_t)(deg * 1900.0f / 180.0f);
    uint16_t ticks = us * 2 - 1;          // 1틱 = 0.5us
    noInterrupts();                       // 16비트 레지스터는 한 번에 써야 함
    OCR1B = ticks;
    interrupts();
}

ISR(TIMER1_COMPA_vect)
{
    PORTC |= (1 << SERVO_BIT);            // 펄스 시작
}

ISR(TIMER1_COMPB_vect)
{
    PORTC &= ~(1 << SERVO_BIT);           // 펄스 끝
    g_servo_frame++;                      // loop 에게 "지금부터 약 17ms 여유" 알림
}
