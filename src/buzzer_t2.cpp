// buzzer_t2.cpp : Timer2 CTC 비교 인터럽트로 수동 부저 소리 내기
// 인터럽트가 올 때마다 A2 를 뒤집는다 -> 두 번 뒤집으면 한 주기
// 주파수 f 를 내려면 1초에 2f 번 토글
#include "config.h"
#include "hw.h"

static volatile uint16_t s_toggles = 0;   // 남은 토글 횟수 (0 이 되면 소리 끝)

void buzzer_init()
{
    PORTC &= ~(1 << BUZZER_BIT);
    DDRC  |=  (1 << BUZZER_BIT);          // A2 출력

    TCCR2A = (1 << WGM21);                // CTC (TOP = OCR2A)
    TCCR2B = (1 << CS22);                 // 분주 64 -> 250kHz (1틱 4us)
    TIMSK2 = 0;                           // 소리 낼 때만 인터럽트 켬
}

// OCR2A = 250000 / (2 x f) - 1
//   2000Hz -> 61,  1000Hz -> 124,  1500Hz -> 82  (8비트 안에 들어감)
void buzzer_beep(uint16_t freq, uint16_t ms)
{
    uint32_t ocr = 250000UL / (2UL * freq) - 1;
    if (ocr > 255) ocr = 255;
    noInterrupts();
    OCR2A = (uint8_t)ocr;
    TCNT2 = 0;
    s_toggles = (uint32_t)freq * 2 * ms / 1000;
    TIFR2  = (1 << OCF2A);                // 남아 있던 플래그 지우기 (1을 써서 지움)
    TIMSK2 = (1 << OCIE2A);               // 비교 인터럽트 켜기
    interrupts();
}

bool buzzer_busy()
{
    return TIMSK2 & (1 << OCIE2A);
}

ISR(TIMER2_COMPA_vect)
{
    PINC = (1 << BUZZER_BIT);             // PINx 에 1 쓰기 = 그 핀 토글
    if (--s_toggles == 0) {
        TIMSK2 &= ~(1 << OCIE2A);         // 인터럽트 끄기
        PORTC  &= ~(1 << BUZZER_BIT);     // LOW 로 끝내기
    }
}
