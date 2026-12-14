// adc_in.cpp : ADC 변환완료 인터럽트(ADIE)로 가변저항(A1)과 조도센서(A3) 읽기
// loop 에서 adc_start() -> A1 변환 -> ISR: 값 저장, A3 로 바꿔 다시 시작
//                         -> ISR: 값 저장, 끝
#include "config.h"
#include "hw.h"

volatile uint16_t g_adc_pot = 0;
volatile uint16_t g_adc_cds = 0;

void adc_init()
{
    ADMUX  = (1 << REFS0) | POT_CH;                  // 기준전압 AVcc(5V), 채널 A1
    ADCSRA = (1 << ADEN) | (1 << ADIE)               // ADC 켜기, 변환완료 인터럽트 허용
           | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0); // 분주 128 -> 125kHz
}

void adc_start()
{
    if (ADCSRA & (1 << ADSC)) return;                // 아직 변환 중이면 건너뜀
    ADMUX = (1 << REFS0) | POT_CH;
    ADCSRA |= (1 << ADSC);                           // 변환 시작
}

ISR(ADC_vect)
{
    uint16_t v = ADC;                                // ADCL, ADCH 합친 10비트 값
    if ((ADMUX & 0x0F) == POT_CH) {
        g_adc_pot = v;
        ADMUX = (1 << REFS0) | CDS_CH;               // 다음은 A3
        ADCSRA |= (1 << ADSC);
    } else {
        g_adc_cds = v;                               // 두 채널 다 읽음 -> 끝
    }
}
