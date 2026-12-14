// dht22.cpp : DHT22 단선(Single-bus) 통신 직접 구현 (8차시 타이밍 표)
//  1) MCU 가 1ms 이상 LOW -> 놓음(입력+풀업)
//  2) 센서 응답 LOW 80us, HIGH 80us
//  3) 비트마다 LOW 50us 뒤 HIGH : 26~28us 면 0, 70us 면 1
//  4) 40비트 = 습도16 + 온도16 + 체크섬8
// 인터럽트는 끄지 않는다. 다른 ISR 때문에 몇 us 밀려도 0/1 경계(약 48us)와는
// 차이가 크고, 잘못 받으면 체크섬에서 걸러져서 다음 측정 때 다시 읽는다.
#include "config.h"
#include "hw.h"

#define DHT_HIGH() (PINB & (1 << DHT_BIT))

// 핀이 level 인 동안 기다리고, 걸린 시간(us)을 돌려줌. 시간 초과면 0
static uint16_t wait_while(uint8_t level, uint16_t timeout_us)
{
    uint32_t t0 = micros();
    while ((DHT_HIGH() ? 1 : 0) == level) {
        if (micros() - t0 > timeout_us) return 0;
    }
    return (uint16_t)(micros() - t0);
}

bool dht22_read(int16_t *hum10, int16_t *temp10)
{
    uint8_t d[5] = {0, 0, 0, 0, 0};

    // 1) 시작 신호
    PORTB &= ~(1 << DHT_BIT);
    DDRB  |=  (1 << DHT_BIT);          // 출력 LOW
    delay(2);                          // 1ms 이상
    DDRB  &= ~(1 << DHT_BIT);          // 입력으로 놓기
    PORTB |=  (1 << DHT_BIT);          // 내부 풀업 (모듈에 풀업 있으면 없어도 됨)

    // 2) 응답 : HIGH(20~40us) -> LOW 80us -> HIGH 80us
    if (!wait_while(1, 100)) return false;
    if (!wait_while(0, 100)) return false;
    if (!wait_while(1, 100)) return false;

    // 3) 40비트
    for (uint8_t i = 0; i < 40; i++) {
        if (!wait_while(0, 80)) return false;          // 비트 앞 LOW 50us
        uint16_t high = wait_while(1, 100);            // HIGH 길이 측정
        if (!high) return false;
        d[i / 8] <<= 1;
        if (high > 48) d[i / 8] |= 1;                  // 70us 쪽이면 1
    }

    // 4) 체크섬 = 앞 4바이트 합의 하위 8비트
    if ((uint8_t)(d[0] + d[1] + d[2] + d[3]) != d[4]) return false;

    *hum10 = (d[0] << 8) | d[1];
    int16_t t = ((d[2] & 0x7F) << 8) | d[3];
    if (d[2] & 0x80) t = -t;                           // 최상위 비트 1 = 영하
    *temp10 = t;
    return true;
}
