// hw.h : 하드웨어 모듈 함수 선언 (각 .cpp 파일에 구현)
#pragma once
#include <Arduino.h>

// servo_t1.cpp  - Timer1 CTC 20ms, COMPA=HIGH, COMPB=LOW
void servo_init();
void servo_write_deg(float deg);        // 0~180도
extern volatile uint8_t g_servo_frame;  // 펄스가 끝날 때마다 1 증가

// buzzer_t2.cpp - Timer2 CTC, 비교 인터럽트에서 A2 토글
void buzzer_init();
void buzzer_beep(uint16_t freq, uint16_t ms);
bool buzzer_busy();

// adc_in.cpp    - ADC 변환완료 인터럽트로 A1, A3 차례로 읽기
void adc_init();
void adc_start();                       // A1 -> A3 변환 한 번 시작
extern volatile uint16_t g_adc_pot;
extern volatile uint16_t g_adc_cds;

// buttons.cpp   - PCINT0 그룹(D10, D11) 핀 변화 인터럽트
void buttons_init();
// 버튼 이벤트 : 0=없음 1=짧게 2=길게
uint8_t btn1_event();
uint8_t btn2_event();

// dht22.cpp     - 단선 통신으로 40비트 읽기
// 성공 true. hum10, temp10 은 10배 값 (65.2% -> 652)
bool dht22_read(int16_t *hum10, int16_t *temp10);

// proto.cpp     - UART 패킷 <BODY*CS>
void proto_init();
void proto_poll();                      // 수신 바이트 처리 (loop에서 계속 호출)
void proto_send(const char *body);      // 체크섬 붙여서 전송
