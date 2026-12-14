// config.h : 핀 배치와 설정값을 한곳에 모아 둔 파일
#pragma once
#include <Arduino.h>

// ---------------- 핀 배치 ----------------
// PORTC (A0~A5)
#define SERVO_BIT   PC0   // A0 : 서보 신호 (Timer1 비교 인터럽트로 펄스 생성)
#define POT_CH      1     // A1 : 가변저항 (ADC1)
#define BUZZER_BIT  PC2   // A2 : 수동 부저 (Timer2 비교 인터럽트로 토글)
#define CDS_CH      3     // A3 : 조도센서 (ADC3)
#define NEO_PIN     A4    // A4 : 네오픽셀 DIN
#define TRIG_BIT    PC5   // A5 : 초음파 Trig

// PORTD (D2~D7)
#define BEAT_LED_MASK 0b00111100   // D2~D5 : 박 LED 4개 (Active Low)
#define HUM_DRY_BIT   PD6          // D6 : 습도 LED 건조 (Active Low)
#define HUM_OK_BIT    PD7          // D7 : 습도 LED 적정 (Active Low)

// PORTB (D8~D13)
#define HUM_WET_BIT PB0   // D8  : 습도 LED 습함 (Active Low)
#define RELAY_BIT   PB1   // D9  : 릴레이 IN (점퍼 H : HIGH = ON) -> 통풍구 셔터 모터
#define BTN1_BIT    PB2   // D10 : 버튼1 (박자 수)   PCINT2
#define BTN2_BIT    PB3   // D11 : 버튼2 (시작/정지, 길게=쪼개기)  PCINT3
#define ECHO_PIN    12    // D12 : 초음파 Echo (pulseIn 사용)
#define DHT_BIT     PB5   // D13 : DHT22 DATA

// ---------------- 메트로놈 설정 ----------------
#define BPM_MIN 40
#define BPM_MAX 208
#define SIG_MAX 4          // 한 마디 최대 박 수
#define SUB_MAX 4          // 박 쪼개기 1=없음 2=8분 3=셋잇단 4=16분

#define SERVO_CENTER 90    // 진자가 똑바로 섰을 때 서보 각도
#define SERVO_DIR   -1     // 오른쪽이 +각도면 1, 반대로 달았으면 -1 (실측 : 반대)
#define AMP_SLOW     40    // BPM_MIN 일 때 진폭(도)
#define AMP_FAST     15    // BPM_MAX 일 때 진폭(도)

#define GRAB_THRESHOLD 6   // 정지/잡기 중 : 가변저항 값이 이만큼 변하면 BPM 갱신 (잡기 중이면 놓을 시각 연장)
#define GRAB_START    16   // 재생 중 : 이만큼 변해야 "잡았다"고 판단 (서보 전원 잡음으로 잘못 잡히는 것 방지)
#define RELEASE_MS     1000// 이 시간 동안 안 움직이면 "놓았다"
#define LONG_PRESS_MS  600 // 버튼2 길게 누름 기준

#define HUM_DRY  40        // 이 값 미만이면 건조
#define HUM_WET  60        // 이 값 초과면 습함 -> 통풍구 열기
#define HUM_VENT_CLOSE 55  // 이 값 미만이면 통풍구 닫기 (히스테리시스)
#define VENT_MS  200       // 셔터 90도 회전 시간 (실측값)

#define HAND_CM   10       // 손 감지 거리
#define HAND_FREE_CM 15    // 손을 뗐다고 보는 거리

#define NEO_COUNT 16
// 링은 UNO 5V(USB)에서 전원을 받으므로 밝기 상한을 낮게 (최대 약 120mA)
#define NEO_BRIGHT_MIN 5
#define NEO_BRIGHT_MAX 30  // 실측 : 80 은 눈부심 -> 30 으로 낮춤

// 조도센서 분압 저항이 작아서(10k 대신 약 220옴) 값이 작게 나온다 (실측: 가림 13, 평소 70, 플래시 270).
// -> 실제로 나오는 범위를 밝기 MIN~MAX 로 펼쳐서 사용. RAW 명령으로 실측해서 조정
#define CDS_DARK   15      // 이 값 이하 = 가장 어둡게
#define CDS_BRIGHT 150     // 이 값 이상 = 가장 밝게 (평소 70 이 중간 밝기쯤 되도록)
