// main.cpp : 스마트 연습 메트로놈 - 상태 기계(FSM)와 loop
//
// 상태
//   ST_STOP : 정지. 진자는 가운데, 링은 BPM 게이지
//   ST_RUN  : 재생. 박마다 클릭, 진자 왕복, 링은 현재 박 표시
//   (통풍구) 습하면 릴레이로 모터를 잠깐 돌려 셔터를 90도 회전
//   ST_HOLD : 진자 잡기. 가변저항을 돌리는 동안 진자를 오른쪽 끝에 세워 둠.
//             1초 동안 안 돌리면 놓은 것으로 보고 1박부터 다시 시작
//
// ISR 이 하는 일 (짧게)          loop 가 하는 일 (나머지 전부)
//   TIMER1_COMPA/B : 서보 펄스     박 타이밍, 진자 각도 계산
//   TIMER2_COMPA   : 부저 토글     버튼/가변저항 해석, 센서 읽기
//   ADC_vect       : A1, A3 저장   LED/링/릴레이, UART 송수신
//   PCINT0_vect    : 버튼 엣지
#include <Adafruit_NeoPixel.h>
#include "config.h"
#include "hw.h"

enum State { ST_STOP, ST_RUN, ST_HOLD };

// ---------------- 메트로놈 상태 ----------------
static State    g_state = ST_STOP;
static uint8_t  g_bpm = 120;
static uint8_t  g_sig = 4;               // 한 마디 박 수 1~4
static uint8_t  g_sub = 1;               // 박 쪼개기 1~4
static bool     g_accent[SIG_MAX] = {true, false, false, false};

static int8_t   g_beat = -1;             // 현재 박 번호 0~(sig-1), -1 = 아직 없음
static int8_t   g_side = -1;             // 박 순간 진자가 있는 쪽 (+1 오른쪽, -1 왼쪽)
static uint32_t g_beat_us = 0;           // 마지막 박 시각
static uint32_t g_next_us = 0;           // 다음 박 시각
static uint32_t g_ivl_us = 500000;       // 박 간격
static uint8_t  g_sub_done = 1;          // 이번 박에서 낸 쪼개기 클릭 수
static uint32_t g_release_ms = 0;        // HOLD 를 풀 시각
static bool     g_hold_by_pot = false;   // HOLD 가 가변저항 때문인지 (시작 준비 동작과 구분)
static bool     g_force_st = false;      // GET 명령 -> 상태를 바로 보냄

// ---------------- 입력/센서 ----------------
static int16_t  g_pot_f = 0;             // 필터 거친 가변저항 값
static int16_t  g_pot_sum = 0;           // 가변저항 평균 x 8 (필터 계산용)
static int16_t  g_pot_ref = 0;           // 마지막으로 "움직였다"고 본 값
static int16_t  g_hum10 = -1, g_temp10 = 0;
static bool     g_vent_open = false;     // 통풍구 상태 (켤 때는 닫힘으로 가정)
static uint8_t  g_vent_mode = 2;         // 0=수동 닫기 1=수동 열기 2=자동(습도)
static bool     g_relay_on = false;
static uint32_t g_relay_off_ms = 0;
static uint16_t g_vent_ms = VENT_MS;     // 셔터 회전 시간 (VMS 명령으로 바꿔 보며 조정)

// ---------------- 테스트 명령 (시연 전 점검용, 나중에 지워도 됨) ----------------
#define TEST_MS 3000                      // 테스트 표시 유지 시간
static uint32_t g_test_until = 0;
static bool     g_test_was = false;
static int16_t  g_test_servo = -1;        // SRV : 서보 각도 (-1 = 없음)
static int16_t  g_test_led = -1;          // LED : 7비트 (bit0~3 박 LED, bit4 건조, bit5 적정, bit6 습함)
static int8_t   g_test_neo = -1;          // NEO : 0 빨강 1 초록 2 파랑 3 흰색
static bool     g_send_raw = false;       // RAW : 센서 원본값 바로 보내기
static bool test_on() { return (int32_t)(g_test_until - millis()) > 0; }
static uint8_t  g_hand_cnt = 0;
static bool     g_hand_armed = true;
static uint16_t g_dist_cm = 999;        // 마지막 초음파 거리 (ENV 에 실어 보냄)

// ---------------- 출력 ----------------
static Adafruit_NeoPixel ring(NEO_COUNT, NEO_PIN, NEO_GRBW + NEO_KHZ800);
static bool     g_ring_dirty = true;
static bool     g_ring_flash = false;    // 박 직후 밝게 -> 120ms 뒤 어둡게
static uint8_t  g_ring_bright = 0;       // 지금 링에 적용된 밝기
static float    g_servo_deg = SERVO_CENTER;

// =====================================================================
// 계산 도우미
// =====================================================================
static float amplitude(uint8_t bpm)      // 빠를수록 진폭을 줄인다 (서보 속도 한계)
{
    return AMP_SLOW - (float)(bpm - BPM_MIN) * (AMP_SLOW - AMP_FAST) / (BPM_MAX - BPM_MIN);
}

static uint8_t pot_to_bpm(int16_t v)
{
    return BPM_MIN + (uint32_t)v * (BPM_MAX - BPM_MIN) / 1023;
}

static void reset_accent()
{
    for (uint8_t i = 0; i < SIG_MAX; i++) g_accent[i] = (i == 0);
}

static bool parse_int(const char *s, int16_t *out)   // 숫자만 있는지 검사
{
    if (!*s) return false;
    int16_t v = 0;
    for (; *s; s++) {
        if (*s < '0' || *s > '9') return false;
        v = v * 10 + (*s - '0');
        if (v > 9999) return false;
    }
    *out = v;
    return true;
}

// =====================================================================
// 상태 전환
// =====================================================================
// 진자를 오른쪽 끝으로 보내 놓고, delay_ms 뒤에 1박부터 시작
static void hold_then_start(uint16_t delay_ms, bool by_pot)
{
    if (by_pot && !g_hold_by_pot) proto_send("HOLD,1");
    g_state = ST_HOLD;
    g_hold_by_pot = by_pot;
    g_release_ms = millis() + delay_ms;
    g_ring_dirty = true;
}

static void metro_start()
{
    if (g_state != ST_STOP) return;
    hold_then_start(300, false);         // 0.3초 동안 오른쪽 끝으로 이동 후 시작
}

static void metro_stop()
{
    if (g_state == ST_STOP) return;
    if (g_hold_by_pot) proto_send("HOLD,0");
    g_state = ST_STOP;
    g_hold_by_pot = false;
    g_ring_dirty = true;
}

static void release_hold()               // HOLD -> RUN, 지금 바로 1박
{
    if (g_hold_by_pot) proto_send("HOLD,0");
    g_hold_by_pot = false;
    g_state = ST_RUN;
    g_beat = -1;
    g_side = -1;                         // 첫 박에서 뒤집혀 +1(오른쪽)이 됨
    g_next_us = micros();
}

// =====================================================================
// PC 명령 처리 (proto.cpp 가 호출)  0=ACK 1=모르는 명령 2=범위 오류
// =====================================================================
uint8_t handle_command(const char *cmd, const char *arg)
{
    int16_t v;
    if (!strcmp(cmd, "PING"))  return 0;
    if (!strcmp(cmd, "START")) { metro_start(); return 0; }
    if (!strcmp(cmd, "STOP"))  { metro_stop();  return 0; }
    if (!strcmp(cmd, "GET"))   { g_force_st = true; return 0; }   // ACK 뒤에 ST 를 보냄
    if (!strcmp(cmd, "BPM")) {
        if (!parse_int(arg, &v) || v < BPM_MIN || v > BPM_MAX) return 2;
        g_bpm = v; g_ring_dirty = true;
        return 0;
    }
    if (!strcmp(cmd, "SIG")) {
        if (!parse_int(arg, &v) || v < 1 || v > SIG_MAX) return 2;
        g_sig = v; reset_accent(); g_beat = -1;
        return 0;
    }
    if (!strcmp(cmd, "SUB")) {
        if (!parse_int(arg, &v) || v < 1 || v > SUB_MAX) return 2;
        g_sub = v;
        return 0;
    }
    if (!strcmp(cmd, "VENT")) {            // VENT,0 닫기  VENT,1 열기  VENT,2 자동
        if (!parse_int(arg, &v) || v > 2) return 2;
        g_vent_mode = v;
        return 0;
    }
    // ---- 테스트 명령 ----
    if (!strcmp(cmd, "SRV")) {             // SRV,각도  정지 상태에서만
        if (!parse_int(arg, &v) || v > 180) return 2;
        if (g_state != ST_STOP) return 3;
        g_test_servo = v; g_test_until = millis() + TEST_MS;
        return 0;
    }
    if (!strcmp(cmd, "LED")) {             // LED,마스크 0~127
        if (!parse_int(arg, &v) || v > 127) return 2;
        g_test_led = v; g_test_until = millis() + TEST_MS;
        return 0;
    }
    if (!strcmp(cmd, "NEO")) {             // NEO,색 0~3
        if (!parse_int(arg, &v) || v > 3) return 2;
        g_test_neo = v; g_test_until = millis() + TEST_MS; g_ring_dirty = true;
        return 0;
    }
    if (!strcmp(cmd, "BEEP")) {            // BEEP,주파수 100~5000
        if (!parse_int(arg, &v) || v < 100) return 2;
        buzzer_beep(v, 200);
        return 0;
    }
    if (!strcmp(cmd, "MOT")) {             // MOT,ms  모터만 잠깐 돌리기 (열림/닫힘 상태는 안 바뀜)
        if (!parse_int(arg, &v) || v < 20 || v > 999) return 2;
        if (g_relay_on) return 3;
        PORTB |= (1 << RELAY_BIT); g_relay_on = true; g_relay_off_ms = millis() + v;
        return 0;
    }
    if (!strcmp(cmd, "VMS")) {             // VMS,ms  셔터 90도 회전 시간 설정
        if (!parse_int(arg, &v) || v < 50 || v > 999) return 2;
        g_vent_ms = v;
        return 0;
    }
    if (!strcmp(cmd, "RAW")) { g_send_raw = true; return 0; }
    if (!strcmp(cmd, "TEST")) {            // TEST,0  테스트 표시 끄기
        g_test_until = millis(); return 0;
    }
    if (!strcmp(cmd, "ACC")) {             // 예) ACC,1010  (길이 = 박 수)
        if (strlen(arg) != g_sig) return 2;
        for (uint8_t i = 0; i < g_sig; i++) if (arg[i] != '0' && arg[i] != '1') return 2;
        for (uint8_t i = 0; i < g_sig; i++) g_accent[i] = (arg[i] == '1');
        return 0;
    }
    return 1;
}

// =====================================================================
// 입력 처리
// =====================================================================
static void read_pot()
{
    noInterrupts();
    int16_t raw = g_adc_pot;               // ISR 이 쓰는 16비트 변수는 인터럽트 끄고 읽기
    interrupts();
    // 평균 필터 (잡음 줄이기, 새 값은 1/8 만 반영). 합계(x8)로 저장해서 버림 오차를 없앰
    g_pot_sum += raw - g_pot_sum / 8;
    g_pot_f = g_pot_sum / 8;

    int16_t d = abs(g_pot_f - g_pot_ref);
    // 재생 중에는 크게 돌려야 잡기 시작. 서보가 움직일 때 생기는 전원 잡음으로
    // 값이 조금 튀어도 "잡았다"로 오해해서 진자가 멈추는 것을 막는다
    if (g_state == ST_RUN) {
        if (d < GRAB_START) return;
    } else if (d < GRAB_THRESHOLD) return;

    g_pot_ref = g_pot_f;                   // 돌리고 있다!
    g_bpm = pot_to_bpm(g_pot_f);
    g_ring_dirty = true;
    if (g_state == ST_RUN || (g_state == ST_HOLD && g_hold_by_pot)) {
        hold_then_start(RELEASE_MS, true); // 잡기 시작, 또는 놓을 시각 연장
    }
}

static void read_buttons()
{
    uint8_t e1 = btn1_event();
    if (e1) {                              // 버튼1 : 박 수 1 -> 2 -> 3 -> 4 -> 1
        g_sig = g_sig % SIG_MAX + 1;
        reset_accent();
        g_beat = -1;
        g_ring_dirty = true;
    }
    uint8_t e2 = btn2_event();
    if (e2 == 1) {                         // 버튼2 짧게 : 시작/정지
        if (g_state == ST_STOP) metro_start(); else metro_stop();
    } else if (e2 == 2) {                  // 버튼2 길게 : 박 쪼개기
        g_sub = g_sub % SUB_MAX + 1;
    }
}

// 다음 박까지 ms 이상 여유가 있는지 (오래 걸리는 작업 전에 확인)
static bool beat_far(uint32_t ms)
{
    if (g_state != ST_RUN) return true;
    return (int32_t)(g_next_us - micros()) > (int32_t)(ms * 1000);
}

static void read_hand()                    // 초음파 손 제스처 : 손을 대면 시작/정지
{
    PORTC |=  (1 << TRIG_BIT);
    delayMicroseconds(10);                 // Trig 10us HIGH
    PORTC &= ~(1 << TRIG_BIT);
    // 일부 HC-SR04 는 Trig 뒤 Echo 가 2ms 넘게 늦게 올라옴 -> 넉넉히 기다림 (약 1m)
    uint32_t t = pulseIn(ECHO_PIN, HIGH, 12000);
    uint16_t cm = t ? t / 58 : 999;               // 시간(us) / 58 = 거리(cm)
    g_dist_cm = cm;

    if (cm < HAND_CM) {
        if (g_hand_armed && ++g_hand_cnt >= 3) {   // 0.3초 연속 감지
            g_hand_armed = false;
            g_hand_cnt = 0;
            proto_send("HAND");
            if (g_state == ST_STOP) metro_start(); else metro_stop();
        }
    } else {
        g_hand_cnt = 0;
        if (cm > HAND_FREE_CM) g_hand_armed = true; // 손을 치워야 다음 제스처
    }
}

// =====================================================================
// 박 엔진
// =====================================================================
static void beat_engine()
{
    uint32_t now = micros();

    if (g_state == ST_HOLD) {
        if ((int32_t)(millis() - g_release_ms) >= 0) release_hold();
        else return;
    }
    if (g_state != ST_RUN) return;

    if ((int32_t)(now - g_next_us) >= 0) {           // 박 시각 도착
        g_ivl_us  = 60000000UL / g_bpm;
        g_beat_us = g_next_us;
        g_next_us += g_ivl_us;                       // 이전 박 + 간격 (밀림 누적 없음)
        if ((int32_t)(now - g_next_us) >= 0) g_next_us = now + g_ivl_us; // 너무 밀렸으면 다시 맞춤
        g_beat = (g_beat + 1) % g_sig;
        g_side = -g_side;
        g_sub_done = 1;

        buzzer_beep(g_accent[g_beat] ? 2000 : 1000, 30);
        char b[16];
        snprintf(b, sizeof(b), "BEAT,%d,%d", g_beat + 1, g_sig);
        proto_send(b);
        g_ring_flash = true;
        g_ring_dirty = true;
        return;
    }

    // 박 쪼개기 클릭 : 박 간격을 sub 등분한 자리마다
    if (g_sub > 1 && g_sub_done < g_sub) {
        uint32_t at = g_beat_us + g_ivl_us * g_sub_done / g_sub;
        if ((int32_t)(now - at) >= 0) {
            buzzer_beep(800, 15);
            g_sub_done++;
        }
    }
    // 박 120ms 뒤 링을 어둡게
    if (g_ring_flash && now - g_beat_us > 120000UL) {
        g_ring_flash = false;
        g_ring_dirty = true;
    }
}

// =====================================================================
// 출력
// =====================================================================
static float servo_target()
{
    float a = amplitude(g_bpm);
    if (g_state == ST_STOP && test_on() && g_test_servo >= 0) return g_test_servo;
    if (g_state == ST_HOLD) return SERVO_CENTER + SERVO_DIR * a;     // 오른쪽 끝에 세움
    if (g_state == ST_STOP) return SERVO_CENTER;
    // RUN : 박 순간 g_side 끝 -> 다음 박에 반대쪽 끝.  cos 로 끝에서 느려지게
    float p = (float)(micros() - g_beat_us) / g_ivl_us;
    if (p > 1) p = 1;
    return SERVO_CENTER + SERVO_DIR * g_side * a * cos(PI * p);
}

static void update_servo()                 // 20ms 마다 (펄스 끝난 직후) 호출
{
    float t = servo_target();
    float step = (g_state == ST_RUN) ? 12 : 4;     // 한 프레임 최대 이동 각도
    if (t > g_servo_deg + step) t = g_servo_deg + step;
    if (t < g_servo_deg - step) t = g_servo_deg - step;
    g_servo_deg = t;
    servo_write_deg(t);
}

static uint32_t zone_color(uint8_t bpm, uint8_t div)   // 빠르기 구간별 색
{
    uint8_t r, g, b;
    if      (bpm < 60)  { r = 40;  g = 80;  b = 255; }  // Largo
    else if (bpm < 76)  { r = 0;   g = 160; b = 255; }  // Adagio
    else if (bpm < 108) { r = 0;   g = 255; b = 120; }  // Andante
    else if (bpm < 120) { r = 150; g = 255; b = 0;   }  // Moderato
    else if (bpm < 168) { r = 255; g = 150; b = 0;   }  // Allegro
    else                { r = 255; g = 30;  b = 0;   }  // Presto
    return ring.Color(r / div, g / div, b / div, 0);
}

// 조도 평균값. 링 자신의 빛(박마다 밝게/어둡게)이 조도센서에 들어가 밝기가 계속
// 오르내리는(떨림) 것을 막으려고 천천히 따라가게 한다 (10ms 마다 새 값 1/16 반영)
// 정수 나눗셈 버림 때문에 (f*15+raw)/16 은 값이 올라갈 때 raw 보다 최대 15 아래에서 멈춘다.
// -> 평균값의 16배(합계)를 저장해 두고 꺼낼 때만 16 으로 나눈다 (버림 오차가 1 이하)
static int16_t g_cds_sum = -1;             // 조도 평균 x 16  (최대 1023 x 16 = 16368)
static int16_t g_cds_f = 0;                // 조도 평균
static void read_cds()
{
    noInterrupts();
    int16_t raw = g_adc_cds;               // ISR 이 쓰는 16비트 변수는 인터럽트 끄고 읽기
    interrupts();
    if (g_cds_sum < 0) g_cds_sum = raw * 16;            // 처음 한 번은 그대로
    else g_cds_sum += raw - g_cds_sum / 16;             // 새 값 1/16 반영
    g_cds_f = g_cds_sum / 16;
}

static uint8_t ring_brightness()           // 조도값 CDS_DARK~CDS_BRIGHT -> 링 밝기 MIN~MAX
{
    int16_t cds = constrain(g_cds_f, CDS_DARK, CDS_BRIGHT);          // 범위를 벗어난 값은 끝값으로
    return map(cds, CDS_DARK, CDS_BRIGHT, NEO_BRIGHT_MIN, NEO_BRIGHT_MAX);   // 밝은 방 = 밝게
}

static void update_ring()                  // 네오픽셀은 show() 동안 인터럽트가 꺼짐 -> 서보 펄스 사이에만
{
    ring.setBrightness(g_ring_bright = ring_brightness());
    ring.clear();

    if (test_on() && g_test_neo >= 0) {    // 테스트 : 링 전체 한 색
        static const uint8_t C[4][4] = {{255,0,0,0},{0,255,0,0},{0,0,255,0},{0,0,0,255}};
        for (uint8_t i = 0; i < NEO_COUNT; i++)
            ring.setPixelColor(i, ring.Color(C[g_test_neo][0], C[g_test_neo][1], C[g_test_neo][2], C[g_test_neo][3]));
    } else if (g_state == ST_RUN) {
        uint8_t a = g_beat * NEO_COUNT / g_sig;
        uint8_t b = (g_beat + 1) * NEO_COUNT / g_sig;
        uint8_t div = g_ring_flash ? 1 : 4;
        uint32_t c = g_accent[g_beat] ? ring.Color(255 / div, 40 / div, 20 / div, 0)
                                      : ring.Color(0, 200 / div, 140 / div, 0);
        for (uint8_t i = a; i < b; i++) ring.setPixelColor(i, c);
    } else {                               // STOP / HOLD : BPM 게이지
        uint8_t n = 1 + (uint16_t)(g_bpm - BPM_MIN) * (NEO_COUNT - 1) / (BPM_MAX - BPM_MIN);
        uint32_t c = zone_color(g_bpm, g_state == ST_HOLD ? 1 : 3);
        for (uint8_t i = 0; i < n; i++) ring.setPixelColor(i, c);
    }
    ring.show();
}

static void update_leds()
{
    if (test_on() && g_test_led >= 0) {    // 테스트 : 마스크대로 켜기 (Active Low)
        uint8_t m = g_test_led;
        PORTD = (PORTD & ~BEAT_LED_MASK) | (~((m & 0x0F) << 2) & BEAT_LED_MASK);
        if (m & 0x10) PORTD &= ~(1 << HUM_DRY_BIT); else PORTD |= (1 << HUM_DRY_BIT);
        if (m & 0x20) PORTD &= ~(1 << HUM_OK_BIT);  else PORTD |= (1 << HUM_OK_BIT);
        if (m & 0x40) PORTB &= ~(1 << HUM_WET_BIT); else PORTB |= (1 << HUM_WET_BIT);
        return;
    }
    // 박 LED (D2~D5, Active Low : 0 이 켜짐)
    uint8_t on = 0;
    if (g_state == ST_RUN && g_beat >= 0) on = 1 << g_beat;    // 현재 박 하나
    else if (g_state == ST_STOP) on = (1 << g_sig) - 1;        // 정지 중엔 박 수만큼
    PORTD = (PORTD & ~BEAT_LED_MASK) | (~(on << 2) & BEAT_LED_MASK);

    // 습도 LED (Active Low)
    bool dry = false, ok = false, wet = false;
    if (g_hum10 >= 0) {
        if (g_hum10 < HUM_DRY * 10) dry = true;
        else if (g_hum10 > HUM_WET * 10) wet = true;
        else ok = true;
    }
    if (dry) PORTD &= ~(1 << HUM_DRY_BIT); else PORTD |= (1 << HUM_DRY_BIT);
    if (ok)  PORTD &= ~(1 << HUM_OK_BIT);  else PORTD |= (1 << HUM_OK_BIT);
    if (wet) PORTB &= ~(1 << HUM_WET_BIT); else PORTB |= (1 << HUM_WET_BIT);


}

// 통풍구 셔터 : 릴레이를 VENT_MS 동안만 켜서 원판을 90도 돌림 -> 열림/닫힘이 바뀜
static void vent_move()
{
    PORTB |= (1 << RELAY_BIT);             // 모터 ON
    g_relay_on = true;
    g_relay_off_ms = millis() + g_vent_ms;
    g_vent_open = !g_vent_open;
    proto_send(g_vent_open ? "VENT,1" : "VENT,0");
}

static void update_vent()
{
    if (g_relay_on) {                      // 도는 중 -> 시간 되면 끄기
        if ((int32_t)(millis() - g_relay_off_ms) >= 0) {
            PORTB &= ~(1 << RELAY_BIT);
            g_relay_on = false;
        }
        return;
    }
    bool want = g_vent_open;
    if (g_vent_mode == 0) want = false;
    else if (g_vent_mode == 1) want = true;
    else if (g_state == ST_STOP && g_hum10 >= 0) {   // 자동 : 정지 중에만 (연습 중 딸깍 소리 방지)
        if (g_hum10 > HUM_WET * 10) want = true;
        else if (g_hum10 < HUM_VENT_CLOSE * 10) want = false;
    }
    if (want != g_vent_open) vent_move();
}

static void send_status(bool force)        // 상태가 바뀌면 ST 패킷
{
    static uint8_t last[5] = {255, 0, 0, 0, 0};
    uint8_t now[5] = {(uint8_t)g_state, g_bpm, g_sig, g_sub, g_vent_open};
    if (!force && !memcmp(now, last, 5)) return;
    // 9600bps 에서 ST 한 개가 약 23ms 걸린다. 가변저항을 돌릴 때마다 보내면 송신 버퍼가 차서
    // loop 가 멈추고 서보 갱신이 펄스 도중에 실행될 수 있음 -> 100ms 에 한 번만 보냄
    static uint32_t t_sent = 0;
    if (!force && millis() - t_sent < 100) return;
    t_sent = millis();
    memcpy(last, now, 5);
    const char *s = g_state == ST_RUN ? "RUN" : g_state == ST_HOLD ? "HOLD" : "STOP";
    char b[24];
    snprintf(b, sizeof(b), "ST,%s,%d,%d,%d", s, g_bpm, g_sig, g_sub);
    proto_send(b);
}

// =====================================================================
void setup()
{
    // Active Low LED : 먼저 HIGH(꺼짐)로 만들고 나서 출력으로
    PORTD |= BEAT_LED_MASK | (1 << HUM_DRY_BIT) | (1 << HUM_OK_BIT);
    DDRD  |= BEAT_LED_MASK | (1 << HUM_DRY_BIT) | (1 << HUM_OK_BIT);
    PORTB |= (1 << HUM_WET_BIT);
    DDRB  |= (1 << HUM_WET_BIT);
    // 릴레이 : 출력으로 바꾸기 전에 OFF(LOW) 먼저 (12차시)
    PORTB &= ~(1 << RELAY_BIT);
    DDRB  |=  (1 << RELAY_BIT);
    // 초음파
    DDRC  |= (1 << TRIG_BIT);
    pinMode(ECHO_PIN, INPUT);

    proto_init();
    noInterrupts();
    servo_init();
    buzzer_init();
    adc_init();
    buttons_init();
    interrupts();

    ring.begin();
    ring.show();

    // 처음 가변저항 위치를 기준으로 (켜자마자 "잡기"로 오해하지 않게)
    adc_start();
    delay(5);
    g_pot_f = g_pot_ref = g_adc_pot;
    g_pot_sum = g_pot_f * 8;
    g_bpm = pot_to_bpm(g_pot_f);

    proto_send("HELLO,METRO,1");
    send_status(true);
}

void loop()
{
    static uint32_t t_adc = 0, t_hand = 0, t_dht = 0, t_hb = 0;
    static uint8_t  last_frame = 0;
    uint32_t ms = millis();

    proto_poll();
    if (ms - t_adc >= 10) { t_adc = ms; read_pot(); read_cds(); adc_start(); }
    read_buttons();
    beat_engine();

    // 서보 펄스가 막 끝났다 -> 다음 펄스까지 약 17ms 여유
    if (g_servo_frame != last_frame) {
        last_frame = g_servo_frame;
        update_servo();
        // 방 밝기가 눈에 띄게 변했으면 링을 다시 그림 (정지 중에도 바로 반응)
        if (abs((int16_t)ring_brightness() - g_ring_bright) >= 2) g_ring_dirty = true;

        if (g_ring_dirty && !buzzer_busy()) {           // 클릭 소리 끝난 뒤에 링 갱신
            g_ring_dirty = false;
            update_ring();
        } else if (ms - t_dht >= 2000 && beat_far(15) && !buzzer_busy()) {
            t_dht = ms;                                 // DHT22 는 2초 이상 간격
            int16_t h, t;
            if (dht22_read(&h, &t)) {
                g_hum10 = h; g_temp10 = t;
                noInterrupts();
                uint16_t cds = g_adc_cds;
                interrupts();
                char b[40];
                snprintf(b, sizeof(b), "ENV,%d,%d,%u,%d,%u", h, t, cds, g_vent_open, g_dist_cm);
                proto_send(b);
            } else proto_send("ERR,DHT");
        } else if (ms - t_hand >= 100 && beat_far(20)) {
            t_hand = ms;
            read_hand();
        }
    }

    bool t = test_on();                                 // 테스트가 끝나면 원래 화면으로
    if (g_test_was && !t) { g_test_servo = -1; g_test_led = -1; g_test_neo = -1; g_ring_dirty = true; }
    g_test_was = t;
    if (g_send_raw) {                                   // RAW,가변저항,조도,거리,습도x10
        g_send_raw = false;
        noInterrupts(); uint16_t pot = g_adc_pot, cds = g_adc_cds; interrupts();
        char b[40];
        snprintf(b, sizeof(b), "RAW,%u,%u,%u,%d", pot, cds, g_dist_cm, g_hum10);
        proto_send(b);
    }

    update_leds();
    update_vent();
    send_status(g_force_st);
    g_force_st = false;

    if (ms - t_hb >= 1000) {                            // 1초마다 살아 있다고 알림
        t_hb = ms;
        char b[16];
        snprintf(b, sizeof(b), "HB,%lu", ms / 1000);
        proto_send(b);
    }
}
