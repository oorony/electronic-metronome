// proto.cpp : UART 프로토콜  <BODY*CS>
//   BODY = 명령,값,...   (ASCII)
//   CS   = BODY 의 모든 글자를 XOR 한 값 (16진수 2자리)
//   예)  <BPM,120*4E>
// 수신은 FSM(상태 기계)으로 한 글자씩 처리 (4차시 FSM for Rx 방식)
#include "config.h"
#include "hw.h"

#define BODY_MAX 24

// main.cpp 에 있는 명령 처리 함수 (명령, 인자 문자열 -> 응답 코드)
//   0 = 성공 ACK,  1 = 모르는 명령,  2 = 값 범위 오류,  3 = 지금은 못 함 (BUSY)
uint8_t handle_command(const char *cmd, const char *arg);

enum RxState { WAIT_STX, BODY, CS_HI, CS_LO, WAIT_ETX };

static RxState  s_state = WAIT_STX;
static char     s_body[BODY_MAX + 1];
static uint8_t  s_len = 0;
static uint8_t  s_xor = 0;
static uint8_t  s_cs  = 0;

static int8_t hexval(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

void proto_init()
{
    Serial.begin(9600);                  // 9600bps, 8N1
}

void proto_send(const char *body)
{
    uint8_t cs = 0;
    for (const char *p = body; *p; p++) cs ^= *p;
    char tail[6];
    snprintf(tail, sizeof(tail), "*%02X>", cs);
    Serial.write('<');
    Serial.print(body);
    Serial.println(tail);                // 줄바꿈은 사람이 볼 때 편하라고 붙임 (PC 는 무시)
}

static void nak(const char *why)
{
    char b[16];
    snprintf(b, sizeof(b), "NAK,%s", why);
    proto_send(b);
}

static void dispatch()
{
    s_body[s_len] = 0;
    // "BPM,120" -> cmd="BPM", arg="120"
    char *arg = strchr(s_body, ',');
    if (arg) *arg++ = 0;
    else arg = s_body + s_len;           // 인자 없음 -> 빈 문자열

    uint8_t r = handle_command(s_body, arg);
    if (r == 0) {
        char b[BODY_MAX + 8];
        snprintf(b, sizeof(b), "ACK,%s", s_body);
        proto_send(b);
    } else if (r == 1) nak("CMD");
    else if (r == 3) nak("BUSY");
    else nak("RANGE");
}

void proto_poll()
{
    while (Serial.available()) {
        char c = Serial.read();

        if (c == '<') {                  // 어느 상태든 '<' 가 오면 새 패킷 시작
            s_state = BODY; s_len = 0; s_xor = 0;
            continue;
        }
        switch (s_state) {
        case WAIT_STX:                   // '<' 기다리는 중 -> 나머지 글자는 버림
            break;
        case BODY:
            if (c == '*') { s_state = CS_HI; break; }
            if (s_len >= BODY_MAX) {     // 너무 길면 버리고 다음 '<' 까지 무시
                nak("LEN"); s_state = WAIT_STX; break;
            }
            s_body[s_len++] = c;
            s_xor ^= c;
            break;
        case CS_HI: {
            int8_t h = hexval(c);
            if (h < 0) { nak("CS"); s_state = WAIT_STX; break; }
            s_cs = h << 4; s_state = CS_LO;
            break; }
        case CS_LO: {
            int8_t h = hexval(c);
            if (h < 0) { nak("CS"); s_state = WAIT_STX; break; }
            s_cs |= h; s_state = WAIT_ETX;
            break; }
        case WAIT_ETX:
            if (c == '>') {
                if (s_cs == s_xor) dispatch();
                else nak("CS");
            } else nak("FMT");
            s_state = WAIT_STX;
            break;
        }
    }
}
