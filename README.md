

https://github.com/user-attachments/assets/3b726034-cba7-46d0-8599-2b22ff9c2f92



https://github.com/user-attachments/assets/321baca2-d88b-4b54-9dfe-541165e5dc63



https://github.com/user-attachments/assets/4eef3a92-50b6-4343-8716-8ea42caf2a06

# 전자 메트로놈

Arduino UNO R3 · PlatformIO · 마이크로컨트롤러응용 기말 프로젝트

## 시연 영상

| 영상 | 내용 |
|---|---|
| [▶ 1. 외형과 기본 동작 (46초)](docs/media/demo1.mp4) | 앞·옆·뒤 외형, 버튼으로 시작·정지, 가변저항으로 템포 조절, 버튼으로 박 수 변경 |
| [▶ 2. 조도·초음파 (33초)](docs/media/demo2.mp4) | 조도에 따른 링 밝기 변화, 손 제스처로 시작·정지 |
| [▶ 3. 습도·통풍구 (25초)](docs/media/demo3.mp4) | 습도에 따른 LED 변화와 통풍구 셔터 동작 |

링크를 누르면 GitHub에서 바로 재생됩니다.

## 사진

| 앞 | 옆 | 뒤 |
|---|---|---|
| ![앞](docs/media/photo1.jpg) | ![옆](docs/media/photo2.jpg) | ![뒤](docs/media/photo3.jpg) |

| 위 | 배선 (UNO) |
|---|---|
| ![위](docs/media/photo4.jpg) | ![배선](docs/media/photo5.jpg) |

## 폴더 구조

| 경로 | 내용 |
|---|---|
| `platformio.ini` | 보드 설정, NeoPixel 라이브러리 |
| `include/config.h` | 핀 배치, 설정값 |
| `include/hw.h` | 모듈 함수 선언 |
| `src/main.cpp` | 상태 기계(STOP / RUN / HOLD), loop |
| `src/servo_t1.cpp` | Timer1 CTC, COMPA/COMPB 인터럽트로 서보 펄스 |
| `src/buzzer_t2.cpp` | Timer2 CTC 비교 인터럽트로 부저 토글 |
| `src/adc_in.cpp` | ADC 변환완료 인터럽트로 A1, A3 읽기 |
| `src/buttons.cpp` | PCINT0 핀 변화 인터럽트, 디바운스 |
| `src/dht22.cpp` | DHT22 단선 통신 직접 구현 |
| `src/proto.cpp` | UART 패킷 수신 FSM, 송신 |
| `pc/metronome_pc.html` | **PC 프로그램 (Web Serial)**. Chrome/Edge 에서 파일을 열고 [연결]. 설치 필요 없음. [데모 모드]로 UNO 없이 화면 확인 |
| `pc/metronome_pc.py` | 예비 PC 프로그램 (Python, pip install pyserial) |

## 핀 배치

| 핀 | 부품 | 비고 |
|---|---|---|
| A0 | 서보 신호 | 전원은 어댑터(레일 B) |
| A1 | 가변저항 | BPM 40~208, 잡기 감지 |
| A2 | 수동 부저 | |
| A3 | 조도센서 | 5V → CdS → A3 → 220Ω → GND (값 범위가 좁아 코드에서 보정) |
| A4 | 네오픽셀 DIN | 16개 GRBW |
| A5 | 초음파 Trig | |
| D2~D5 | 박 LED 4개 | Active Low |
| D6 / D7 / D8 | 습도 LED 건조 / 적정 / 습함 | Active Low |
| D9 | 릴레이 IN | 점퍼 H, NO → 통풍구 셔터 모터 |
| D10 / D11 | 버튼1 / 버튼2 | GND 로, 내부 풀업 |
| D12 | 초음파 Echo | |
| D13 | DHT22 DATA | |
| D0 / D1 | UART | PC |

## UART 프로토콜

9600bps, 8N1. 패킷은 `<BODY*CS>`, CS 는 BODY 글자들의 XOR (16진수 2자리).

| 방향 | 패킷 | 뜻 |
|---|---|---|
| PC → UNO | `START` `STOP` | 시작 / 정지 |
| | `BPM,n` | 40~208 |
| | `SIG,n` | 박 수 1~4 |
| | `ACC,1010` | 강세 패턴 (길이 = 박 수) |
| | `VENT,n` | 통풍구 0=닫기 1=열기 2=자동(습도) |
| | `PING` `GET` | 연결 확인 / 상태 요청 |
| (테스트) | `SRV,각도` `LED,0~127` `NEO,0~3` `BEEP,Hz` `MOT,ms` `VMS,ms` `RAW` `TEST,0` | 점검용 명령. 3초 동안 표시 후 원래대로. `RAW` 응답: `RAW,가변저항,조도,거리,습도x10` |
| UNO → PC | `ACK,CMD` | 성공 |
| | `NAK,CS` `NAK,CMD` `NAK,RANGE` `NAK,LEN` `NAK,FMT` `NAK,BUSY` | 체크섬 / 모르는 명령 / 범위 / 길이 초과 / 형식 오류 / 지금은 못 함 |
| | `ST,RUN,120,4` | 상태, BPM, 박 수 (바뀔 때마다) |
| | `BEAT,i,n` | 박마다 |
| | `HOLD,1` `HOLD,0` | 진자 잡기 시작 / 놓음 |
| | `ENV,습도x10,온도x10,조도,통풍구,거리cm` | 2초마다 (거리 999 = 감지 없음) |
| | `VENT,1` `VENT,0` | 통풍구 열림 / 닫힘 (바뀔 때) |
| | `HB,초` | 1초마다 |
| | `HAND` `ERR,DHT` `HELLO,METRO,1` | 손 제스처 / 센서 오류 / 부팅 |

오류 처리: 24자를 넘으면 버리고 다음 `<` 까지 무시합니다. PC 는 ACK 가 1초 안에 안 오면 재전송하고(최대 3번), HB 가 3초 없으면 끊김으로 표시합니다.
