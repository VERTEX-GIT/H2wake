# H2WAKE 배포·시연 가이드 (Raspberry Pi 4B + Pico H)

2026년 12월 23일 진로학술제 시연용 문서입니다. 하드웨어를 처음 다루는 부원도 위에서부터 순서대로 따라 하면 됩니다.

> ## ⚠️ `main.py`가 두 개 있습니다. 섞지 마세요
>
> | 파일 (저장소 안 위치) | 실행 장소 | 넣는 방법 | 첫 줄 근처에 적힌 문구 |
> | --- | --- | --- | --- |
> | **`pico/main.py`** | **Pico H** (작은 보드) | Thonny로 Pico에 **`main.py`라는 이름으로 저장** | `THIS FILE RUNS ON THE PICO H` |
> | **`main.py`** (저장소 맨 위) | **Raspberry Pi 4B** (큰 보드) | 저장소에 그대로 두고 `scripts/run.sh`로 실행 | `THIS FILE RUNS ON THE RASPBERRY PI 4B` |
>
> - Pico에는 `pico/main.py` **하나만** 올립니다. Pi용 `main.py`를 Pico에 올리면 아무것도 동작하지 않습니다.
> - Pi에서 `pico/main.py`를 실행하면 "This is the Pico H firmware" 안내만 나오고 끝납니다.
> - 이 문서에서는 헷갈리지 않도록 **"Pico 펌웨어"**(=`pico/main.py`)와 **"Pi 프로그램"**(=저장소 맨 위 `main.py`)이라고 부릅니다.

---

## 목차

1. [필요한 하드웨어와 소프트웨어](#1-필요한-하드웨어와-소프트웨어)
2. [Pico H에 MicroPython(UF2) 설치](#2-pico-h에-micropythonuf2-설치)
3. [BOOTSEL 모드 진입](#3-bootsel-모드-진입)
4. [Thonny로 Pico 펌웨어 업로드](#4-thonny로-pico-펌웨어-업로드)
5. [기존 펌웨어 백업과 복구](#5-기존-펌웨어-백업과-복구)
6. [핀별 배선표](#6-핀별-배선표)
7. [UART 활성화와 Serial Console 비활성화](#7-uart-활성화와-serial-console-비활성화)
8. [서보·팬 드라이버 전원 구성과 공통 GND](#8-서보팬-드라이버-전원-구성과-공통-gnd)
9. [USB 웹캠·CSI 카메라 연결](#9-usb-웹캠csi-카메라-연결)
10. [Pi 4B 소프트웨어 설치와 실행](#10-pi-4b-소프트웨어-설치와-실행)
11. [서보 방향·가동 범위 캘리브레이션](#11-서보-방향가동-범위-캘리브레이션)
12. [단계별 테스트](#12-단계별-테스트)
13. [오류별 트러블슈팅](#13-오류별-트러블슈팅)
14. [진로학술제 당일 체크리스트](#14-진로학술제-당일-체크리스트)
15. [부록: 동작 구조와 안전 상태](#15-부록-동작-구조와-안전-상태)

---

## 1. 필요한 하드웨어와 소프트웨어

### 하드웨어

| 품목 | 수량 | 비고 |
| --- | --- | --- |
| Raspberry Pi 4B | 1 | Raspberry Pi OS **64bit** (Desktop) 설치된 microSD |
| Pi 4B 전원 어댑터 | 1 | 5V 3A USB-C 정품 권장. 저전력 어댑터는 카메라·추론이 불안정해집니다 |
| Raspberry Pi Pico H | 1 | 핀헤더가 납땜된 Pico (Pico W 아님) |
| micro-USB **데이터** 케이블 | 1 | Pico 연결용. 충전 전용 케이블은 PC에서 인식되지 않습니다 |
| USB 웹캠 또는 CSI 카메라 | 1 | 둘 중 하나 |
| 서보 모터 | 2 | 좌우(pan)·상하(tilt) 위치 제어 서보. 3.3V PWM 신호를 받아들이는 제품 |
| 서보용 외부 전원 | 1 | 서보 정격 전압(보통 5~6V), 서보 2개 합계 전류 여유 포함 (예: SG90급 5V 2A, MG996R급 5V 3A 이상) |
| 팬 + 팬 드라이버 | 1 | 3.3V 로직 입력이 가능한 MOSFET 모듈 등 + 팬 전원 |
| 점퍼선 (암-암 / 암-수) | 10+ | |
| 저항 1kΩ, 10kΩ | 각 1 | 권장 (팬 신호 보호·풀다운, 8절 참고) |
| 모니터·키보드·마우스 | 1세트 | Pi 화면 표시용 |

### 소프트웨어

| 이름 | 어디서 | 용도 |
| --- | --- | --- |
| Raspberry Pi OS 64bit (Bookworm 이후) | Raspberry Pi Imager | Pi 운영체제 |
| MicroPython UF2 (`RPI_PICO`) | <https://micropython.org/download/RPI_PICO/> | Pico용 펌웨어 기반 |
| Thonny | Pi OS에 기본 설치 / PC는 <https://thonny.org> | Pico에 파일 올리기 |
| 이 저장소 | `git clone https://github.com/VERTEX-GIT/H2wake.git` | Pi 프로그램 + Pico 펌웨어 |

---

## 2. Pico H에 MicroPython(UF2) 설치

이미 MicroPython이 설치된 Pico라면 이 절은 건너뜁니다. (Thonny에서 Pico에 연결했을 때 `MicroPython v1.xx ... Raspberry Pi Pico` 문구가 보이면 설치된 상태입니다.)

> 기존에 쓰던 Pico라면 **먼저 [5절](#5-기존-펌웨어-백업과-복구)대로 백업**하세요. UF2를 다시 설치해도 보통 파일은 남지만, 보장되지 않습니다.

1. <https://micropython.org/download/RPI_PICO/> 에서 **Releases**의 최신 `.uf2` 파일을 받습니다.
   - Pico **H**는 `RPI_PICO`입니다. `RPI_PICO_W`, `RPI_PICO2`용을 받지 마세요.
2. [3절](#3-bootsel-모드-진입)대로 Pico를 BOOTSEL 모드로 연결합니다. `RPI-RP2`라는 USB 드라이브가 나타납니다.
3. 받은 `.uf2` 파일을 `RPI-RP2` 드라이브로 끌어다 놓습니다(복사).
4. 복사가 끝나면 Pico가 스스로 재시작하고 드라이브가 사라집니다. 정상입니다. (OS가 "디스크가 제대로 꺼내지지 않았다"고 경고해도 무시합니다.)

---

## 3. BOOTSEL 모드 진입

BOOTSEL 모드는 UF2 파일을 받아들이는 "설치 모드"입니다.

1. Pico에서 USB 케이블을 뽑습니다. (Pico에 외부 전원(VSYS)이 연결돼 있으면 그것도 끕니다.)
2. Pico 위의 흰색 **BOOTSEL** 버튼을 **누른 채로**
3. USB 케이블을 PC(또는 Pi)에 꽂습니다.
4. `RPI-RP2` 드라이브가 보이면 버튼에서 손을 뗍니다.

드라이브가 안 보이면: 다른 케이블(데이터 케이블인지), 다른 USB 포트로 다시 시도합니다.

> 일반 사용(펌웨어 업로드, 테스트)에는 BOOTSEL 모드가 **필요 없습니다**. 버튼을 누르지 않고 그냥 꽂으면 됩니다.

---

## 4. Thonny로 Pico 펌웨어 업로드

Pi 4B 데스크톱 또는 개인 PC 어느 쪽에서 해도 됩니다.

1. Pico를 USB 데이터 케이블로 연결합니다(버튼 누르지 않음).
2. Thonny를 실행합니다. (Pi: 메뉴 → 프로그래밍 → Thonny)
3. 오른쪽 아래 인터프리터 표시를 클릭해 **MicroPython (Raspberry Pi Pico)** 를 선택합니다.
   - 안 보이면: **도구(Tools) → 옵션(Options) → 인터프리터(Interpreter)** 에서 `MicroPython (Raspberry Pi Pico)`, 포트는 `Try to detect port automatically` 또는 `Board in FS mode ...`/`/dev/ttyACM0` 선택.
4. 아래 **셸(Shell)** 창에 `MicroPython v1.xx ...`와 `>>>`가 보이면 연결된 것입니다.
   - 기존 펌웨어가 돌고 있으면 `[H2WAKE-PICO] stopped by user ...` 같은 문구가 뜰 수 있습니다. 정상입니다(Thonny가 실행 중인 프로그램을 멈춘 것).
   - `>>>`가 안 나오면 툴바의 빨간 **Stop/Restart** 버튼을 한두 번 누릅니다.
5. **먼저 [5절](#5-기존-펌웨어-백업과-복구)의 백업을 합니다.**
6. Thonny에서 **파일 → 열기 → 이 컴퓨터(This computer)** 로 저장소의 **`pico/main.py`** 를 엽니다.
   - 첫 부분에 `THIS FILE RUNS ON THE PICO H` 문구가 있는지 확인합니다.
7. **파일 → 다른 이름으로 저장(Save as…) → Raspberry Pi Pico** 를 선택하고 파일 이름을 정확히 **`main.py`** 로 저장합니다. 덮어쓰기 확인이 나오면 **예**.
8. 셸에서 **Ctrl+D**(소프트 리부트)를 누르거나 USB를 뽑았다 꽂습니다. 셸에 아래와 비슷한 문구가 나오면 성공입니다.

   ```text
   [H2WAKE-PICO] H2WAKE Pico firmware 2.0.0 (protocol 2)
   [H2WAKE-PICO] servos attached at center; ready
   [H2WAKE-PICO] state BOOT -> IDLE attached
   ```

   부팅 후 약 1.5초 뒤 좌우 서보, 0.4초 뒤 상하 서보가 차례로 중앙으로 갑니다.

> **캘리브레이션 값(`calibration.json`)은 펌웨어를 새로 올려도 유지됩니다.** 기본값으로 되돌리려면 11절의 `reset-cal`을 씁니다.

### (선택) 명령어로 올리기: `mpremote`

Pi에 Pico를 USB로 꽂은 상태에서, Thonny를 닫고:

```sh
cd ~/H2wake
scripts/pico_upload.sh            # 자동 백업 → 확인 질문 → 업로드 → 재시작
```

### 워치독(Watchdog)에 대해

Pico 펌웨어는 멈춤(hang)에 대비해 하드웨어 워치독을 켭니다(4초). 프로그램이 멈추면 Pico가 스스로 재시작합니다. Thonny의 **Stop** 또는 `mpremote` 연결 시에는 펌웨어가 워치독을 끄고 멈추므로 파일 업로드 중 재시작되지 않습니다.

---

## 5. 기존 펌웨어 백업과 복구

### Thonny로 백업

1. Pico를 연결하고 Thonny에서 `>>>`가 보이게 합니다(4절 1~4).
2. **보기(View) → 파일(Files)** 를 켭니다. 아래쪽에 **Raspberry Pi Pico** 파일 목록이 보입니다.
3. `main.py`(있으면 `calibration.json`, `boot.py`도)를 각각 오른쪽 클릭 → **다운로드(Download to …)** 로 PC의 백업 폴더(예: `backup/pico-20261222/`)에 저장합니다.

### 명령어로 백업 (Pi)

```sh
scripts/pico_upload.sh --backup-only     # backup/pico-날짜-시간/ 에 저장
```

### 복구

- Thonny: 파일 패널에서 백업 폴더의 `main.py`를 오른쪽 클릭 → **업로드(Upload to /)**, 셸에서 Ctrl+D.
- 명령어: `scripts/pico_upload.sh --restore backup/pico-20261222-101500`

### 최악의 경우 (Pico가 계속 재시작해 Thonny가 못 붙을 때)

1. Thonny의 Stop 버튼을 연타하며 다시 연결해 봅니다(펌웨어는 부팅 후 1.5초간 대기하므로 그 사이에 잡힙니다).
2. 그래도 안 되면 BOOTSEL 모드로 들어가 Raspberry Pi 공식 `flash_nuke.uf2`(<https://datasheets.raspberrypi.com/soft/flash_nuke.uf2>)를 복사해 플래시를 **완전히 지운 뒤**, 2절부터 다시 합니다. 이 경우 Pico 안의 파일은 모두 사라지므로 백업본으로 복구합니다.

---

## 6. 핀별 배선표

**배선 전 모든 전원(Pi, Pico USB, 서보 전원, 팬 전원)을 끄세요.**

핀 번호는 **물리 핀 번호**(보드 위 위치 번호)와 **GPIO 번호**를 함께 적었습니다. 혼동 주의: Pi 물리 8번 = GPIO14입니다.

- Pi 4B 헤더: USB 포트를 아래로, SD 카드 쪽을 위로 둘 때 왼쪽 위가 1번(3.3V), 바로 오른쪽이 2번(5V)입니다. 홀수는 안쪽 줄, 짝수는 바깥쪽 줄.
- Pico: USB 커넥터를 위로 두고 보드 윗면을 볼 때 왼쪽 위가 1번(GP0), 오른쪽 위가 40번(VBUS)입니다.

### 신호선

| # | 출발 | 도착 | 용도 | 필수 |
| --- | --- | --- | --- | --- |
| 1 | **Pi 물리 8번** (GPIO14, TXD) | **Pico 물리 2번** (GP1, UART0 RX) | 얼굴 좌표 Pi → Pico | **필수** |
| 2 | **Pi 물리 10번** (GPIO15, RXD) | **Pico 물리 1번** (GP0, UART0 TX) | Pico 응답(ping/status/로그) Pico → Pi | 강력 권장 |
| 3 | **Pi 물리 6번** (GND) | **Pico 물리 3번** (GND) | 신호 기준 공통 GND | **필수** |
| 4 | **Pi 물리 11번** (GPIO17) | **Pico 물리 21번** (GP16) | 팬 heartbeat (졸음 신호) | 팬 사용 시 필수 |
| 5 | **Pico 물리 22번** (GP17) | 팬 드라이버 **IN/SIG** | 팬 ON/OFF | 팬 사용 시 필수 |
| 6 | **Pico 물리 23번** (GND) | 팬 드라이버 **GND**(신호 GND) | 공통 GND | 팬 사용 시 필수 |
| 7 | **Pico 물리 19번** (GP14) | **좌우(pan) 서보 신호선** (주황/노랑/흰색) | PWM | **필수** |
| 8 | **Pico 물리 20번** (GP15) | **상하(tilt) 서보 신호선** | PWM | **필수** |

- 1·2번은 **교차** 연결입니다(TX → RX). TX끼리 연결하면 통신되지 않습니다.
- 2번 선이 없어도 얼굴 추적은 동작합니다. 다만 `ping`/`status` 응답과 화면의 `PICO OK` 표시가 나오지 않습니다.
- 4번에는 **1kΩ 저항을 직렬로** 넣는 것을 권장합니다(배선 실수 시 두 보드 보호).
- 두 보드는 모두 **3.3V 로직**입니다. 5V 신호를 Pico/Pi GPIO에 연결하지 마세요.

### 전원선

| # | 출발 | 도착 | 비고 |
| --- | --- | --- | --- |
| 9 | 서보 전원 **+** (5~6V) | 두 서보의 **빨간 선** | Pi/Pico 핀에서 서보 전원을 따지 마세요 |
| 10 | 서보 전원 **−** | 두 서보의 **갈색/검은 선** + **Pico 물리 18번 (GND)** | 공통 GND (8절) |
| 11 | Pico **micro-USB** | Pi 4B USB 포트 | Pico 전원 (+ Thonny 연결용) |
| 12 | 팬 전원 **+/−** | 팬 드라이버 전원 입력 | 팬 드라이버 설명서 기준 |

UART 선에는 전원선을 연결하지 않습니다. Pi 3.3V/5V 핀을 Pico에 연결하지 마세요(Pico는 USB로 전원을 받습니다).

### 배선 요약 그림

```text
 Raspberry Pi 4B                         Pico H                        주변장치
 ───────────────                         ──────                        ────────
 pin 8  GPIO14 TXD ────────────────────▶ pin 2  GP1  (UART RX)
 pin 10 GPIO15 RXD ◀──────────────────── pin 1  GP0  (UART TX)
 pin 6  GND ──────────────────────────── pin 3  GND
 pin 11 GPIO17 ──[1kΩ]─────────────────▶ pin 21 GP16 (팬 신호 입력)
 USB 포트 ─────────── micro-USB ───────▶ USB (전원)
                                         pin 22 GP17 ─────────────────▶ 팬 드라이버 IN
                                         pin 23 GND  ─────────────────── 팬 드라이버 GND
                                         pin 19 GP14 ─────────────────▶ 좌우 서보 신호
                                         pin 20 GP15 ─────────────────▶ 상하 서보 신호
                                         pin 18 GND  ───────┐
                                                            └────────── 서보 전원 (−) ── 서보 갈색선
                                                       서보 전원 (+) ── 서보 빨간선
```

---

## 7. UART 활성화와 Serial Console 비활성화

Pi의 GPIO UART는 기본적으로 리눅스 "시리얼 콘솔"(로그인 창)이 쓰고 있을 수 있습니다. 이것을 끄고 UART 하드웨어만 켜야 Pico와 통신됩니다.

### 방법 A: 스크립트 (권장)

```sh
cd ~/H2wake
scripts/enable_uart.sh      # 이미 설정돼 있으면 아무것도 하지 않음
sudo reboot
```

### 방법 B: raspi-config 메뉴

1. `sudo raspi-config`
2. **3 Interface Options → I6 Serial Port**
3. "Would you like a login shell to be accessible over serial?" → **No**
4. "Would you like the serial port hardware to be enabled?" → **Yes**
5. **Finish** → 재부팅

### 확인

```sh
ls -l /dev/serial0                  # /dev/serial0 -> ttyS0 (또는 ttyAMA0) 이 보여야 함
python3 tools/check_env.py          # serial console / enable_uart 항목이 OK
```

통신 속도는 양쪽 모두 **115200 baud, 8N1**로 고정입니다(설정 불필요).

---

## 8. 서보·팬 드라이버 전원 구성과 공통 GND

### 원칙

1. **서보는 반드시 별도 전원**을 씁니다. 서보는 움직이기 시작할 때 큰 전류를 순간적으로 씁니다. Pi/Pico의 5V·3.3V 핀에서 서보 전원을 따면 Pi 재부팅, Pico 리셋, 카메라 끊김이 생깁니다.
2. **모든 GND를 하나로 묶습니다.** Pi GND – Pico GND – 서보 전원(−) – 팬 드라이버 GND. GND가 공통이 아니면 PWM·UART 신호의 기준 전압이 달라 서보가 떨리거나 통신이 깨집니다. (전원 **+** 끼리는 절대 연결하지 않습니다.)
3. 서보 전원 용량은 넉넉하게: 서보 2개 × 정격 정지(stall) 전류 이상. 전원이 약하면 서보 움직임과 동시에 전압이 떨어져 오동작합니다. 서보 전원 단자 근처에 470~1000µF 전해 커패시터를 병렬로 달면 안정적입니다(극성 주의).

### 팬 드라이버

- Pico GP17은 3.3V 신호입니다. **3.3V로 켜지는 로직 레벨 MOSFET 모듈**을 권장합니다.
- 팬 드라이버 입력(IN)과 GND 사이에 **10kΩ 풀다운 저항**을 다는 것을 권장합니다. Pico가 재부팅·업로드 중일 때(핀이 떠 있을 때)에도 팬이 확실히 꺼져 있게 합니다.
- 기본 설정은 **HIGH일 때 팬 ON**(`FAN_ACTIVE_LEVEL = 1`)입니다. LOW일 때 켜지는 릴레이 모듈(active-low)을 쓴다면:
  - `pico/main.py`에서 `FAN_ACTIVE_LEVEL = 0`으로 바꾸고,
  - 풀다운 대신 **풀업 저항**을 달아야 Pico 재부팅 중 팬이 켜지지 않습니다.
  - 5V 입력이 필요한 릴레이 모듈은 3.3V로 확실히 동작하는지 먼저 확인하세요.

### 펌웨어가 보장하는 팬 안전 동작

| 상황 | 팬 |
| --- | --- |
| Pico 부팅 직후 | 가장 먼저 OFF로 설정 |
| Pi가 졸음 heartbeat(0.2초마다 토글)를 보냄 | 유효한 상승 에지 2개 확인 후 ON (약 0.4초) |
| heartbeat가 멈춤 / 선이 HIGH로 고정 / Pi 프로그램 정지·충돌 | 마지막 유효 에지 후 **1.2초 이내 OFF** |
| 한 번 튄 노이즈, 15ms보다 짧은 스파이크, 너무 빠른 펄스 | 무시 (빠른 펄스가 계속되면 오히려 OFF) |
| UART 통신 끊김 | 팬 동작과 무관 (별도 선으로 동작) |
| 펌웨어 오류 발생 | OFF 후 2초 뒤 Pico 자동 재시작 |
| Thonny에서 Stop | OFF, 서보 힘 풀림 |
| 팬 테스트 명령(`fan N`) | 최대 5초까지만 강제 ON |

### 전원 켜는 순서 (권장)

1. 서보 전원 ON (Pico 신호가 없으므로 서보는 힘이 빠진 상태)
2. 팬 전원 ON
3. Pi 4B 전원 ON (Pico는 Pi USB로 같이 켜짐)
4. 약 2초 후 Pico가 서보를 **하나씩** 중앙으로 보냅니다. 이때 거치대 주변에 손·케이블이 걸리지 않게 하세요.

끌 때는 반대로: H2WAKE 종료(Q) → `sudo shutdown -h now` → 녹색 LED 꺼진 뒤 Pi 전원 → 팬·서보 전원.

> 일반 서보는 현재 위치를 알려주지 않으므로, 처음 신호를 받을 때 중앙까지 **한 번은** 빠르게 움직입니다. 펌웨어는 이 움직임을 (얼굴이 나타나는 시연 도중이 아니라) **부팅 직후 정해진 시점에 한 축씩** 일어나게 합니다. 그 뒤의 모든 움직임은 속도 제한이 걸려 있습니다.

---

## 9. USB 웹캠·CSI 카메라 연결

### USB 웹캠

1. Pi의 USB 포트(파란색 USB 3.0 권장)에 꽂습니다.
2. 확인: `python3 tools/camera_check.py` → `[OK] USB --camera 0: 640x480 ...`
   - 웹캠 하나가 `/dev/video0`, `/dev/video1`처럼 여러 개로 보이는 것은 정상입니다. **OK로 표시된 번호**를 씁니다.
3. `h2wake.conf`의 `camera`를 그 번호(예: `0`)로 하거나 `auto`로 둡니다.

### CSI 카메라 (리본 케이블)

1. **Pi 전원을 끄고** 연결합니다.
2. Pi 보드의 **CAMERA** 커넥터(HDMI 포트와 오디오 잭 사이) 잠금 탭을 살짝 들어 올립니다.
3. 리본 케이블의 **금속 접점이 HDMI 포트 쪽**을 향하게 끝까지 끼우고 탭을 눌러 잠급니다.
4. 카메라 모듈 쪽도 접점 방향을 확인해 끼웁니다.
5. 부팅 후 확인: `rpicam-hello --list-cameras` 또는 `python3 tools/camera_check.py` → `[OK] CSI: ...`
6. `h2wake.conf`의 `camera = csi` (또는 `auto`: CSI가 있으면 CSI 우선)

카메라는 거치대에 고정되어 서보와 함께 움직입니다. 케이블이 서보 가동 범위 전체에서 당겨지지 않게 여유를 두고 묶으세요.

---

## 10. Pi 4B 소프트웨어 설치와 실행

### 처음 설치 (인터넷 필요, 약 10~20분)

```sh
cd ~
git clone https://github.com/VERTEX-GIT/H2wake.git
cd H2wake
scripts/install.sh
```

`install.sh`가 하는 일 (여러 번 실행해도 안전합니다):

| 단계 | 내용 |
| --- | --- |
| 시스템 패키지 | `python3-opencv`, `python3-picamera2`, `python3-gpiozero`, `python3-lgpio`, `python3-serial` 등 (없는 것만 설치) |
| `.setup/` | 설치 도구(uv, mpremote)용 가상환경 |
| `.inference/` | **Python 3.12 + MediaPipe 0.10.18** 추론 전용 환경 |
| 모델 | `face_landmarker.task` 다운로드 + SHA-256 검증 → 이후 **인터넷 없이 실행 가능** |
| 설정 | `h2wake.conf`가 없을 때만 예제에서 생성 (기존 파일은 유지) |
| 권한 | 사용자를 `dialout`, `gpio`, `video` 그룹에 추가 → **로그아웃/재부팅 필요** |

하지 않는 일: Pico 펌웨어 덮어쓰기, UART/부트 설정 변경, 서보·팬 구동.

> **두 개의 Python**: 카메라·GPIO·화면은 **시스템 Python**(`/usr/bin/python3`)이, 얼굴 인식(MediaPipe)은 **`.inference/`의 Python 3.12**가 별도 프로세스로 실행합니다. Pi 프로그램을 가상환경 안에서 실행하지 마세요(`run.sh`가 알아서 시스템 Python을 씁니다).

이어서:

```sh
scripts/enable_uart.sh && sudo reboot      # 7절, 한 번만
cd ~/H2wake
python3 tools/check_env.py --ai            # 전체 점검 (FAIL이 0개여야 함)
python3 tools/camera_check.py              # 카메라 번호 확인
nano h2wake.conf                           # 필요 시 설정 수정 (Ctrl+O 저장, Ctrl+X 종료)
```

### 설정 파일 `h2wake.conf`

| 항목 | 기본값 | 설명 |
| --- | --- | --- |
| `camera` | `auto` | `auto` / `csi` / USB 번호 |
| `pico_port` | `/dev/serial0` | 비우면 서보 추적 끔 |
| `gpio` | `17` | 팬 heartbeat 핀(BCM). 비우면 팬 끔 |
| `ear_threshold` | `0.20` | EAR이 이 값보다 작으면 눈 감음 |
| `drowsy_time` | `1.5` | 두 눈을 이만큼(초) 감고 있으면 졸음 → 팬 |
| `inference_timeout` | `3.0` | 추론 1프레임 대기 한도(초), 넘으면 추론 재시작 |
| `camera_timeout` | `2.0` | 프레임이 이만큼 없으면 안전 상태 |
| `headless` | `false` | 화면 없이 실행 |

명령줄 옵션이 설정 파일보다 우선합니다: `scripts/run.sh --camera 1 --drowsy-time 2.0`

### 실행

```sh
cd ~/H2wake
scripts/run.sh
```

- 창 이름 `H2WAKE`. 종료는 창에서 **Q** 또는 **Esc**(재시작 안 함).
- 프로그램이 오류로 꺼지면 `run.sh`가 3초 후 **자동 재시작**합니다. 설정 오류(종료 코드 2)는 재시작하지 않고 메시지를 보여 줍니다.
- 화면 왼쪽 위: 상태(`AWAKE`/`EYES CLOSED`/`DROWSY`/`NO FACE`/`AI ERROR`), EAR 값, 눈 감은 시간, FPS
- 화면 아래 줄: `AI OK | PICO OK TRACKING | FAN HB off`
  - `PICO OK ...` : Pico 응답 정상 (괄호 안은 Pico 상태)
  - `PICO TX ONLY / NO REPLY` : 보내기는 되지만 응답 없음 (6절 2번 선 확인)
  - `PICO OFFLINE` : `/dev/serial0`을 열 수 없음 (7절)
  - `FAN HB ON` : Pi가 졸음 heartbeat를 보내는 중

### 로그

| 파일 | 내용 |
| --- | --- |
| `logs/h2wake.log` | 모든 이벤트 (자동 회전, 최대 6개 × 2MB) |
| `logs/run.log` | 시작/종료/재시작 기록 |
| `logs/autostart.out` | 자동 실행 시 콘솔 출력 |

```sh
tail -f logs/h2wake.log                         # 실시간 보기
grep -E "ERROR|SAFE STATE|DROWSY|STATS" logs/h2wake.log | tail -50
```

30초마다 `STATS fps=.. infer_avg=..ms ai_restarts=.. camera_reopens=.. pico=..` 한 줄이 남습니다. Pico가 보낸 로그(`[PICO] fan ON` 등)도 함께 기록됩니다.

### (선택) 자동 실행

```sh
scripts/install_autostart.sh          # 데스크톱 로그인 10초 후 자동 시작
scripts/install_autostart.sh --remove # 해제
```

자동 로그인이 켜져 있어야 합니다(`sudo raspi-config` → System Options → Boot / Auto Login → Desktop Autologin).

---

## 11. 서보 방향·가동 범위 캘리브레이션

**시연 전에 실제 거치대에 조립한 상태로 한 번 해야 합니다.** 값은 Pico의 `calibration.json`에 저장되어 재부팅·펌웨어 재업로드 후에도 유지됩니다.

### 어디서 명령을 입력하나

| 방법 | 준비 | 명령 예 |
| --- | --- | --- |
| **A. Pi 터미널 (권장)** | H2WAKE 종료(Q), 6절 1·2번 선 연결 | `python3 tools/pico_cli.py pan 95` |
| B. Thonny 셸 | Pico를 USB로 PC에 연결, Pico의 `main.py`를 열고 ▶ 실행(F5) | 셸에 `pan 95` 입력 후 Enter |

아래는 A 방식으로 적었습니다. B 방식에서는 `python3 tools/pico_cli.py` 를 빼고 뒤의 명령만 입력하면 됩니다. 움직이는 명령은 확인 질문이 나옵니다(`--yes`로 생략 가능).

| 명령 | 설명 |
| --- | --- |
| `cal` | 캘리브레이션 모드 진입 (얼굴 추적 일시 정지, 10분) |
| `center` | 두 축을 저장된 중앙으로 (천천히) |
| `pan 95` / `tilt 80` | 해당 각도로 천천히 이동 (현재 min~max 범위로 제한됨) |
| `sweep pan` / `sweep tilt` | min → max → center 순서로 이동 |
| `us pan 1500` | 펄스 폭(µs)을 직접 출력 (`cal` 상태에서만, 저장 안 됨, 500~2500 제한) |
| `set pan center 92` | 설정 변경. 키: `min` `center` `max` `direction` `pulse_0_us` `pulse_180_us` `trim_us` |
| `show` | 현재 설정 보기 |
| `save` | Pico에 저장 |
| `reset-cal` | 저장값 삭제, 기본값 복원 |
| `end` | 캘리브레이션 종료, 얼굴 추적 재개 |
| `fan 2` | 팬 2초 켜기 (최대 5초) |
| `status` / `ping` | 상태 / 응답 확인 |

### 순서

1. **안전 확인**: 거치대 주변 정리, 서보 전원 ON, 손을 거치대에서 뗍니다.
2. 캘리브레이션 시작:
   ```sh
   python3 tools/pico_cli.py cal
   python3 tools/pico_cli.py center
   ```
3. **중앙 맞추기**: 카메라가 정면을 보지 않으면 `set pan center 92`처럼 1~2도씩 조정합니다. 상하도 `set tilt center ..`.
4. **가동 범위 정하기**: `pan 80`, `pan 70`, … 처럼 10도씩, 끝에서는 2~3도씩 움직이며 **케이블이 당겨지거나 거치대가 부딪히기 직전** 각도를 찾습니다. 그 각도에서 2~3도 안쪽 값을 `set pan min 65`, `set pan max 118`처럼 넣습니다. 상하도 같은 방법.
   - `pan`/`tilt` 명령은 현재 min~max 밖으로 가지 않습니다. 범위를 넓히려면 먼저 `set pan min ..`/`set pan max ..`로 넓힌 뒤 시험합니다.
   - 서보가 끝에서 "지잉" 소리를 내며 떨면 기계적 한계에 걸린 것입니다. 즉시 안쪽 각도로 돌리세요.
5. `sweep pan`, `sweep tilt`로 전체 범위를 확인합니다.
6. `save` → `end`
7. **방향 확인** (H2WAKE 실행 상태에서):
   - `scripts/run.sh` 실행 → 카메라 앞에서 얼굴을 화면 **한쪽 끝**에 둡니다.
   - 거치대가 얼굴을 **따라와서** 얼굴이 화면 중앙으로 오면 정상.
   - 얼굴에서 **멀어지는** 방향으로 돌면: H2WAKE 종료 → `python3 tools/pico_cli.py set pan direction -1` (상하는 `tilt`) → `save` → 다시 확인.
   - 화면은 거울처럼 좌우 반전되어 보이지만, 프로그램이 이를 보정해서 보냅니다.

### 펄스 폭(PWM) 조정이 필요한 경우

기본값은 50Hz, 0° = 1000µs, 180° = 2000µs(명목값, 보수적)입니다.

- 서보가 90°를 줘도 생각보다 적게 움직인다 → 많은 180° 서보는 500~2500µs를 씁니다. 서보 사양서를 보고 `set pan pulse_0_us 500`, `set pan pulse_180_us 2500`.
- 중앙만 살짝 틀어졌다 → `trim_us`로 미세 조정 (`set pan trim_us 20`, 1µs ≈ 0.1~0.2°)
- 사양을 모르면 `cal` 후 `us pan 1500`, `us pan 1300`, `us pan 1700`으로 실제 각도를 눈으로 확인합니다. 출력은 항상 500~2500µs로 제한됩니다.
- 펄스 범위를 바꾸면 각도 의미가 바뀌므로 3~4단계(중앙·범위)를 다시 합니다.

### 추적 동작 값 (보통 바꾸지 않음, `pico/main.py` 상단)

| 이름 | 기본 | 의미 |
| --- | --- | --- |
| `DEAD_ZONE` | 90 | 화면 중앙 ±9% 안이면 움직이지 않음 |
| `MAX_SPEED_DPS` | 28 | 얼굴이 화면 끝에 있을 때 추적 속도(°/s) |
| `TARGET_STALE_MS` | 400 | 얼굴 좌표가 이만큼 안 오면 HOLD(제자리) |
| `RETURN_AFTER_MS` | 5000 | HOLD가 이만큼 지속되면 천천히 중앙 복귀 |
| `RETURN_SPEED_DPS` | 15 | 중앙 복귀·테스트 이동 속도(°/s) |

---

## 12. 단계별 테스트

H2WAKE를 종료한 상태에서 시작합니다(단계 F부터 실행). 각 단계가 통과해야 다음으로 갑니다.

### A. Pi 환경

```sh
python3 tools/check_env.py --ai
```

기대: 마지막 줄 `Result: 0 FAIL`. `inference: worker answered` 가 OK.

### B. Pico 부팅

Pico를 Thonny에 연결 → Ctrl+D. 기대: `H2WAKE Pico firmware 2.0.0`, `servos attached at center; ready`. 서보가 하나씩 중앙으로.

(확인 후 Thonny를 닫고 Pico USB를 Pi에 연결합니다.)

### C. UART 통신

```sh
python3 tools/pico_cli.py ping          # [OK] Pico firmware answered
python3 tools/pico_cli.py status        # STAT fw=2.0.0 state=IDLE link=1 ...
python3 tools/pico_cli.py link-test     # replies 50/50 (48 이상이면 통과)
```

`status`의 `rx_bad`(체크섬 오류)와 `drop`(버려진 줄)이 계속 증가하면 배선·GND를 점검합니다.

### D. 서보 단독

```sh
python3 tools/pico_cli.py center
python3 tools/pico_cli.py sweep pan
python3 tools/pico_cli.py sweep tilt
python3 tools/pico_cli.py end
```

기대: 걸림 없이 천천히 움직임, 떨림 없음.

### E. 팬 단독 → 팬 전체 경로

```sh
python3 tools/pico_cli.py fan 2             # Pico → 팬 드라이버 → 팬: 2초 동작
python3 tools/heartbeat_test.py --seconds 3 # Pi GPIO17 → Pico GP16 → 팬: 약 0.5초 내 시작, 종료 후 1.5초 내 정지
```

### F. 얼굴 추적

```sh
scripts/run.sh
```

기대: 아래 줄 `PICO OK TRACKING`. 얼굴을 화면 끝으로 옮기면 거치대가 따라와 얼굴이 중앙으로 옴. 중앙 근처에서는 멈춤. 얼굴이 사라지면 0.4초 후 정지(HOLD), 5초 후 천천히 중앙 복귀.

### G. 졸음 감지 → 팬

두 눈을 감고 1.5초 유지 → 상태 `DROWSY`(빨강), 아래 줄 `FAN HB ON`, 약 0.5초 내 팬 작동. 눈을 뜨면 1.2초 안에 팬 정지. 로그에 `DROWSY ON` / `DROWSY OFF`, `[PICO] fan ON` / `fan OFF`.

- 안경, 조명에 따라 EAR이 달라집니다. 눈 뜬 상태의 EAR 값(화면 표시)을 보고, 눈 뜬 값과 감은 값의 중간쯤으로 `ear_threshold`를 조정합니다.

### H. 장애·복구 (시연 전날 꼭 한 번)

| 시험 | 방법 | 기대 결과 |
| --- | --- | --- |
| 카메라 분리 | 졸음 상태에서 USB 웹캠을 뽑음 | 2초 내 `NO CAMERA`, 팬 정지, 서보 HOLD. 다시 꽂으면 수 초 내 자동 복구 |
| UART 단절 | Pi 8번 핀 선을 뽑음 | 서보 HOLD → 5초 후 중앙 복귀. 팬은 영향 없음. 다시 꽂으면 추적 재개 |
| 추론 정지 | 다른 터미널에서 `pkill -f landmarks.py` | `AI ERROR` 표시, 팬 정지, 1~2초 후 자동 재시작되어 `AI OK` |
| 프로그램 강제 종료 | 졸음 상태에서 `pkill -9 -f "main.py"` | 1.2초 내 팬 정지, `run.sh`가 3초 후 재시작 |
| Pico 재부팅 | Pico USB를 뽑았다 꽂음 | 팬 꺼진 상태로 부팅, 서보 중앙, `PICO OK` 복귀 |

### PC에서 할 수 있는 검증 (하드웨어 없이)

```sh
scripts/run_tests.sh
```

문법 검사, Pico 펌웨어의 MicroPython 컴파일(`mpy-cross` 설치 시), 실제 MicroPython 인터프리터에서의 로직 검사(`micropython` 설치 시), 단위·통합 테스트(UART 파서, 서보 각도 제한·데드존, 팬 heartbeat, 통신 두절·복구, 추론 타임아웃, 카메라 재연결 등)를 실행합니다.

---

## 13. 오류별 트러블슈팅

### Pi 프로그램

| 증상 / 메시지 | 원인 | 해결 |
| --- | --- | --- |
| `config error: ...` 후 종료 | `h2wake.conf` 값 오류 | 메시지의 항목 수정. `h2wake.conf.example` 참고 |
| `No desktop display found` | SSH 등 화면 없는 환경 | Pi 데스크톱에서 실행하거나 `--headless` |
| `NO CAMERA ... open failed` | 카메라 번호/연결 | `tools/camera_check.py`로 번호 확인, 케이블·포트 변경 |
| `NO CAMERA ... failed reads` | USB 대역폭·전원 부족, 케이블 불량 | 파란 USB 3.0 포트, 정품 전원 어댑터, 다른 케이블 |
| CSI 카메라 미감지 | 리본 방향, 커넥터 잠금 | 전원 끄고 재장착 (9절), `rpicam-hello --list-cameras` |
| `AI ERROR` 반복, `Face Landmarker could not start` | `.inference` 손상, 모델 없음 | `scripts/install.sh` 재실행, `tools/check_env.py --ai` |
| `Model ... missing` + 다운로드 실패 | 오프라인에서 모델 없음 | 인터넷 연결 후 `scripts/download_model.sh` (USB로 `face_landmarker.task`를 저장소 폴더에 복사해도 됨) |
| `differs from the pinned SHA-256` 경고 | 모델 파일이 다른 버전 | 동작은 함. `scripts/download_model.sh --force`로 교체 |
| FPS가 매우 낮음(< 3) | 과열, 저전력 | 방열판·팬, 정품 어댑터. `vcgencmd get_throttled` 가 `0x0`인지 확인 |
| 창이 안 닫힘 / 재시작이 계속됨 | `run.sh` 자동 재시작 | 창에서 Q, 또는 터미널에서 Ctrl+C. 자동 실행이면 `install_autostart.sh --remove` |
| `run.sh`가 `crashing repeatedly` | 매번 같은 오류 | `logs/h2wake.log` 마지막 `Fatal` 줄 확인 |

### Pico / UART

| 증상 | 원인 | 해결 |
| --- | --- | --- |
| `PICO OFFLINE`, `Pico UART /dev/serial0 unavailable` | UART 미활성화, 권한 | `scripts/enable_uart.sh` + 재부팅, `dialout` 그룹(재로그인) |
| `cannot open /dev/serial0 ... busy` | H2WAKE와 `pico_cli` 동시 실행, 시리얼 콘솔 | 한 프로그램만 실행. `check_env.py`의 `UART in use`/`serial console` 확인 |
| `PICO TX ONLY / NO REPLY`, 추적은 됨 | Pico GP0 → Pi 10번 선 없음/불량 | 6절 2번 선 연결 |
| `NO REPLY`, 추적도 안 됨 | TX/RX 반대로 연결, GND 없음, 펌웨어 미실행 | 1·2번 교차 확인, 3번 GND, Thonny로 부팅 로그 확인 |
| `Pico protocol 1 != Pi protocol 2` 경고 | 예전 펌웨어 | 4절대로 `pico/main.py` 다시 업로드 |
| `status`의 `rx_bad` 계속 증가 | 노이즈, 긴 선, GND 불량 | 선 짧게, GND 보강, 서보 전원선과 신호선 분리 |
| (드묾) 간헐적 깨짐 지속 | Pi 4 mini UART(ttyS0) 클럭 변동 | `/boot/firmware/config.txt`에 `dtoverlay=disable-bt` 추가 → `sudo systemctl disable hciuart` → 재부팅 (블루투스 꺼짐, serial0 → ttyAMA0) |
| Thonny가 Pico에 연결 안 됨 | 충전 전용 케이블, 다른 프로그램이 포트 사용 | 데이터 케이블, `mpremote`/다른 Thonny 종료, Stop 버튼 연타 |
| Pico가 몇 초마다 재시작 | 펌웨어 오류 → 자동 리셋 루프 | Thonny 셸의 `fatal error` 메시지 확인, 5절로 복구 |

### 서보

| 증상 | 원인 | 해결 |
| --- | --- | --- |
| 서보가 떨림(지터) | 전원 부족, GND 미공통 | 8절. 서보 전원 용량·커패시터, GND 연결 |
| 움직일 때 Pi/Pico 재부팅 | 서보를 Pi/Pico 전원에 연결 | 서보 전용 전원 사용 |
| 얼굴 반대로 감 | 방향 반대 | 11절 7단계 (`set pan direction -1`) |
| 너무 느림 / 너무 출렁임 | 추적 속도 | `MAX_SPEED_DPS` 조정 후 재업로드 (20~40 범위에서 시험) |
| 중앙에서도 계속 조금씩 움직임 | 데드존이 작음 | `DEAD_ZONE`을 120~150으로 |
| 끝에서 "지잉" 소리 | 기계적 한계 초과 | `min`/`max`를 안쪽으로 (11절 4단계) |
| 전혀 안 움직임 | 신호선 핀, 서보 전원 | GP14=물리19, GP15=물리20 확인, 서보 전원 전압 측정 |

### 팬

| 증상 | 원인 | 해결 |
| --- | --- | --- |
| `fan 2`로도 안 켜짐 | 팬 드라이버 배선/전원, active level | 6절 5·6번, 팬 전원, `FAN_ACTIVE_LEVEL` |
| `fan 2`는 되는데 졸음 시 안 켜짐 | Pi 11번 → Pico 21번 선, `gpio` 설정 | `heartbeat_test.py`, `h2wake.conf`의 `gpio = 17` |
| Pico 재부팅 중 팬이 잠깐 켜짐 | 풀다운/풀업 저항 없음 | 8절 팬 드라이버 저항 |
| 졸음이 아닌데 팬이 켜짐 | (펌웨어가 단일 노이즈는 무시함) 실제 졸음 판정 | 화면 상태 확인, `ear_threshold` 낮추기 |

---

## 14. 진로학술제 당일 체크리스트

### 전날 (12/22)

- [ ] 최신 코드: `cd ~/H2wake && git pull` (변경 시 Pico 펌웨어도 재업로드)
- [ ] `scripts/install.sh` 재실행 (모델 포함, 인터넷 되는 곳에서)
- [ ] `python3 tools/check_env.py --ai` → `0 FAIL`
- [ ] 12절 A~H 전부 통과, 특히 H(장애·복구)
- [ ] 캘리브레이션 저장 확인: `python3 tools/pico_cli.py show`
- [ ] Pico 백업: `scripts/pico_upload.sh --backup-only` (USB 연결 시)
- [ ] 저장소 폴더 전체를 USB 메모리에 백업 (`face_landmarker.task` 포함)
- [ ] 예비품: micro-USB 데이터 케이블, 점퍼선, 서보 1개, 웹캠 1개, 전원 어댑터, 멀티탭

### 현장 설치

- [ ] 배선을 6절 표와 한 줄씩 대조 (특히 TX↔RX 교차, **GND 공통**)
- [ ] 서보 전원선이 Pi/Pico 핀에 꽂혀 있지 않은지 확인
- [ ] 카메라 케이블이 서보 전 범위에서 당겨지지 않는지
- [ ] 조명: 얼굴 정면이 밝게. 역광(뒤 창문) 피하기
- [ ] 인터넷은 **필요 없음** (모델 사전 다운로드 확인: `check_env.py`의 `model ... verified`)

### 시작 순서

1. [ ] 서보 전원 ON → 팬 전원 ON
2. [ ] Pi 전원 ON → 데스크톱 표시
3. [ ] 약 2초 뒤 서보가 하나씩 중앙으로 (거치대 근처 손 치우기)
4. [ ] 터미널: `cd ~/H2wake && python3 tools/pico_cli.py ping` → OK
5. [ ] `python3 tools/pico_cli.py fan 2` → 팬 2초
6. [ ] `scripts/run.sh` (자동 실행 설정 시 생략)
7. [ ] 아래 줄 `AI OK | PICO OK ...` 확인
8. [ ] 얼굴 추적·졸음(눈 1.5초 감기)→팬 한 번씩 시연 리허설

### 시연 중

- [ ] 문제 시 화면 아래 줄과 상태 문구를 먼저 봅니다 (13절)
- [ ] 이상 동작 시 창에서 **Q** → 상황 확인 → `scripts/run.sh` 재실행
- [ ] 서보가 위험하게 움직이면 **서보 전원부터 끕니다** (Pi·Pico는 켜 둬도 됨)
- [ ] 쉬는 시간마다 `tail -n 20 logs/h2wake.log`로 `ERROR`/`SAFE STATE` 여부 확인
- [ ] Pi 과열 확인: `vcgencmd measure_temp` (80°C 근처면 방열)

### 철수

1. [ ] 창에서 Q
2. [ ] `sudo shutdown -h now` → 녹색 LED 꺼진 뒤 Pi 전원 분리
3. [ ] 팬·서보 전원 OFF
4. [ ] `logs/` 폴더 보관 (사후 분석용)

---

## 15. 부록: 동작 구조와 안전 상태

```text
카메라 ─▶ [CameraStream 스레드] ─▶ Pi main.py ─▶ [Face Landmarker 프로세스 (.inference, Py3.12)]
                                    │   (프레임마다 3초 제한, 멈추면 강제 종료 후 재시작)
                                    ├── EAR 졸음 판정 ──▶ [heartbeat 스레드] ── GPIO17 ──▶ Pico GP16 ──▶ 팬 (GP17)
                                    └── 얼굴 위치 ── UART "T x y*CS" 70ms마다 ──▶ Pico GP1 ──▶ 서보 (GP14/15)
                                                         ◀── "PONG/STAT/LOG" ──── Pico GP0
```

- **두 경로는 독립**입니다. UART가 끊겨도 팬은 heartbeat로 동작하고, heartbeat가 끊겨도 서보 추적은 계속됩니다.
- **UART 메시지**는 한 줄씩, 끝에 XOR 체크섬(`*XX`)이 붙습니다. 깨진 줄·체크섬 오류·너무 긴 줄·중간에 끊긴 줄(50ms 이상 미완성)은 버립니다. 얼굴이 없을 때도 `N`을 보내 "연결은 살아 있음"을 알립니다. Pi는 2초마다 `P`(ping)를 보내 응답을 확인합니다.

### Pico 서보 상태

| 상태 | 조건 | 서보 |
| --- | --- | --- |
| `BOOT` | 전원 직후 1.5초 | 신호 없음(힘 빠짐), 팬 OFF |
| `IDLE` | 부팅 완료, 얼굴 없음 | 중앙 유지 |
| `TRACKING` | 얼굴 좌표 수신 중 | 얼굴 방향으로 속도 제한 이동 |
| `HOLD` | 좌표 0.4초 이상 없음(얼굴 사라짐 또는 통신 두절) | 그 자리 유지 |
| `RETURN` | HOLD 5초 경과 | 15°/s로 중앙 복귀 → `IDLE` |
| `TEST` | 테스트/캘리브레이션 명령 | 추적 무시, 명령대로 이동 (60초/10분 후 자동 종료) |

### Pi 안전 상태

카메라 프레임 2초 없음, 추론 오류·타임아웃·재시작 중 → 졸음 타이머 초기화, **heartbeat 중지(팬 OFF)**, Pico에 `N` 전송(서보 HOLD → 중앙). 원인이 해결되면 로그에 `Recovered from: ...`가 남고 자동 복귀합니다.

### 실제 하드웨어에서만 확인 가능한 항목

PC 테스트로 검증하지 못한 부분입니다. 시연 전 12절 테스트로 반드시 확인하세요.

- RP2040 워치독: 실제 하드웨어 리셋 동작, Thonny Stop 시 워치독 해제(레지스터 직접 쓰기)
- 실제 서보의 부팅 시 중앙 이동 강도, 펄스 폭과 각도의 대응, 떨림
- 팬 드라이버의 3.3V 입력 동작과 부팅 중 상태(풀다운/풀업)
- 실제 UART 배선에서의 오류율 (`link-test`, `status`의 `rx_bad`)
- USB 웹캠 분리·재연결 시 V4L2 드라이버의 실제 복구 시간, CSI 카메라(Picamera2) 동작
- Pi 4B에서의 추론 속도·시작 시간, 실제 얼굴에 대한 EAR 임계값 적합성
- 데스크톱 자동 실행(labwc/wayfire 환경)
