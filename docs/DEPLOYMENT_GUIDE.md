# H2WAKE 배포 가이드 (C++ 최종본)

Raspberry Pi 4B가 카메라로 졸음을 판정하고, Pico 2가 서보 거치대·팬·OLED를 구동합니다. 이 문서는 **C++ 버전**을 기준으로 설치부터 시연 당일까지의 절차를 설명합니다.

> **실행 파일은 두 개입니다**
> - **Pico 펌웨어:** `h2wake_pico.uf2` 파일 하나입니다. MicroPython과 Thonny는 필요 없습니다. Pi에서 `scripts/install_cpp.sh --with-pico`로 빌드합니다.
> - **보드:** 현재 실물은 **Pico H (RP2040)** 입니다(기본값 `--board pico`). Pico 2 (RP2350)로 바꾸면 `--board pico2`로 빌드합니다. 핀 배치는 같습니다. BOOTSEL 드라이브 이름이 `RPI-RP2`면 Pico H, `RP2350`이면 Pico 2입니다.
> - Pi 앱은 `scripts/run.sh`로 실행합니다. 두 장치 모두 v4로 업데이트하세요.

## 개인별 EAR 보정 및 초기 시험

기존 앱을 종료하고 `cpp/build/h2wake --calibrate-ear`를 실행합니다. 보정 중에는 UART를 열지 않습니다.
평소 거리와 조명에서 양쪽 눈을 자연스럽게 뜨고 카메라를 바라보세요. 표본 40개에서 양쪽 EAR 중 작은 값의 중앙값에 0.70을 곱해 추천합니다.
추천값은 자동 저장되지 않습니다. 눈을 뜬 값보다 0.03 이상 낮고 눈을 감은 값보다 높은지 확인한 뒤 `h2wake.conf`의 `ear_threshold`에 입력하세요.
닫힘 기준은 설정값, 열림 기준은 설정값 + 0.03입니다. 얼굴이 사라지면 팬 명령을 끄고 200ms 이내 누락 구간은 감김 시간에서 제외합니다.
두 눈을 0.5초간 뜨면 다음 사건을 셉니다. 장시간 얼굴이 사라져도 눈 뜸을 확인하기 전에는 새 횟수를 추가하지 않습니다.

`max_frame_age` 기본값은 0.30초입니다. Pi에서 영상을 읽은 직후부터 결과를 소비할 때까지 측정하므로 센서 노출과 드라이버 내부 대기는 포함하지 않습니다.
서보 추적은 20ms 주기이며 EMA 계수 0.4, 최대 속도 28°/s, 가속도 제한 112°/s²입니다. 좌표 갱신이 220ms 넘게 끊기면 적분을 중단합니다.
처음에는 팬과 서보 전원을 분리하고 신호를 확인하세요. 이후 한 축씩 방향과 기계적 한계를 확인하고 마지막에 팬을 연결하세요.
OLED 제목 옆 ERR는 잘못된 수신 패킷 수이며 최대 9999까지 표시합니다.

## 목차

1. 구성과 동작 요약
2. 필요한 부품과 소프트웨어
3. 핀별 배선표
4. 전원 구성과 공통 GND
5. Pi 4B UART 활성화
6. 카메라 연결
7. Pi 4B 앱 설치
8. Pico 2 펌웨어 설치 (UF2, BOOTSEL, 백업)
9. 서보 캘리브레이션과 OLED 설정
10. 실행과 자동 시작
11. 단계별 테스트
12. 오류별 트러블슈팅
13. 시연 당일 체크리스트
14. 부록: 프로토콜·안전 상태·코어 분할

---

## 1. 구성과 동작 요약

```text
카메라 ─▶ Pi 4B (cpp/build/h2wake)
            │  얼굴·눈 인식 → EAR → 졸음 판정
            │  UART 115200 8N1, 70 ms마다 + 상태가 바뀌면 즉시
            ▼  "H <상태> <x> <y> <졸음 횟수>*체크섬"
         Pico 2 (h2wake_pico.uf2)
            ├─ core0: 패킷 수신 → 좌우·상하 서보 추적, 상태 D(졸음)이면 팬 ON
            └─ core1: I2C OLED에 상태 표시
```

- 두 눈을 1.5초(`drowsy_time`) 이상 감으면 **DROWSY**가 됩니다. Pico가 팬을 켜고 OLED의 `DROWSY:` 횟수가 1 늘어납니다.
- 횟수는 Pi 앱을 실행한 시점부터 셉니다. 같은 졸음이 이어지는 동안에는 한 번만 셉니다.
- 카메라나 AI에 문제가 생기거나 Pi 앱이 멈추면 팬은 꺼지고 서보는 추적을 멈춥니다(14장 안전 상태 참고).

## 2. 필요한 부품과 소프트웨어

| 구분 | 항목 |
| --- | --- |
| 보드 | Raspberry Pi 4B (64비트 Raspberry Pi OS Bookworm 이상), Raspberry Pi Pico H (RP2040) 또는 Pico 2 (RP2350) |
| 카메라 | USB 웹캠 또는 CSI 카메라 모듈 |
| 출력 | 위치 제어 서보 2개(좌우·상하), 팬과 3.3V 입력 팬 드라이버(로직 레벨 MOSFET 모듈 권장) |
| 표시 | 128×64 I2C OLED (SSD1309 기본, SSD1306도 지원) |
| 전원 | Pi 4B 정격 어댑터(5V 3A), 서보 전용 5~6V 전원, 팬 전원 |
| 케이블 | Pico용 micro-USB **데이터** 케이블(충전 전용 케이블은 BOOTSEL 드라이브가 보이지 않음), 점퍼선 |

Pi에 설치할 소프트웨어는 `scripts/install_cpp.sh`가 자동으로 받습니다(7장).

## 3. 핀별 배선표

**배선하기 전에 Pi, Pico, 서보 전원, 팬 전원을 모두 끕니다.**

- 핀 번호는 **물리 핀 번호**(보드 위 위치)와 **GPIO 번호**를 함께 적었습니다. 예: Pi 물리 8번 = GPIO14.
- **Pi 4B 헤더:** USB 포트를 아래로 둘 때 왼쪽 위가 1번(3.3V)이고 그 오른쪽이 2번(5V)입니다.
- **Pico:** USB 커넥터를 위로 두고 윗면을 볼 때 왼쪽 위가 1번(GP0), 오른쪽 위가 40번(VBUS)입니다.

### Pi 4B ↔ Pico 2

| 출발 | 도착 | 용도 | 필수 |
| --- | --- | --- | --- |
| **Pi 물리 8번** (GPIO14 TXD) | **Pico 물리 2번** (GP1, UART0 RX) | 상태 패킷 Pi → Pico | 필수 |
| **Pi 물리 10번** (GPIO15 RXD) | **Pico 물리 1번** (GP0, UART0 TX) | 응답(PONG/STAT/로그) Pico → Pi | 권장 |
| **Pi 물리 6번** (GND) | **Pico 물리 3번** (GND) | 신호 기준 GND | 필수 |
| Pi USB 포트 | Pico micro-USB | Pico 전원, 캘리브레이션 콘솔 | 필수 |

- TX는 반대편 RX에 연결합니다(교차 연결). TX끼리 연결하면 통신되지 않습니다.
- 응답선(GPIO15)이 없어도 추적·팬·OLED는 동작합니다. 다만 Pi 화면 아래쪽에 `PICO OK`가 표시되지 않습니다.
- 이전 버전에서 쓰던 **Pi GPIO17 → Pico GP16 팬 신호선은 더 이상 쓰지 않습니다.** 연결되어 있어도 문제는 없지만, 빼 두는 것을 권장합니다.

### Pico 2 ↔ 주변 장치

| Pico 핀 | 연결 | 비고 |
| --- | --- | --- |
| **물리 19번** (GP14) | 좌우(pan) 서보 신호선 | 50Hz PWM |
| **물리 20번** (GP15) | 상하(tilt) 서보 신호선 | 50Hz PWM |
| **물리 22번** (GP17) | 팬 드라이버 IN/SIG | 20 kHz PWM, ON = 듀티 100%, OFF = 0% |
| **물리 23번** (GND) | 팬 드라이버 신호 GND | |
| **물리 6번** (GP4) | OLED **SDA** | I2C0 |
| **물리 7번** (GP5) | OLED **SCL** | I2C0 |
| **물리 5번** (GP3) | OLED **RES** | 리셋. 2.42" SSD1309(7핀) 모듈은 필수. DC·CS는 GND |
| **물리 36번** (3V3 OUT) | OLED **VCC** | OLED가 3.3V 전원을 지원할 때만 |
| **물리 8번** (GND) | OLED **GND** | |
| **물리 18번** (GND) | 서보 전원 (−) | 공통 GND (4장) |

- OLED 모듈이 SPI/I2C 겸용이면 모듈 설명서에 따라 **I2C 모드**로 설정합니다(점퍼나 저항 위치 변경).
- OLED의 SDA·SCL 풀업이 5V에 연결된 모듈은 쓰지 않습니다. 모든 신호는 3.3V 로직입니다.

```text
 Raspberry Pi 4B                Pico 2                         주변 장치
 pin 8  GPIO14 TXD ───────────▶ pin 2  GP1 (UART RX)
 pin 10 GPIO15 RXD ◀─────────── pin 1  GP0 (UART TX)
 pin 6  GND ─────────────────── pin 3  GND
 USB ──────── micro-USB ──────▶ USB (전원)
                                pin 6  GP4  ─────────────────── OLED SDA
                                pin 7  GP5  ─────────────────── OLED SCL
                                pin 5  GP3  ─────────────────── OLED RES
                                pin 36 3V3  ─────────────────── OLED VCC
                                pin 8  GND  ─────────────────── OLED GND
                                pin 19 GP14 ────────────────▶ 좌우 서보 신호
                                pin 20 GP15 ────────────────▶ 상하 서보 신호
                                pin 22 GP17 ────────────────▶ 팬 드라이버 IN
                                pin 23 GND  ─────────────────── 팬 드라이버 GND
                                pin 18 GND  ─────────────────── 서보 전원 (−)
                                            서보 전원 (+) ───── 서보 빨간선
```

## 4. 전원 구성과 공통 GND

1. **서보는 반드시 별도 전원을 씁니다.** Pi나 Pico의 5V·3.3V 핀에서 서보 전원을 끌어오면, 서보가 움직일 때 전압이 떨어져 Pi가 재부팅되거나 카메라가 끊깁니다.
2. **GND는 하나로 묶습니다:** Pi GND, Pico GND, 서보 전원(−), 팬 드라이버 GND. 전원 **+**끼리는 연결하지 않습니다.
3. **서보 전원 용량:** 서보 2개의 stall 전류 합 이상이어야 합니다. 서보 전원 단자에 470~1000µF 커패시터를 병렬로 달면 안정적입니다. 극성에 주의합니다.
4. **팬 드라이버 풀다운:** IN과 GND 사이에 10kΩ 풀다운 저항을 다는 것을 권장합니다. Pico가 재부팅하거나 플래시하는 동안 핀이 떠 있어도 팬이 켜지지 않습니다.
5. **LOW에서 켜지는 팬 드라이버(active-low):** 지원하지 않습니다. HIGH에서 켜지는 모듈을 쓰거나, 펌웨어의 `kFanActiveLevel`을 바꿔 다시 빌드합니다.

**켜는 순서:**
1. 서보 전원
2. 팬 전원
3. Pi 4B (Pico는 Pi USB로 함께 켜짐)

약 2초 뒤 Pico가 서보를 하나씩 중앙으로 보냅니다. 이때 거치대 주변에 손이나 케이블이 없게 합니다. 끌 때는 역순입니다: 앱 종료(Q) → `sudo shutdown -h now` → Pi 전원 → 팬·서보 전원.

## 5. Pi 4B UART 활성화

```sh
cd ~/H2wake
scripts/enable_uart.sh     # 시리얼 로그인 셸 끄기 + UART 켜기. 이미 되어 있으면 아무것도 하지 않음
sudo reboot
ls -l /dev/serial0         # serial0 -> ttyS0 이 보이면 정상
```

수동으로 하려면 `sudo raspi-config` → **Interface Options → Serial Port**에서 로그인 셸은 **No**, 하드웨어는 **Yes**를 고르고 재부팅합니다.

## 6. 카메라 연결

- **USB 웹캠:** 파란색 USB 3.0 포트에 꽂습니다. `v4l2-ctl --list-devices`로 번호를 확인합니다. 웹캠 하나가 video0과 video1 두 개로 보이는 것은 정상이고, 보통 앞 번호를 씁니다.
- **CSI 카메라:** Pi 전원을 끄고 CAMERA 커넥터에 리본 케이블을 끼웁니다. 금속 접점이 HDMI 쪽을 향해야 합니다. 부팅 후 `rpicam-hello --list-cameras`로 확인합니다.
- **설정:** `h2wake.conf`의 `camera`를 `auto`(CSI가 있으면 CSI를 먼저 씀), `csi`, 또는 USB 번호로 정합니다.
- **케이블 고정:** 카메라는 서보와 함께 움직이므로, 가동 범위 끝까지 움직여도 케이블이 당겨지지 않게 여유를 두고 묶습니다.

## 7. Pi 4B 앱 설치

```sh
git clone https://github.com/VERTEX-GIT/H2wake.git ~/H2wake
cd ~/H2wake
scripts/install_cpp.sh --with-pico   # Pico 펌웨어(Pico H)와 Pi 앱 동시 빌드
# Pico 2이면: scripts/install_cpp.sh --with-pico --board pico2
```

스크립트가 하는 일:
1. 빠진 apt 패키지만 설치합니다(`libopencv-dev`, `cmake`, `ninja-build` 등).
2. ONNX Runtime 1.32.0(aarch64)을 `cpp/third_party/onnxruntime`에 받고 SHA256을 확인합니다.
3. `cpp/build`에 빌드한 뒤, 하드웨어 없이 도는 자체 테스트(`h2wake_tests`)와 추론 벤치마크를 실행합니다.
4. `h2wake.conf`가 없을 때만 예제 파일을 복사해 만듭니다.

이 스크립트는 Pico 플래싱, 부팅 설정 변경, 서보·팬 구동을 **하지 않습니다.** 여러 번 실행해도 안전합니다. AI 모델(`cpp/models/*.onnx`)은 저장소에 들어 있어 인터넷 없이도 실행됩니다.

## 8. Pico 2 펌웨어 설치 (UF2, BOOTSEL, 백업)

### 8-1. 백업 후 플래시 (권장)

Pico를 Pi USB에 연결한 상태에서 실행합니다.

```sh
scripts/pico_flash_cpp.sh --backup-only   # 현재 Pico 플래시 전체를 backup/pico-<시각>/ 에 저장
scripts/pico_flash_cpp.sh                 # 백업 → "y" 확인 → 플래시 → 재부팅
```

- `cpp/pico/build-pico/h2wake_pico.uf2`(Pico H)를, 없으면 `cpp/pico/build-pico2/`(Pico 2)를 사용합니다. 연결된 보드와 칩이 다른 UF2는 아무것도 쓰기 전에 거부합니다.
- Pico가 H2WAKE 펌웨어로 동작 중이면 picotool이 BOOTSEL로 자동 전환합니다. 자동 전환이 안 되면 아래 8-2처럼 BOOTSEL 모드로 연결한 뒤 다시 실행합니다.
- `y`를 입력하기 전에는 아무것도 덮어쓰지 않습니다.
- 복구: `picotool load -x backup/pico-<시각>/pico-flash.uf2 -f`

### 8-2. BOOTSEL 모드와 수동 설치

1. Pico의 **BOOTSEL** 버튼을 누른 채 USB 케이블을 꽂고, 1초 뒤 버튼을 뗍니다.
2. PC나 Pi에 BOOTSEL 드라이브가 나타납니다.
3. `h2wake_pico.uf2`를 드라이브에 복사하면 Pico가 자동으로 재부팅합니다.

C++ 펌웨어가 동작 중이면 USB 콘솔에서 `bootsel` 명령으로도 BOOTSEL에 들어갈 수 있습니다(9장). 이전 MicroPython 버전으로 돌아가려면 MicroPython UF2를 같은 방법으로 올리고 `pico/*.py`를 Thonny로 복사합니다.

### 8-3. 부팅 확인

- 부팅 직후 OLED에 `H2WAKE / UART: WAIT / STARTING`이 표시됩니다.
- 약 2초 뒤 서보가 중앙에 붙습니다. 팬은 Pi에서 `DROWSY`가 올 때까지 꺼져 있습니다.

```sh
python3 tools/pico_cli.py --port /dev/ttyACM0 status
```

## 9. 서보 캘리브레이션과 OLED 설정

USB 콘솔에 접속합니다(Pi에서 실행 중인 H2WAKE는 먼저 종료).

```sh
python3 tools/pico_cli.py --port /dev/ttyACM0     # 대화형. help 로 명령 목록
```

| 명령 | 설명 |
| --- | --- |
| `cal` | 캘리브레이션 모드. Pi 패킷을 무시하고 팬을 끕니다. 입력 없이 10분이 지나면 자동으로 끝납니다 |
| `center` / `pan 90` / `tilt 100` | 중앙으로 이동 / 각도 지정 이동 |
| `sweep pan` / `sweep tilt` | 설정된 범위를 천천히 왕복 |
| `set pan min 60` | 값 변경. 키: `min center max direction pulse_0_us pulse_180_us trim_us` |
| `oled ssd1309` / `oled ssd1306` | OLED 컨트롤러 선택 (`oled`만 입력하면 현재 상태) |
| `show` | 현재 설정(서보, OLED) |
| `save` | 플래시에 저장. UF2를 다시 올려도 유지됩니다 |
| `reset-cal` | 기본값으로 되돌림 |
| `fan 3` | 팬을 3초 켬(최대 5초) |
| `end` | 캘리브레이션 종료 |
| `bootsel` | BOOTSEL 모드로 재부팅 |

**순서:**
1. `cal` 입력 후 `pan 90`, `tilt 90`을 보내고, 카메라가 정면을 보는지 확인합니다. 정면이 아니면 `set pan center 95`처럼 중앙값을 조정합니다.
2. `pan 70`처럼 조금씩 바꾸며 걸리기 직전 각도를 찾아 `set pan min ..`, `set pan max ..`로 저장합니다. tilt도 같은 방법으로 합니다.
3. H2WAKE를 실행한 뒤 얼굴을 왼쪽으로 옮겼을 때 카메라가 반대로 가면 `set pan direction -1`로 바꿉니다. tilt도 마찬가지입니다.
4. `save` → `end`.

**기본값** (main의 Python 버전과 같음):
- 좌우 60/90/120°, 상하 65/90/115°
- 펄스 1000~2000µs
- 데드존 ±90, 최대 속도 180°/s (가속 1500°/s²)

**OLED가 바코드(세로 줄무늬)처럼 보일 때:** 실물의 2.42" 모듈(JMD M242, SSD1309 표기)은 `oled ssd1306` → `save`로 설정해야 글자가 나옵니다(2026-12-18 실물 확인).

**OLED가 비어 있을 때:**
- SSD1306 모듈이면 `oled ssd1306` → `save`를 입력합니다.
- `show`의 `oled=` 값이 `none`이면 배선이나 I2C 모드를 확인합니다. 주소(0x3C/0x3D)는 자동으로 찾습니다.

## 10. 실행과 자동 시작

```sh
scripts/run.sh                  # h2wake.conf 사용. 비정상 종료하면 자동 재시작
scripts/run.sh --headless       # 모니터 없이 실행
scripts/run.sh --camera 1       # 옵션은 h2wake.conf보다 우선
cpp/build/h2wake --help         # 전체 옵션
scripts/install_autostart.sh    # 데스크톱 로그인 10초 뒤 자동 시작 (--remove 로 해제)
```

- **종료:** 창에서 `Q`/`Esc` 또는 터미널에서 `Ctrl+C`. 종료할 때 Pico에 `STOPPED`를 보내 팬을 끕니다.
- **화면:** EAR 값, 상태, FPS가 표시되고, 아래쪽에 `AI OK | PICO OK IDLE | FAN off`가 표시됩니다.
- **로그:** `logs/h2wake.log` (2MB × 5개 순환). 30초마다 `STATS fps=… infer_avg=…ms …`가 남습니다.

| 종료 코드 | 의미 | run.sh 동작 |
| --- | --- | --- |
| 0 | 정상 종료 | 재시작 안 함 |
| 1 | 치명적 오류(추론 정지 등) | 3초 뒤 재시작 |
| 2 | 설정 오류 | 재시작 안 함. 메시지를 보고 `h2wake.conf` 수정 |

`h2wake.conf` 주요 설정:

| 키 | 기본값 | 설명 |
| --- | --- | --- |
| `camera` | auto | auto / csi / USB 번호 |
| `pico_port` | /dev/serial0 | 비우면 Pico 없이 화면만 |
| `ear_threshold` | 0.20 | 이보다 작으면 눈 감음 |
| `drowsy_time` | 1.5 | 두 눈 감은 시간(초) → DROWSY |
| `inference_timeout` / `camera_timeout` | 3.0 / 2.0 | 넘으면 안전 상태 |
| `threads` | 2 | 추론 스레드(1~4) |
| `pin_cores` | true | 코어 고정 |

## 11. 단계별 테스트

한 단계씩 확인하고 다음으로 넘어갑니다.

1. **소프트웨어(하드웨어 불필요):** `cpp/build/h2wake_tests` → 마지막 줄 `… tests, 0 failed checks`
2. **Pico 단독:** Pico만 USB로 연결합니다. `python3 tools/pico_cli.py --port /dev/ttyACM0 status` 실행 시 응답이 오고 OLED에 `UART: WAIT`이 보여야 합니다.
3. **서보·팬:** USB 콘솔에서 `cal` → `sweep pan` → `sweep tilt` → `fan 2` → `end`
4. **UART:** 배선 후 `scripts/run.sh` 실행. 화면 아래에 `PICO OK`, OLED에 `UART: ONLINE`이 표시되어야 합니다.
5. **추적·졸음:**
   - 얼굴을 좌우로 움직이면 카메라가 따라와야 합니다.
   - 두 눈을 2초간 감으면 OLED에 `DROWSY` 표시, `FAN: ON`, 횟수 +1이 되고 팬이 돌아야 합니다.
   - 눈을 뜨면 팬이 바로 꺼져야 합니다.
6. **안전 동작:**
   - 졸음 상태에서 `Ctrl+C`로 앱을 끕니다 → 팬 즉시 OFF, OLED `STOPPED`.
   - UART 선을 뽑습니다 → 1.2초 안에 팬 OFF, OLED `UART: LOST`.
   - 카메라를 뽑습니다 → 화면 `NO CAMERA`, 팬 OFF. 다시 꽂으면 자동으로 복구됩니다.
7. **성능:** `cpp/build/h2wake_bench --threads 2`로 `tracked` 시간을 확인합니다. Pi 4B에서 30ms 이하이면 충분합니다.

## 12. 오류별 트러블슈팅

| 증상 | 원인 | 조치 |
| --- | --- | --- |
| `config error: …` 후 종료(코드 2) | `h2wake.conf` 값 오류 | 메시지에 나온 키를 수정 |
| `Pico UART /dev/serial0 unavailable` | UART 미활성화 | 5장 `scripts/enable_uart.sh` 후 재부팅 |
| 화면에 `PICO NO REPLY` | Pico→Pi 응답선 없음 또는 펌웨어 미설치 | 선택 배선이므로 동작에는 지장 없음. OLED가 `ONLINE`이면 정상 |
| OLED가 `UART: WAIT`에 머무름 | Pi TX → Pico RX 배선 문제 | Pi 물리 8번 → Pico 물리 2번, GND 공통 확인 |
| OLED가 꺼져 있음 | 컨트롤러 종류, I2C 모드, 배선 | 9장 `oled ssd1306`, `show`의 `oled=` 확인 |
| 서보가 떨림, Pi 재부팅 | 서보 전원 부족 또는 GND 미공통 | 4장 확인, 커패시터 추가 |
| 카메라가 얼굴 반대 방향으로 감 | direction 부호 | 9장 `set pan direction -1` |
| `error while loading shared libraries: libonnxruntime.so` | ONNX Runtime 폴더 이동·삭제 | `scripts/install_cpp.sh` 재실행 |
| 로그에 `inference stalled` 반복 | 과열·스로틀링 | `vcgencmd measure_temp` 확인, 방열판·팬 추가, `threads = 1` |
| CSI `감지되지 않았습니다` | 케이블 방향·잠금 | 6장 확인, `rpicam-hello --list-cameras` |
| `No desktop display found` | SSH 등 화면 없는 환경에서 실행 | 데스크톱에서 실행하거나 `--headless` |
| Pico가 반복해서 재부팅 | 펌웨어 오류 → 워치독 | USB 콘솔 부팅 로그 확인, 백업 UF2로 복구 |

## 13. 시연 당일 체크리스트

**전날**
- [ ] `git pull` → `scripts/install_cpp.sh --with-pico` → 테스트 통과
- [ ] Pico 백업(`scripts/pico_flash_cpp.sh --backup-only`)과 UF2를 USB 메모리에도 복사
- [ ] 캘리브레이션 `save` 완료, 재부팅 뒤에도 유지되는지 확인
- [ ] 11장 1~7단계 전체 통과

**현장 도착 후**
- [ ] 4장 순서대로 전원 켜기, 서보가 중앙에 붙는지 확인
- [ ] 조명 확인: 얼굴이 역광이면 EAR이 흔들립니다. 정면 조명이 좋습니다.
- [ ] 눈을 감아 DROWSY → 팬 ON → 눈 뜸 → 팬 OFF를 3회 반복
- [ ] OLED 횟수 확인. 시연 시작 전에 `scripts/run.sh`를 다시 시작하면 0부터 셉니다.

**문제가 생기면**
- 앱 재시작: `Q` → `scripts/run.sh`
- UART 버전 불일치 시 양쪽 모두 v4인지 확인하세요.
- Pico 복구: BOOTSEL → 백업 UF2

## 14. 부록: 프로토콜·안전 상태·코어 분할

### UART 프로토콜 4

상태 패킷 `H <code> <x> <y> <count> <seq>*CCCC`의 끝에 LF를 붙입니다.
코드는 N(얼굴 없음), I(판정 불가), O(한쪽 감김), C(두 눈 감김), A(깨어 있음), D(졸음), S(종료)입니다.
좌표는 −1000~1000이며 N과 S는 2000 2000입니다. CCCC는 H부터 seq 끝까지의 CRC-16/CCITT-FALSE입니다.
seq는 0~65535로 순환합니다. 중복·역순 상태는 버리고 유효 상태가 1.2초간 없으면 다음 유효 패킷으로 재동기화합니다.
진단용 P, S, X 명령과 응답은 기존 XOR 형식을 유지합니다. UART 상태 패킷에는 구버전 예외를 허용하지 않습니다.

### 안전 상태

| 상황 | Pi 앱 | Pico |
| --- | --- | --- |
| 카메라 프레임 없음(2초) | 화면 `NO CAMERA`, `N` 전송, 카메라 재연결 시도 | 팬 OFF, 추적 정지, 5초 뒤 서보 중앙 복귀 |
| AI 추론 오류·지연(3초) | 화면 `AI ERROR`, `N` 전송, 모델 다시 로드 | 팬 OFF, 추적 정지, 5초 뒤 서보 중앙 복귀 |
| 추론이 계속 멈춤 | 종료 코드 1 → run.sh가 재시작 | 패킷이 끊기므로 1.2초 뒤 팬 OFF |
| Pi 앱 정상 종료 | `S` 전송 | 팬 OFF, OLED `STOPPED` |
| Pi 앱 충돌·UART 단선 | — | 1.2초 뒤 팬 OFF, 좌표가 끊긴 뒤 400ms에 HOLD, 이후 5초 뒤 중앙 복귀, OLED `LOST` |
| Pico 펌웨어 오류 | — | 팬 OFF, 서보 신호 LOW, 워치독 재부팅 |
| OLED 고장·미연결 | — | core1만 영향을 받고 서보·팬은 계속 동작 |

### 코어 분할

| 보드 | 코어 | 하는 일 |
| --- | --- | --- |
| Pi 4B | 0 | 카메라 캡처(최신 프레임 하나만 유지) |
| Pi 4B | 1 | 제어(졸음 판정, UART), 화면 |
| Pi 4B | 2-3 | ONNX Runtime 추론. 얼굴을 추적하는 동안에는 검출 단계를 건너뜀 |
| Pico | core0 | UART 수신, 서보, 팬, USB 콘솔, 워치독 |
| Pico | core1 | OLED(I2C). 멈춰도 core0에는 영향 없음 |
