# H2WAKE · Pi 4B + Pico (C++)

Pi 4B가 카메라로 눈을 보고 졸음을 판정합니다. 두 눈을 1.5초 넘게 감으면 Pico 2가 팬을 켜고, OLED의 졸음 횟수를 1 올립니다. 카메라는 2축 서보 거치대에 달려 있어 얼굴을 따라 움직입니다.

**설치·배선·플래시·캘리브레이션·테스트·당일 체크리스트: [docs/DEPLOYMENT_GUIDE.md](docs/DEPLOYMENT_GUIDE.md)**

## 빠른 시작 (Pi 4B, Raspberry Pi OS 64bit)

~~~sh
git clone https://github.com/VERTEX-GIT/H2wake.git ~/H2wake && cd ~/H2wake
scripts/enable_uart.sh && sudo reboot      # 처음 한 번
scripts/install_cpp.sh --with-pico         # 두 장치 빌드 및 자체 테스트
scripts/pico_flash_cpp.sh                  # Pico 백업 → 확인 → UF2 플래시
scripts/run.sh
~~~

## 구성

| 보드 | 코어 | 하는 일 |
| --- | --- | --- |
| Pi 4B | 0 / 1 / 2-3 | 카메라 캡처 / 졸음 판정·UART·화면 / ONNX Runtime 얼굴 랜드마크 추론 |
| Pico 2 | core0 | UART 수신, 좌우·상하 서보, 팬(GP17), USB 콘솔, 워치독 |
| Pico 2 | core1 | I2C OLED 상태 표시 (멈춰도 core0은 계속 동작) |

OLED에는 `UART: WAIT / ONLINE / LOST`, 상태, `FAN`, `TRACK`, `DROWSY` 누적 횟수가 표시됩니다. 1.2초 동안 유효한 패킷이 없으면 팬은 꺼지고 서보는 좌표 수신 후 220ms까지만 추적하고 400ms에 HOLD로 전환합니다. HOLD 5초 후 중앙으로 복귀합니다.

| 경로 | 내용 |
| --- | --- |
| `cpp/pi` | Pi 4B 앱 (`cpp/build/h2wake`) |
| `cpp/pico` | Pico 펌웨어 (`h2wake_pico.uf2`; Pico H는 `cpp/pico/build-pico/`, Pico 2는 `build-pico2/`) |
| `cpp/common/protocol.hpp` | UART 프로토콜 4 (양쪽 공용) |
| `cpp/models` | MediaPipe Face Landmarker를 ONNX로 변환한 모델 |
| `cpp/tests` | 하드웨어 없이 도는 테스트 (`cpp/build/h2wake_tests`) |
| `main.py`, `pico/*.py` | 이전 Python 버전 (v4와 호환되지 않음) |

## 배선 요약

| Pi 4B | Pico 2 |
| --- | --- |
| 물리 8번 GPIO14 TX | 물리 2번 GP1 RX |
| 물리 10번 GPIO15 RX (권장) | 물리 1번 GP0 TX |
| 물리 6번 GND | 물리 3번 GND |
| USB | micro-USB (전원·콘솔) |

| Pico 2 | 주변 장치 |
| --- | --- |
| GP4 / GP5 (물리 6 / 7번) | OLED SDA / SCL (SSD1309 기본, `oled ssd1306` 명령으로 변경) |
| GP14 / GP15 (물리 19 / 20번) | 좌우 / 상하 서보 신호 |
| GP17 (물리 22번) | 팬 드라이버 입력 (HIGH = ON) |

서보와 팬은 별도 전원을 쓰고 GND를 공통으로 묶습니다. 자세한 내용은 가이드 3~4장에 있습니다.

## 개발 PC에서 테스트

~~~sh
cmake -S cpp -B cpp/build -G Ninja -DONNXRUNTIME_ROOT=<ONNX Runtime 경로>
cmake --build cpp/build && cpp/build/h2wake_tests
~~~

## v4 전환 안내

Pi 앱과 Pico 펌웨어를 함께 업데이트하세요. 이전 Python 송신기(프로토콜 3)는 사용할 수 없습니다. `cpp/pico/prebuilt/h2wake_pico.uf2`는 Pico H(RP2040)용 최신 빌드이며, BOOTSEL 모드의 `RPI-RP2` 드라이브에 복사하면 됩니다. 새 보드는 서보 방향·한계각과 `oled ssd1306`을 설정한 뒤 `save`해야 합니다. Pico H(RP2040, 현재 실물)와 Pico 2(RP2350) 모두 `scripts/install_cpp.sh --with-pico [--board pico2]`로 빌드합니다.
개인별 EAR 설정과 시운전 방법은 [배포 가이드](docs/DEPLOYMENT_GUIDE.md)를 참고하세요.
