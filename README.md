# H2WAKE · Pi 4B + Pico H (C++)

Pi 4B가 카메라로 눈을 보고 졸음을 판정합니다. 두 눈을 1.5초 넘게 감으면 Pico H가 팬을 켜고, OLED의 졸음 횟수를 1 올립니다. 카메라는 2축 서보 거치대에 달려 있어 얼굴을 따라 움직입니다.

**설치·배선·플래시·캘리브레이션·테스트·당일 체크리스트: [docs/DEPLOYMENT_GUIDE.md](docs/DEPLOYMENT_GUIDE.md)**

## 빠른 시작 (Pi 4B, Raspberry Pi OS 64bit)

~~~sh
git clone https://github.com/VERTEX-GIT/H2wake.git ~/H2wake && cd ~/H2wake
scripts/enable_uart.sh && sudo reboot      # 처음 한 번
scripts/install_cpp.sh                     # 빌드 + 자체 테스트
scripts/pico_flash_cpp.sh                  # Pico 백업 → 확인 → UF2 플래시
scripts/run.sh
~~~

## 구성

| 보드 | 코어 | 하는 일 |
| --- | --- | --- |
| Pi 4B | 0 / 1 / 2-3 | 카메라 캡처 / 졸음 판정·UART·화면 / ONNX Runtime 얼굴 랜드마크 추론 |
| Pico H | core0 | UART 수신, 좌우·상하 서보, 팬(GP17), USB 콘솔, 워치독 |
| Pico H | core1 | I2C OLED 상태 표시 (멈춰도 core0은 계속 동작) |

OLED에는 `UART: WAIT / ONLINE / LOST`, 상태, `FAN`, `TRACK`, `DROWSY` 누적 횟수가 표시됩니다. 1.2초 동안 유효한 패킷이 없으면 팬은 꺼지고 서보는 마지막 위치를 유지합니다.

| 경로 | 내용 |
| --- | --- |
| `cpp/pi` | Pi 4B 앱 (`cpp/build/h2wake`) |
| `cpp/pico` | Pico H 펌웨어 (`h2wake_pico.uf2`, 미리 빌드한 파일은 `cpp/pico/prebuilt/`) |
| `cpp/common/protocol.hpp` | UART 프로토콜 3 (양쪽 공용) |
| `cpp/models` | MediaPipe Face Landmarker를 ONNX로 변환한 모델 |
| `cpp/tests` | 하드웨어 없이 도는 테스트 (`cpp/build/h2wake_tests`) |
| `main.py`, `pico/*.py` | 이전 Python 버전 (예비용, 아래) |

## 배선 요약

| Pi 4B | Pico H |
| --- | --- |
| 물리 8번 GPIO14 TX | 물리 2번 GP1 RX |
| 물리 10번 GPIO15 RX (권장) | 물리 1번 GP0 TX |
| 물리 6번 GND | 물리 3번 GND |
| USB | micro-USB (전원·콘솔) |

| Pico H | 주변 장치 |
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

## Python 버전 (예비용)

C++ Pico 펌웨어는 Python Pi 앱(`main.py`)이 보내는 체크섬 없는 `H` 패킷도 받습니다. 그래서 Pi 쪽만 Python으로 돌릴 수 있습니다. 아래는 Python 버전의 원래 설명입니다.


1. Pico H용 MicroPython에서 `pico/main.py`, `pico/servo_axis.py`, `pico/oled_status.py`를 **Pico 기기의 루트**에 복사하고 재시작합니다. 이전 `main.py`가 있으면 먼저 백업합니다. [MicroPython 설치](https://www.raspberrypi.com/documentation/microcontrollers/micropython.html)
2. 기존 Pi 4B 설치에서는 이 패키지의 `main.py`와 `pico_tracking.py`를 `~/Downloads/H2WAKE`에 복사합니다. 이전 H2WAKE 미리보기 창에서 Q나 Esc로 웹캠을 해제합니다.
3. `raspi-config`의 시리얼 로그인 셸은 끄고 시리얼 하드웨어는 켠 뒤 재부팅합니다. 최신 Pico 펌웨어는 팬 및 서보 명령을 모두 UART에서 받으므로 이전 팬 신호선 GP16은 필요하지 않습니다. [Raspberry Pi OS 시리얼 설정](https://www.raspberrypi.com/documentation/computers/configuration.html#enable-or-disable-serial-port)

~~~sh
cd ~/Downloads/H2WAKE
python3 main.py --camera 0 --pico-port /dev/serial0
~~~

Pi 카메라 모듈은 `--camera csi`, USB 카메라는 해당 장치 번호를 사용합니다. 처음 설치하는 Pi 4B에서는 Raspberry Pi OS 64비트의 시스템 카메라 모듈과 Python 3.12 추론 환경을 준비합니다. 아래 명령은 이 패키지를 푼 디렉터리에서 실행합니다.

~~~sh
sudo apt install python3-venv python3-opencv python3-numpy python3-gpiozero python3-lgpio python3-picamera2 python3-serial
python3 -m venv .setup
.setup/bin/python -m pip install uv
.setup/bin/uv venv --python 3.12 .inference
.setup/bin/uv pip install --python .inference/bin/python --only-binary=:all: -r requirements.txt
~~~

서보 거치대가 움직일 공간을 확인한 뒤 처음 얼굴을 보여주세요. 서보는 첫 좌표를 받을 때 중앙에서 시작합니다. 카메라가 얼굴에서 멀어지는 쪽으로 움직이면 해당 축의 `PAN_DIRECTION` 또는 `TILT_DIRECTION` 부호를 바꾸세요. 물리적 한계에 맞게 `PAN_LIMITS`와 `TILT_LIMITS`를 설정합니다.

첫 실행에는 인터넷 연결이 필요합니다. H2WAKE가 공식 MediaPipe 모델을 내려받습니다.
