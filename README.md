# H2WAKE · Pi 4B + Pico H 듀얼코어

Pi 4B에서 USB/CSI 카메라의 얼굴과 눈을 감지합니다. 양쪽 눈이 연속 1.5초 이상 감기면 졸음 상태를 켜고 횟수를 한 번 증가시킵니다. 얼굴 위치, 감지 상태, 누적 횟수는 UART 한 링크로 전송합니다.

| Pico H 작업 | 담당 |
| --- | --- |
| 코어 0 | UART 수신, 팬 출력, 좌우·상하 서보 제어 |
| 코어 1 | I2C OLED 구동 및 상태 표시 |

OLED는 잠금으로 보호한 상태 값만 읽습니다. OLED가 없거나 I2C 통신에 실패해도 코어 0은 제어를 계속합니다. 두 코어는 하나의 RP2040에 있고 메모리와 MicroPython 런타임을 공유합니다. [MicroPython RP2 듀얼코어 예제](https://github.com/micropython/micropython/blob/master/examples/rp2/pio_uart_rx.py)

OLED에는 `UART: WAIT / ONLINE / LOST`, 눈 감김 판정, `FAN`, `TRACK`, `DROWSY` 누적 횟수가 표시됩니다. 횟수는 **Pi에서 H2WAKE를 실행한 시점부터** 셉니다. 같은 상태가 여러 패킷으로 들어와도 중복 집계하지 않습니다. 약 1.2초 동안 유효한 UART 패킷이 없으면 팬은 꺼지고 서보는 마지막 위치를 유지합니다.

## 연결

두 보드와 서보 전원을 끈 뒤 배선하세요.

| Pi 4B | Pico H |
| --- | --- |
| BCM GPIO14 TX (물리 8번) | GP1 RX (물리 2번) |
| GND (물리 9번) | GND (물리 3번) |

현재 프로토콜은 Pi 4B에서 Pico H로 좌표와 상태를 보냅니다. 리턴 선이 필요한 확장을 할 때는 Pico GP0 TX(물리 1번)를 Pi GPIO15 RX(물리 10번)에 연결할 수 있습니다. UART는 3.3V 신호, 115200 baud, 8N1을 사용합니다. [Raspberry Pi 공식 UART 배선](https://pip-assets.raspberrypi.com/categories/610-raspberry-pi-pico/documents/RP-008355-DS-1-raspberry-pi-pico-python-sdk.pdf#page=11)

| Pico H | 주변 장치 |
| --- | --- |
| GP4 (물리 6번) | OLED SDA |
| GP5 (물리 7번) | OLED SCL |
| GND (예: 물리 8번) | OLED GND 및 주변 장치의 신호 기준 GND |
| 3V3(OUT), 물리 36번 | 3.3V 전원을 지원하는 OLED의 VCC |
| GP14 (물리 19번) | 좌우 서보 PWM |
| GP15 (물리 20번) | 상하 서보 PWM |
| GP17 (물리 22번) | 3.3V 제어 입력을 지원하는 팬 드라이버 |

OLED는 기본으로 **SSD1309 128×64, I2C**를 사용합니다. SSD1306 모듈이면 `pico/oled_status.py`의 `OLED_CONTROLLER`를 바꾸세요. I2C 주소는 `0x3C` 또는 `0x3D`를 자동으로 확인하며, 모듈이 SPI/I2C 겸용이면 모듈 사양에 맞춰 I2C 모드로 설정합니다. OLED 모듈의 SDA·SCL이 3.3V 로직과 호환되는지 확인하세요. [2.42인치 OLED 인터페이스 예시](https://www.waveshare.com/wiki/2.42inch_OLED_Module)

팬과 서보는 정격 전원으로 구동하세요. 팬은 드라이버를 사용하고, 서보는 위치 제어형을 사용합니다. 모터 전원은 Pico의 GPIO나 3V3 핀으로 공급하지 않습니다. 팬 입력이 LOW일 때 켜지는 드라이버는 `FAN_ACTIVE_LEVEL = 0`으로 설정합니다. [Pico 핀 배치](https://pip-assets.raspberrypi.com/categories/610-raspberry-pi-pico/documents/RP-008309-DS-1-Pico-R3-A4-Pinout.pdf)

## 설치 및 실행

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
