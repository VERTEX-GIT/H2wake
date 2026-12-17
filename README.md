# H2WAKE 얼굴 추적 · Pi 4B + Pico H

카메라가 서보와 함께 움직이는 2축 거치대용입니다. Pi 4B가 얼굴 중심 좌표를 GPIO UART로 보내면 Pico H가 좌우·상하 위치 서보를 움직입니다. 중앙 근처에서는 움직임을 멈추고, 좌표가 끊기면 Pico와 서보에 전원이 공급되는 동안 마지막 각도를 유지합니다.

## 배선

두 보드와 서보의 전원을 끄고 **3.3V UART**로 배선합니다.

| Pi 4B | Pico H |
| --- | --- |
| GPIO14 TX (물리 8번) | GP1 RX (물리 2번) |
| GPIO15 RX (물리 10번) | GP0 TX (물리 1번) |
| GND (물리 9번) | GND (물리 3번) |

카메라 추적 좌표는 Pi에서 Pico 방향으로만 보냅니다. Pico의 GP0 TX에서 Pi의 GPIO15 RX로 가는 선은 현재 코드에서는 선택입니다. 두 보드에 각자 전원이 공급되도록 하고 UART에 전원선을 연결하지 마세요. [Raspberry Pi 공식 UART 배선](https://pip-assets.raspberrypi.com/categories/610-raspberry-pi-pico/documents/RP-008355-DS-1-raspberry-pi-pico-python-sdk.pdf#page=11)

| Pico H | 연결 |
| --- | --- |
| GP14 (물리 19번) | 좌우 서보 신호 |
| GP15 (물리 20번) | 상하 서보 신호 |
| GND (예: 물리 18번) | 서보 외부 전원의 GND |
| GP16 (물리 21번), GP17 (물리 22번) | 기존 팬 신호 입력과 팬 드라이버 출력 |

두 서보는 3.3V PWM 신호를 받아들이는 위치 제어용 서보를 기준으로 합니다. 서보에는 정격에 맞는 별도 전원을 사용하고, 서보 전원선을 Pico의 3V3 핀에 연결하지 마세요. [Pico 핀 배치](https://pip-assets.raspberrypi.com/categories/610-raspberry-pi-pico/documents/RP-008309-DS-1-Pico-R3-A4-Pinout.pdf) · [MicroPython PWM 문서](https://docs.micropython.org/en/latest/library/machine.PWM.html)

## Pico H에 업로드

Pico용 MicroPython이 설치된 상태에서 USB 데이터 케이블과 Thonny를 사용해 `pico/main.py`를 Pico에 `main.py` 이름으로 저장합니다. 기존 코드가 있으면 먼저 백업하세요. Pico는 재시작하면 새 코드를 실행합니다. [Pico MicroPython 설치](https://www.raspberrypi.com/documentation/microcontrollers/micropython.html)

## Pi 4B에서 실행

1. `sudo raspi-config`의 **Interface Options → Serial Port**에서 로그인 셸은 **No**, 시리얼 하드웨어는 **Yes**를 선택하고 재부팅합니다. [Raspberry Pi OS 시리얼 설정](https://www.raspberrypi.com/documentation/computers/configuration.html#enable-or-disable-serial-port)
2. 이 패키지의 `main.py`와 `pico_tracking.py`를 기존 `~/Downloads/H2WAKE`에 복사합니다. 이전 USB 버전을 복사한 적이 있다면 Pico와 Pi 양쪽 모두 이 버전을 사용하세요.
3. Pi에서 실행 중인 H2WAKE를 Q 또는 Esc로 종료하고, 터미널에서 아래 명령을 실행합니다.

```sh
cd ~/Downloads/H2WAKE
ls -l /dev/serial0
python3 main.py --camera 0 --pico-port /dev/serial0
```

두 보드의 UART는 115200 baud, 8N1을 사용합니다. `serial` 모듈이 없는 Pi에서는 `sudo apt install python3-serial`로 설치합니다. 기존 팬 배선도 연결했다면 실행 명령 끝에 `--gpio 17`을 붙이세요.

## 조립 후 첫 시험

서보는 첫 얼굴 좌표를 받을 때 중앙으로 이동합니다. 거치대가 걸리지 않는 자세에서 시작하세요. 기본 이동 범위는 좌우 60~120도, 상하 65~115도입니다. 얼굴에서 멀어지는 축은 Pico 코드에서 `PAN_DIRECTION` 또는 `TILT_DIRECTION`을 `-1`로 바꿔 다시 저장하세요. `PAN_LIMITS`와 `TILT_LIMITS`는 각각 최소·중앙·최대 각도이고, 기본 PWM은 50Hz와 명목 1.0~2.0ms 펄스입니다. 실제 회전 범위와 펄스 폭은 서보 사양과 거치대에 맞추세요.

## 처음 설치하는 Pi 4B

Raspberry Pi OS 64비트에서 카메라와 GPIO는 시스템 Python으로 실행합니다. Face Landmarker는 Pi 4B에서 추론을 확인한 MediaPipe 0.10.18을 Python 3.12 환경에서 실행합니다. [MediaPipe ARM64 호환성 안내](https://developers.google.com/edge/mediapipe/solutions/build_python)

```sh
sudo apt install python3-venv python3-opencv python3-numpy python3-gpiozero python3-lgpio python3-picamera2 python3-serial
python3 -m venv .setup
.setup/bin/python -m pip install uv
.setup/bin/uv venv --python 3.12 .inference
.setup/bin/uv pip install --python .inference/bin/python --only-binary=:all: -r requirements.txt
```

명령은 저장소를 내려받은 디렉터리에서 실행합니다. 첫 실행에는 인터넷 연결이 필요합니다. H2WAKE가 Google의 MediaPipe 모델 저장소에서 `face_landmarker.task`를 받아 프로젝트 폴더에 저장합니다.
