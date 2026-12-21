# H2WAKE Pi 4B 단독 모드

Pi 4B에서 USB 카메라 영상으로 눈과 얼굴을 인식하고, 팬 스위치와 2축 서보, SSD1309 I²C OLED를 제어합니다. OLED에 졸음 감지 횟수와 상태를 표시합니다. 이전처럼 Pico를 사용할 경우 기존 실행 방식을 사용합니다.

## 배선

Pi와 모터 공급 전원을 모두 끄고 고장 난 Pico를 전원, GND, 신호선에서 분리하세요. 닫을 때 쇼트가 났다면 케이스와 닿는 납땜면과 벗겨진 선부터 확인하세요. 서보는 시작할 때 중앙으로 움직이므로 기구가 걸리지 않는지도 확인하세요.

| 기능 | Pi 4B BCM | 물리 핀 |
| --- | --- | --- |
| 팬 MOSFET 제어 입력 | GPIO17 | 11 |
| 좌우 서보 신호 | GPIO18 | 12 |
| 상하 서보 신호 | GPIO19 | 35 |
| OLED SDA | GPIO2 | 3 |
| OLED SCL | GPIO3 | 5 |
| OLED 전원 (3.3 V 호환 모듈) | 3.3 V | 1 |
| 공통 GND (예시) | GND | 6 |

GPIO17은 3.3 V HIGH로 동작하는 MOSFET 모듈의 신호 입력에 연결합니다. 부팅 중에도 팬이 꺼지도록 입력 풀다운이 있는 모듈을 쓰거나, 모듈 제조사의 배선에 맞게 입력 풀다운을 확인하세요. 팬과 서보에는 정격에 맞는 외부 전원을 쓰고 그 전원의 GND를 Pi GND와 연결하세요. Pi 물리 4번은 5 V 전원입니다. 모터 전원에는 외부 전원을 사용하세요. OLED는 I²C가 선택되어 있고, SDA/SCL 풀업이 3.3 V인지 확인하세요.

## 설정 및 실행

Pi의 `/boot/firmware/config.txt` (이전 Raspberry Pi OS에서는 `/boot/config.txt`)에서 적용되는 `[all]` 구간에 아래 설정을 넣고 재부팅합니다. 기존 `dtparam=audio=on` 항목은 `off`로 변경하세요. 서보와 온보드 아날로그 오디오가 PWM을 공유합니다.

```ini
dtparam=i2c_arm=on
dtparam=audio=off
dtoverlay=pwm-2chan,pin=18,func=2,pin2=19,func2=2
```

기존 Pi 설치에서 프로젝트 루트로 이동한 뒤 실행합니다.

```bash
cmake --build cpp/build -j2
sudo bash scripts/prepare_pi_direct.sh
scripts/run.sh --pi-direct
```

화면 없이 실행하려면 `--headless`를 추가합니다. 설정을 저장하려면 `h2wake.conf`의 H2WAKE 구간에 `pi_direct = true`를 넣습니다. 부팅 후 PWM 준비 명령을 한 번 실행해야 합니다. 앱 실행 계정에 `/dev/gpiochip0` 및 `/dev/i2c-1` 접근 권한이 필요합니다. OLED가 연결돼 있지 않아도 팬·서보 제어는 계속합니다.

팬 신호는 눈 감김이 설정 시간을 넘겨 졸음 상태일 때 HIGH가 됩니다. 카메라 상태 갱신이 1.2초 이상 끊기면 제어 스레드가 팬을 끕니다. 별도 MCU 하드웨어 워치독은 없으므로, 시스템 자체가 멈추거나 전원이 내려갈 때의 팬 기본 상태는 MOSFET 모듈의 입력 풀다운으로 확보하세요.
