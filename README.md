# H2WAKE 졸음 감지 · 얼굴 추적 (Pi 4B + Pico H)

Raspberry Pi 4B가 카메라로 눈 감김(EAR)을 판정해 졸음이면 팬을 켜고, 얼굴 위치를 GPIO UART로 Pico H에 보내 2축(좌우·상하) 서보 거치대가 얼굴을 따라가게 합니다.

**설치·배선·업로드·캘리브레이션·테스트·당일 체크리스트는 [docs/DEPLOYMENT_GUIDE.md](docs/DEPLOYMENT_GUIDE.md)를 따르세요.**

## `main.py`가 두 개입니다

| 파일 | 실행 장소 | 방법 |
| --- | --- | --- |
| `pico/main.py` | **Pico H** | Thonny로 Pico에 `main.py`라는 이름으로 저장 |
| `main.py` (맨 위) | **Pi 4B** | `scripts/run.sh` |

## 빠른 시작 (Pi 4B, Raspberry Pi OS 64bit)

```sh
git clone https://github.com/VERTEX-GIT/H2wake.git && cd H2wake
scripts/install.sh                      # 패키지, .inference(Py3.12+MediaPipe), 모델, h2wake.conf
scripts/enable_uart.sh && sudo reboot   # UART 켜기, 시리얼 콘솔 끄기 (한 번)
python3 tools/check_env.py --ai         # 사전 점검
scripts/run.sh                          # 실행 (오류 시 자동 재시작, Q로 종료)
```

## C++ 버전 (`cpp/`)

같은 기능을 C++로 옮긴 버전입니다. UART 프로토콜이 같아 Python 버전과 섞어 써도 됩니다.

- Pico: `h2wake_pico.uf2` (core0 서보·UART, core1 팬 감시, 워치독)
- Pi: `cpp/build/h2wake` (core0 캡처 · core1 제어 · core2-3 ONNX Runtime 추론)

```bash
scripts/install_cpp.sh --with-pico   # 빌드 + 자체 테스트
scripts/pico_flash_cpp.sh            # Pico 백업 후 플래시 (확인 질문 있음)
scripts/run.sh --cpp
```

자세한 내용: [docs/DEPLOYMENT_GUIDE_CPP.md](docs/DEPLOYMENT_GUIDE_CPP.md)

## 배선 요약

| Pi 4B | Pico H | 용도 |
| --- | --- | --- |
| 물리 8 (GPIO14 TXD) | 물리 2 (GP1 RX) | 얼굴 좌표 |
| 물리 10 (GPIO15 RXD) | 물리 1 (GP0 TX) | Pico 응답 (권장) |
| 물리 6 (GND) | 물리 3 (GND) | 공통 GND |
| 물리 11 (GPIO17) | 물리 21 (GP16) | 팬 heartbeat |
| — | 물리 22 (GP17) → 팬 드라이버 IN | 팬 |
| — | 물리 19 (GP14) / 20 (GP15) → 좌우 / 상하 서보 신호 | 서보 |

서보는 별도 전원을 쓰고, 모든 GND를 공통으로 연결합니다. 자세한 내용은 가이드 6·8절.

## 구성

| 파일 | 역할 |
| --- | --- |
| `main.py` | Pi 메인 루프: 카메라 → 추론 → 졸음 판정 → 팬/서보 출력, 안전 상태, 로그 |
| `camera.py` | USB(OpenCV)/CSI(Picamera2) 캡처 스레드, 자동 재연결 |
| `landmarks.py` | MediaPipe Face Landmarker 별도 프로세스(.inference), 타임아웃·자동 재시작 |
| `drowsiness.py` | EAR 계산, 졸음 판정 |
| `pico_tracking.py` | Pico UART 링크: 체크섬 패킷, 재연결, ping/상태 |
| `fan_signal.py` | 팬 heartbeat GPIO 출력 (UART와 독립) |
| `uart_protocol.py` | UART 줄 프로토콜 (Pico 펌웨어와 동일) |
| `h2wake_config.py`, `h2wake.conf.example` | 설정 (EAR 임계값, 졸음 시간, 카메라, 포트 등) |
| `model_store.py` | 모델 다운로드·SHA-256 검증 |
| `pico/main.py` | Pico H MicroPython 펌웨어: 서보·팬·캘리브레이션·워치독 |
| `scripts/` | 설치, 실행, UART 설정, 자동 실행, Pico 업로드/백업, 테스트 |
| `tools/` | 환경 점검, 카메라 점검, Pico CLI(테스트·캘리브레이션), heartbeat 테스트 |
| `tests/` | 하드웨어 없이 실행하는 테스트 (`scripts/run_tests.sh`) |

## 테스트 (하드웨어 불필요)

```sh
scripts/run_tests.sh
```
