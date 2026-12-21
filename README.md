# H2WAKE · Raspberry Pi 4 Model B 8GB (C++)

Pi 4B가 카메라로 눈을 보고 졸음을 판정합니다. 두 눈을 설정 시간보다 오래 감으면 팬을 켜고 OLED의 졸음 횟수를 올립니다. 두 서보가 얼굴을 따라 움직입니다.

앱은 Raspberry Pi 4 Model B 8GB에서 실행됩니다. 시작할 때 보드 리비전으로 모델과 메모리 용량을 확인한 뒤 카메라와 GPIO를 엽니다. Raspberry Pi OS 64비트가 필요합니다.

## 설치 및 실행

[Pi 4B 8GB 배선과 PWM·I²C 설정](docs/PI4_DIRECT.md)을 먼저 적용하세요.

```sh
scripts/install_cpp.sh
sudo bash scripts/prepare_pi_direct.sh
scripts/run.sh
```

화면 없이 실행할 때는 `scripts/run.sh --headless`를 사용하세요. 눈 감김 임계값을 보정할 때는 `cpp/build/h2wake --calibrate-ear`를 실행하세요. 보정 중에는 팬과 서보를 작동시키지 않습니다.

| 경로 | 내용 |
| --- | --- |
| `cpp/pi` | Pi 4B 앱 (`cpp/build/h2wake`) |
| `cpp/pico` | Pico 2 펌웨어 (`h2wake_pico.uf2`, 빌드 경로는 `cpp/pico/build-pico2/`) |
| `cpp/common/protocol.hpp` | UART 프로토콜 4 (양쪽 공용) |
| `cpp/models` | MediaPipe Face Landmarker를 ONNX로 변환한 모델 |
| `cpp/tests` | 하드웨어 없이 도는 테스트 (`cpp/build/h2wake_tests`) |
| `main.py`, `pico/*.py` | 이전 Python 버전 (v4와 호환되지 않음) |

## 개발 PC에서 테스트

~~~sh
cmake -S cpp -B cpp/build -G Ninja -DONNXRUNTIME_ROOT=<ONNX Runtime 경로>
cmake --build cpp/build && cpp/build/h2wake_tests
~~~

기존 Pico 배선과 플래시 문서는 [이전 구성 가이드](docs/DEPLOYMENT_GUIDE.md)에서 볼 수 있습니다.
