# H2WAKE C++ 버전 배포 가이드

이 문서는 **C++ 버전** 설치·실행 방법만 다룬다. 배선, UART 활성화, 전원, 카메라 연결, 캘리브레이션 절차, 당일 체크리스트는 Python 버전과 같으므로 [DEPLOYMENT_GUIDE.md](DEPLOYMENT_GUIDE.md)의 6~9장, 11~14장을 그대로 따른다.

> **헷갈리기 쉬운 점**
> - **Pico 펌웨어(C++)**는 `h2wake_pico.uf2` **파일 하나**다. 미리 빌드된 파일이 `cpp/pico/prebuilt/`에 있고, 직접 빌드하면 `cpp/pico/build/`에 생긴다. MicroPython, Thonny, `main.py` 업로드가 필요 없다.
> - **Pi 앱(C++)**은 `cpp/build/h2wake` 실행 파일이다. `scripts/run.sh --cpp`로 실행한다.
> - UART 프로토콜(v2)이 같으므로 **조합을 섞어 써도 동작한다.** 예: Pico는 C++, Pi는 Python. 당일 문제가 생기면 한쪽만 Python 버전으로 되돌릴 수 있다.

## 1. 무엇이 다른가

| 항목 | Python 버전 | C++ 버전 |
|---|---|---|
| Pico | MicroPython + `pico/main.py` | Pico SDK, `h2wake_pico.uf2` |
| Pico 코어 사용 | 1코어 | core0 서보·UART·명령, core1 팬 heartbeat 감시 (서로 독립) |
| Pico 워치독 | 없음 | 있음. core1이 살아 있을 때만 feed되고, 멈추면 재부팅 후 팬 OFF·서보 중앙 |
| 캘리브레이션 저장 | `calibration.json` | 플래시 마지막 섹터, CRC32. UF2를 다시 올려도 유지 |
| Pi 추론 | MediaPipe(Python 3.12 별도 venv) | ONNX Runtime 1.32 + 같은 MediaPipe 모델(ONNX 변환) |
| Pi 코어 사용 | 프로세스 2개 | core0 캡처 · core1 제어/UI · core2-3 추론 (스레드 고정) |
| 추가 최적화 | — | 얼굴 추적 중에는 검출기 생략(ROI 추적), 텐서 사전 할당(zero-copy), 오래된 프레임은 버리고 최신 프레임만 처리 |

정확도: 같은 이미지에서 MediaPipe Python 결과와 랜드마크 평균 오차 0.4~0.8 px, EAR 차이 0.01 이하 (`cpp/tests/test_pi_face_parity.cpp`).

## 2. Pi에서 빌드

64비트 Raspberry Pi OS(Bookworm 이상)에서 실행한다. 처음 한 번 15~25분, 이후 재실행은 1분 이내.

```bash
cd ~/H2wake
scripts/install_cpp.sh              # Pi 앱 + 자체 테스트
scripts/install_cpp.sh --with-pico  # Pico 펌웨어 UF2까지 빌드 (Pico SDK 다운로드 포함)
```

스크립트가 하는 일:

1. apt 패키지 설치 (`libopencv-dev`, `liblgpio-dev`, `cmake`, `ninja-build` 등, 없는 것만)
2. ONNX Runtime 1.32.0 aarch64를 `cpp/third_party/onnxruntime`에 받고 SHA256 확인
3. `cpp/build`에 빌드하고 `h2wake_tests`(하드웨어 불필요)와 추론 벤치마크 실행
4. `h2wake.conf`가 없을 때만 예제에서 복사

**하지 않는 일:** Pico 플래싱, 부팅 설정/UART 변경, 서보·팬 구동. 반복 실행해도 안전하다.

UART 활성화(`scripts/enable_uart.sh`)는 Python 버전과 같으므로 아직 안 했다면 먼저 한다.

## 3. Pico에 C++ 펌웨어 올리기

### 3-1. 스크립트 사용 (권장)

```bash
scripts/pico_flash_cpp.sh --backup-only   # 현재 Pico 플래시 전체를 backup/에 저장
scripts/pico_flash_cpp.sh                 # 백업 → 확인 질문 → 플래시 → 재부팅
```

- Pico가 H2WAKE 펌웨어로 동작 중이면 picotool이 BOOTSEL로 자동 전환한다. 안 되면 **BOOTSEL 버튼을 누른 채 USB를 꽂는다.**
- `y`를 입력하기 전에는 아무것도 덮어쓰지 않는다.
- 복구: `picotool load -x backup/pico-<시각>/pico-flash.uf2 -f`

### 3-2. 수동 (picotool 없이)

1. BOOTSEL을 누른 채 USB 연결 → `RPI-RP2` 드라이브가 보인다
2. `h2wake_pico.uf2`를 드라이브에 복사 → 자동 재부팅

MicroPython으로 되돌리려면 MicroPython UF2를 같은 방법으로 올리고 [DEPLOYMENT_GUIDE.md](DEPLOYMENT_GUIDE.md) 4장을 따른다.

### 3-3. 부팅 확인

부팅 직후 약 2초 동안 서보 신호가 없다(전원 안정화 대기). 그다음 서보가 중앙에 붙고, 팬은 Pi heartbeat가 들어올 때까지 꺼져 있다.

```bash
python3 tools/pico_cli.py --port /dev/ttyACM0   # USB 시리얼로 명령
> status
> help
```

## 4. 캘리브레이션 (C++ 펌웨어)

명령은 Python 펌웨어와 같다. 차이는 저장 위치뿐이다(플래시, CRC32 검사).

```
cal                      # 캘리브레이션 모드 진입 (입력 없이 10분 지나면 자동 종료)
pan 90 / tilt 90         # 각도 이동
set pan min 30           # 키: min center max direction pulse_0_us pulse_180_us trim_us
show                     # 현재 값
save                     # 플래시에 저장
reset-cal                # 기본값으로
end
```

저장된 값이 손상되면 기본값으로 동작하고 `LOG calibration record unreadable`를 출력한다. `bootsel` 명령은 USB 재연결 없이 BOOTSEL 모드로 전환한다.

## 5. 실행

```bash
scripts/run.sh --cpp                    # h2wake.conf 사용, 비정상 종료 시 자동 재시작
scripts/run.sh --cpp --headless         # 화면 없이
cpp/build/h2wake --help                 # 전체 옵션
```

설정 파일(`h2wake.conf`)은 Python 버전과 공용이다. C++ 전용 키:

| 키 | 기본값 | 설명 |
|---|---|---|
| `threads` | 2 | 추론 스레드 수 (1~4) |
| `pin_cores` | true | 스레드를 코어에 고정. 끄려면 `--no-pin` |
| `spin` | false | ORT 스레드 spin-wait. 지연은 줄지만 CPU 온도가 오른다 |
| `model_dir` | `cpp/models` | ONNX 모델 위치 (저장소에 포함, 다운로드 불필요) |

Python 전용 키(`model_path`, `allow_download`, `inference_start_timeout`)는 무시한다.

자동 시작: `scripts/install_autostart.sh --cpp` (Python 버전으로 되돌리려면 옵션 없이 다시 실행).

### 종료 코드

| 코드 | 의미 | run.sh 동작 |
|---|---|---|
| 0 | 정상 종료 (q, 창 닫기, SIGTERM) | 재시작 안 함 |
| 1 | 치명적 오류 (추론 정지 등) | 재시작 |
| 2 | 설정 오류 | 재시작 안 함, 메시지 확인 |

## 6. 성능 확인

```bash
cpp/build/h2wake_bench --threads 2
cpp/build/h2wake_bench --threads 3 --no-pin   # 비교용
```

`detect + landmarks`는 얼굴을 처음 찾을 때, `tracked`는 추적 중 매 프레임 비용이다. 실행 중 30초마다 로그에 `STATS fps=… infer_avg=…ms`가 남는다.

참고 (개발 Mac, M 시리즈): tracked 2.5 ms, Python MediaPipe 4.9 ms. **Pi 4B 수치는 아직 측정하지 않았다.** 리허설 때 `h2wake_bench`로 측정하고 `threads`를 정한다.

## 7. 트러블슈팅 (C++ 전용)

| 증상 | 원인 | 조치 |
|---|---|---|
| `config error: model missing` | `cpp/models` 없음 | `git pull` 또는 `python3 cpp/tools/convert_models.py` |
| `error while loading shared libraries: libonnxruntime.so` | ORT 폴더 이동/삭제 | `scripts/install_cpp.sh` 재실행 |
| `GPIO … lgpio` 오류 | `liblgpio-dev` 없음, 또는 빌드 시 `-DH2WAKE_WITH_LGPIO=ON` 누락 | `scripts/install_cpp.sh` 재실행 |
| CSI 카메라 `감지되지 않았습니다` | `rpicam-apps` 없음/케이블 | `rpicam-hello --list-cameras`로 확인 |
| 로그에 `inference stalled` 반복 | 과열/스로틀링 | `vcgencmd measure_temp`, 방열 확인, `threads` 낮추기 |
| Pico가 계속 재부팅 | core1 정지 → 워치독 | USB로 `status` 확인 후 Python 펌웨어로 되돌려 비교 |

## 8. 개발 PC에서 테스트

```bash
cmake -S cpp -B cpp/build -G Ninja -DONNXRUNTIME_ROOT=<ORT 경로>
cmake --build cpp/build && cpp/build/h2wake_tests
```

Pico 로직 테스트(`test_pico_*`)도 같은 실행 파일에 포함되어 하드웨어 없이 실행된다.
