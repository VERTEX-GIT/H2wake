# H2WAKE 디지털 트윈

CAD(`hardware/H2wake_rev2.0.3mf`)와 실물 사진을 바탕으로 기기를 시뮬레이션한다. Pi 앱(FaceMesh ONNX → Monitor → PicoLink)과 Pico 펌웨어 코어는 실제 코드를 그대로 쓰고, UART 바이트도 실제 형식으로 오간다. 카메라와 기구부, 사람만 가상이다.

## 실행

```bash
cmake -S cpp -B build && cmake --build build -j      # H2WAKE_BUILD_APP=ON 필요(기본)
./build/h2wake_twin --video twin.mp4 --csv twin.csv --keyframes .
./build/h2wake_twin --fan-aim-offset 115              # 팬 조준 보정 비교
./build/h2wake_twin --pan-sign -1                     # 팬 서보가 반대로 장착된 경우
./build/h2wake_tests                                  # twin_* 테스트 4개 포함
```

종료 코드는 모든 판정이 PASS일 때 0, 하나라도 FAIL이면 1이다. 맥에서 62초 시나리오는 약 16초가 걸린다.

## 모델

| 항목 | 값 | 출처 |
|---|---|---|
| 틸트 피벗 높이 | 191.5 mm (박스 85 + 여유 8 + 요크 98.5) | 요크 98.5는 3MF 실측, 나머지는 사진 추정 |
| 카메라 위치 | 피벗 위 115 mm, 앞 10 mm | 프레임 반높이 70은 실측, +45는 추정 |
| 카메라 | 640×480, HFOV 60° 핀홀 | 추정(일반 USB 웹캠) |
| 서보 | Pico 펄스 → 각도, 300°/s 슬루 | 펌웨어 실제 펄스 사용 |
| 지연 | 추론 결과 2프레임(67 ms) 지연 | 가정 |
| 팬 진동 | 팬 ON일 때 카메라 ±0.35° (1σ) 흔들림 | 가정 |
| 사람 | 600 mm 거리, 얼굴 높이 420 mm, 얼굴 폭 145 mm인 사진 빌보드 | 가정 |

수치는 `cpp/twin/assets/geometry.ini`에 있다(`[measured]`는 3MF 실측, `[assumed]`는 추정). 메시는 `cpp/twin/extract_geometry.py`로 3MF에서 다시 뽑을 수 있다.

## 시나리오 (62 s)

부팅 → 착석 → 좌우 ±15 cm 흔들기 → 42 cm까지 다가오기 → 눈 감기 3 s ×2 (사이에 약한 찡그림) → 눈 감기 4 s → 강한 찡그림 → 자리 이탈 → 복귀.

## 결과 (2026-12-18, 기본 설정)

| 판정 | 기본값 | `fan_aim_offset=115` |
|---|---|---|
| 부팅 후 얼굴 중앙 포착 | 2.8 s | 2.3 s |
| 흔들기 중 얼굴 검출 / 최대 각오차 | 100 % / 13.2° | 100 % / 14.9° |
| 눈 감고 팬 ON까지 | 1.60 s | 1.60 s |
| 눈 뜨고 팬 OFF까지 | 0.09 s | 0.09 s |
| 팬 진동 중 얼굴 검출 | 100 % | 100 % |
| 이탈 후 중앙 복귀 / 복귀 후 재포착 | 55.0 s / 1.2 s | 55.7 s / 0.8 s |
| **팬 축이 얼굴을 지나가는 거리** | **141 mm (FAIL)** | **32 mm** |

### 발견 사항

1. **팬 바람이 얼굴이 아닌 턱·목으로 향한다.** 카메라가 팬보다 약 115 mm 위에 있어, 카메라가 얼굴을 화면 중앙에 맞추면 팬 축은 얼굴 아래 약 14 cm를 지난다(팬 반경 60 mm). `fan_aim_offset = 115`(설정 키, 기본 0)로 켜면 32 mm까지 줄어든다.
2. **찡그림은 임계값 경계에 있다.** 강한 찡그림(EAR 0.18~0.20)은 한쪽 눈이 0.20을 넘나들며 ONE EYE CLOSED가 되어 팬이 켜지지 않는다. 바람 때문에 찡그린 사용자에게 팬이 계속 켜져 있는 피드백 루프는 이 시나리오에서 나타나지 않았다. 다만 실물 웹캠과 조명에서는 EAR이 달라질 수 있어 현장에서 확인해야 한다.
3. **팬 서보가 반대로 장착되면 얼굴에서 도망간다.** `--pan-sign -1`에서는 2초 안에 팬 한계(120°)에 붙어 그대로 머문다. Pico에서 `cal` → `set pan direction -1`로 고친다(테스트 `twin_reversed_pan_mount_needs_direction_flag`).
4. 추적 지연: 흔들기(주기 6 s, ±14°) 중 카메라 각오차는 RMS 8.5°이고, 데드존 ±9 %와 28°/s 제한 때문에 따라가는 쪽이 늦다. 얼굴은 화면 밖으로 나가지 않는다(최대 13° < 반화각 30°).

![기본 설정, 눈 감음](twin/baseline_eyes_closed.png)
![조준 보정 115 mm, 흔들기](twin/aim_offset_sway.png)

## 한계

- 사람은 평면 사진이라 고개 돌림이나 3D 가림은 없다. 조명도 고정이다.
- 박스 높이, 카메라 장착 높이, 화각은 사진에서 추정한 값이다. 실측값을 `geometry.ini`에 넣으면 그대로 반영된다.
- 서보 부하와 백래시, USB 카메라 노출 지연은 단순 모델로만 다룬다.

## 웹 3D 뷰어

`cpp/twin/web/twin3d.js`는 트윈 기록을 three.js(r128)로 재생합니다. 필요한 파일은 다음 명령으로 만듭니다.

```bash
./build/h2wake_twin --export-web OUT   # scene.json, person_*.jpg
./build/h2wake_twin --csv twin.csv       # run_*.json으로 변환해 사용
```
