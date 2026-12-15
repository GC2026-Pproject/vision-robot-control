# 1차 개선 · 손과 로봇팔 사이의 거리에 따른 단일 감속

[프로젝트 개요](../README.md) · [Ubuntu 실행 코드](https://github.com/GC2026-Pproject/vision-robot-control/tree/1차-개선) · [1차 배포본 ZIP](https://github.com/GC2026-Pproject/vision-robot-control/archive/refs/tags/omx-hand-act-v1.zip) · [장비 설치와 보정](https://github.com/GC2026-Pproject/vision-robot-control/blob/1차-개선/OPERATIONS.md)

Astra Pro로 손끝을 검출하고, 그리퍼를 포함한 로봇팔 전체에서 가장 가까운 부위까지의 거리를 구합니다. 측정한 거리에서 1.6 cm를 뺀 값으로 속도를 정합니다.

| 판정 거리 | 요청 속도 | 상태 |
|:---|---:|:---|
| 20 cm 이상 | 100% | 정상 |
| 10 cm 이상, 20 cm 미만 | 50% | 감속 |
| 10 cm 미만 | 0% | 정지 |

정지 후 유효한 영상에서 3초 동안 손이 연속으로 검출되지 않으면 작업을 재개합니다. 이 버전의 정지 기준은 10 cm 미만입니다. 최종 비교 실험의 1-B에서는 5 cm 미만을 사용했습니다.

## 장비 없이 화면 확인하기

```bash
git clone --depth 1 --single-branch --branch 1차-개선 https://github.com/GC2026-Pproject/vision-robot-control.git hand-act-v1
python3 hand-act-v1/supervised_act.py --demo
```

[작업 모니터](http://127.0.0.1:8765)에서 모의 동작을 확인한 뒤 터미널에서 `Ctrl+C`로 종료합니다.

## 기존 Ubuntu 실험 환경에서 실행하기

기존 `omx-live-gpu` 폴더 안에 `.venv`와 `hand-act-v1`이 나란히 있는 상태에서 실행합니다. 새 노트북이라면 먼저 [설치 안내](https://github.com/GC2026-Pproject/vision-robot-control/tree/1차-개선#처음-설치하는-경우)에 따라 카메라, 팔로워 드라이버와 원격 GPU를 설정합니다.

```bash
.venv/bin/python -u hand-act-v1/omx_panel.py
```

[조작 화면](http://127.0.0.1:8765)에 **1차 개선 · OMX 팔로워**가 표시됩니다. 첫 화면은 관찰 모드입니다. 기존 설정을 불러왔더라도 카메라나 로봇 베이스를 옮겼다면 다시 보정하세요. 두 버전이 같은 장치와 포트를 쓰므로 한 번에 하나의 화면만 실행합니다.

[다단계 감속을 사용하는 2차 개선 보기](../2차%20개선/README.md)
