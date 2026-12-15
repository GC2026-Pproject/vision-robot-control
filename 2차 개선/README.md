# 2차 개선 · 손과 로봇팔 사이의 거리에 따른 다단계 감속

[프로젝트 개요](../README.md) · [Ubuntu 실행 코드](https://github.com/GC2026-Pproject/vision-robot-control/tree/2차-개선) · [ZIP 다운로드](https://github.com/GC2026-Pproject/vision-robot-control/archive/refs/heads/2차-개선.zip) · [카메라 보정](https://github.com/GC2026-Pproject/vision-robot-control/blob/2차-개선/OPERATIONS.md) · [결과 해석](https://github.com/GC2026-Pproject/vision-robot-control/blob/2차-개선/EVALUATION.md)

기본 설정은 **로봇팔 전체**와 **한 손의 손끝 5개, 손바닥 5개 지점**을 사용합니다. 그리퍼 주변만 보려면 `--link-scope gripper`를 선택합니다.

## 1. 모의 화면 열기

Ubuntu 터미널에서 작업할 폴더로 이동한 뒤 아래 명령을 실행합니다. 이미 `hand-act-v2`를 받았다면 마지막 줄만 실행합니다. 아래 명령은 모두 `hand-act-v2`의 **상위 폴더**를 기준으로 합니다.

```bash
git clone --depth 1 --single-branch --branch 2차-개선 https://github.com/GC2026-Pproject/vision-robot-control.git hand-act-v2
python3 hand-act-v2/supervised_act.py --demo
```

[작업 모니터](http://127.0.0.1:8765)에서 모의 거리와 속도 변화를 확인하고 `Ctrl+C`로 종료합니다. 모의 화면과 실물 조작 화면은 같은 포트를 사용합니다.

## 2. 실물 장비 준비

기존 팀 노트북에서는 설치된 `.venv`를 그대로 사용합니다. 새 환경에서는 Python 가상환경을 만든 뒤 필요한 패키지를 설치합니다.

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r hand-act-v2/requirements-linux.txt
```

| 확인할 항목 | 준비할 내용 |
|:---|:---|
| 카메라 | Astra Pro, Orbbec OpenNI2 SDK, USB 접근 권한. `ASTRA_COLOR_DEVICE`는 실제 RGB 장치 경로로 지정 |
| 로봇팔 | OMX-F, ROS 2 팔로워 드라이버용 Docker 이미지, 팔로워 USB 경로 `OMX_FOLLOWER_PORT` |
| 현장 보정 | `hand-act-v2/calibration/`에 `astra_rgbd_candidate.json`과 `astra_to_omx_base.json` 준비 |
| 원격 GPU | SSH로 접속할 `OMX_GPU_SERVER`, ACT용 Docker 이미지, GPU PC의 모델 폴더 절대경로 `OMX_REMOTE_MODEL` |

[설치 및 보정 안내](https://github.com/GC2026-Pproject/vision-robot-control/blob/2차-개선/OPERATIONS.md)에 따라 카메라의 컬러·깊이 영상을 확인합니다. 카메라나 로봇 베이스를 옮겼다면 두 장치의 좌표를 다시 맞춥니다. 기존 보정 폴더를 지정하려면 `OMX_CALIBRATION_DIR`을 사용합니다.

## 3. 조작 화면 열기

```bash
.venv/bin/python -u hand-act-v2/omx_panel.py
```

[OMX 조작 화면](http://127.0.0.1:8765)은 관찰 모드로 열립니다. 실제 로봇팔과 화면의 윤곽이 일치하는지, 손을 검출했을 때 거리와 속도 배율이 바뀌는지 먼저 확인합니다. 인증 요청은 실행한 터미널에서 처리합니다.

**ACT 실행**을 누르면 실물 팔로워가 시작 자세로 이동하고 원격 추론을 시작합니다. 시작 전 팔이 움직이는 범위를 비우고 전원을 차단할 수 있는지 확인합니다. 브라우저 탭을 닫아도 작업은 계속됩니다. **작업 중지**는 실행 중인 작업을 종료하며 모터 토크와 구동 전원은 별도로 관리합니다.

## 거리와 속도 설정

측정한 최단 거리에서 1.6 cm를 뺀 값을 판정 거리로 씁니다. 예를 들어 측정 거리가 4.6 cm이면 판정 거리는 3 cm이고, 기본 설정에서 요청 속도는 25%입니다.

| 요청 속도 | 기본 설정 `standard` | 넓은 구간 `wide` |
|---:|:---|:---|
| 100% | 20 cm 초과 | 25 cm 초과 |
| 75% | 10 cm 초과, 20 cm 이하 | 18 cm 초과, 25 cm 이하 |
| 50% | 5 cm 초과, 10 cm 이하 | 10 cm 초과, 18 cm 이하 |
| 25% | 1 cm 초과, 5 cm 이하 | 5 cm 초과, 10 cm 이하 |
| 0% | 1 cm 이하 | 5 cm 이하 |

- **깊이 일부 누락**이 발생해 거리 하한으로 판단하면 속도를 최대 50%로 제한합니다.
- **감속과 정지**는 다음 제어 주기에 반영합니다. 속도를 높일 때는 더 먼 구간이 0.25초간 유지되는지 확인한 뒤 0.45초에 걸쳐 올립니다.
- **정지 후 재개**는 손이 사라진 경우와 계속 보이는 경우를 구분합니다. 손이 사라지면 기본 3초간 연속 미검출을 확인합니다. 손이 계속 보이면 정지 경계보다 0.5 cm 이상 더 멀어진 상태에서 속도 상승 조건을 확인합니다.

실행 명령 끝에 옵션을 붙여 설정을 바꿀 수 있습니다.

| 옵션 | 기본값 | 다른 설정 |
|:---|:---|:---|
| `--distance-preset` | `standard` | `wide` |
| `--link-scope` | `arm` · 링크 1–7 | `gripper` · 링크 5–7 |
| `--hand-points` | `tips-palm` · 손끝과 손바닥 | `tips` · 손끝만 |
| `--num-hands` | `1` | `2` |
| `--clear-seconds` | `3` | 손 미검출 후 기다릴 시간(초) |

## 회차 결과 보기

손 검출 성능을 평가할 때는 화면의 **0 · 사람 없음** 또는 **1 · 사람 있음**으로 첫 상태를 기록한 뒤 상태가 바뀔 때마다 표시합니다. 기준 라벨이 있어야 검출 결과와 비교해 F1을 계산할 수 있습니다.

회차가 끝나면 **회차 목록 → 결과 보기**에서 확인합니다. 기본 저장 위치는 `hand-act-v2/metrics/<회차>/`이며, 요약 보고서는 `result.html`, 지표별 수치는 `evaluation.csv`에 저장됩니다. 여러 회차를 다시 집계하려면 아래 명령을 실행합니다.

```bash
.venv/bin/python hand-act-v2/metrics_report.py --all hand-act-v2/metrics
```

[평가 지표와 계산 기준](https://github.com/GC2026-Pproject/vision-robot-control/blob/2차-개선/EVALUATION.md) · [1차 개선 안내](../1차%20개선/README.md)
