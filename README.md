# 2차 개선 · 움직이는 그리퍼 거리 제어

Ubuntu 노트북에 연결된 Astra Pro가 손끝을 검출하고, OMX-F의 관절 엔코더로 그 시각의 그리퍼 위치와 집게 벌어짐을 계산합니다. 그리퍼 몸체·왼쪽 집게·오른쪽 집게 중 가장 가까운 곳까지의 거리를 사용합니다. ACT 추론은 기존 팀 GPU에서 실행됩니다.

## 팀 노트북에서 실행

기존 ACT 회차가 끝나면 UI를 실행한 터미널에서 Ctrl+C로 닫습니다. 아래 명령은 팀 노트북의 기존 가상환경을 사용합니다.

```bash
cd "$HOME/문서/카카오톡 받은 파일/omx-live-gpu"
git clone --depth 1 --single-branch --branch 2차-개선 https://github.com/GC2026-Pproject/vision-robot-control.git hand-act-v2
.venv/bin/python -u hand-act-v2/omx_panel.py
```

이미 Git으로 설치했다면 같은 디렉터리에서 `git -C hand-act-v2 pull --ff-only`로 업데이트한 뒤 마지막 줄을 실행합니다. [OMX 조작 화면](http://127.0.0.1:8765)에서 **2차 개선 · 그리퍼 3단계 감속**를 확인하세요. 첫 화면은 관찰 모드입니다. **ACT 실행**을 누르면 시작 자세 복귀와 원격 추론을 시작합니다. SSH나 sudo 인증은 실행 터미널에 입력합니다. 두 버전은 같은 포트와 장치를 쓰므로 한 번에 한 UI를 실행합니다.

### 거리 판정

| 접근 중 그리퍼 판정 거리 | 제어기 요청 속도 |
|---|---|
| 1 cm 이하 | 정지 · 0% |
| 1 cm 초과 ~ 5 cm 이하 | 감속 1 · 25% |
| 5 cm 초과 ~ 10 cm 이하 | 감속 2 · 50% |
| 10 cm 초과 ~ 20 cm 이하 | 감속 3 · 75% |
| 20 cm 초과 | 정상 · 100% |

UI에는 손끝에서 그리퍼 모델 외곽까지의 **측정 거리**와, 기존 1.6 cm 여유를 뺀 **판정 거리**가 함께 나옵니다. 측정 거리가 4.6 cm라면 판정 거리는 3.0 cm이므로 감속 구간입니다. 깊이가 일부 누락되면 계산 가능한 거리 하한이 표시됩니다. 1 cm는 정지 요청 경계이며 실제 팔이 멈춘 지점은 영상 지연과 로봇 속도에 따라 달라집니다. 팔꿈치와 손목 등 그리퍼 이외 부위에 대한 손 접근은 이 버전의 거리 판정 범위 밖입니다.

더 가까운 단계는 즉시 적용합니다. 속도를 높일 때에는 새 구간이 0.25초 유지되어야 하며, 정지 후에는 판정 거리 1.5 cm 이상에서 확인을 시작합니다. 일부 손끝의 깊이가 누락된 경우 최대 허용 속도는 50%입니다. 정지 후 유효 영상에서 손이 3초 연속 사라져도 하던 동작을 재개합니다.

### 카메라와 GPU 설정

같은 카메라와 베이스 위치에서는 기존 ChArUco 보정 JSON 두 개를 재사용합니다. 보드는 카메라와 베이스의 좌표를 맞출 때 사용하고, 운전 중의 그리퍼 위치는 영상 시각에 맞춘 엔코더값으로 갱신합니다. 카메라나 베이스를 옮겼다면 베이스 보정을 다시 진행하세요. [보정 및 현장 설치 안내](OPERATIONS.md)

앱은 인접한 `hand-act-eval`, `hand-act`, `hand-act-v1` 등에서 기존 설정과 보정 파일을 찾습니다. 필요하면 `OMX_CALIBRATION_DIR`, `OMX_FOLLOWER_PORT`, `OMX_GPU_SERVER`, `OMX_REMOTE_MODEL`을 설정합니다. 새 환경에서는 기존 OMX Docker 드라이버, Astra용 Orbbec SDK와 USB 권한, 팀 GPU의 Docker 이미지와 ACT 체크포인트도 필요합니다. 기존 가상환경에 의존성이 없을 때는 다음 명령을 실행합니다.

```bash
.venv/bin/python -m pip install -r hand-act-v2/requirements-linux.txt
```

### 회차 결과

ACT 화면의 **0 · 사람 없음 / 1 · 사람 있음**으로 작업자 관찰을 기록합니다. 회차가 끝나면 패널에 필수 지표가 열리고, `hand-act-v2/metrics/<회차>/result.html`과 `evaluation.csv`가 저장됩니다. 1차의 20/10 cm 기록은 기존 폴더에 유지됩니다. [평가 지표](EVALUATION.md)

```bash
.venv/bin/python hand-act-v2/metrics_report.py --all hand-act-v2/metrics
```

장비 없이 화면과 모의 상태 전환을 보려면 기존 UI를 닫고 `python3 hand-act-v2/supervised_act.py --demo`를 실행하세요.

[1차 개선 배포본](https://github.com/GC2026-Pproject/vision-robot-control/tree/1차-개선) · [ROBOTIS OpenMANIPULATOR 및 형상 라이선스](models/LICENSE-ROBOTIS) · [MediaPipe Hand Landmarker 모델 카드](https://huggingface.co/litert-community/MediaPipe-HandLandmarker-Full)

