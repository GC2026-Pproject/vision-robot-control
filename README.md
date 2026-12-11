# 2차 개선 · 손 접근 거리 제어

Astra Pro로 손을 검출하고 촬영 시각의 엔코더값으로 손과 OMX-F 링크의 거리를 계산합니다. 기본 설정은 링크 1–7, 손 한 개, 손끝과 손바닥의 측정점 10개입니다. ACT 추론은 팀 GPU에서 실행합니다.

## 팀 노트북에서 실행

기존 ACT 회차가 끝나면 UI를 실행한 터미널에서 Ctrl+C로 닫습니다. 아래 명령은 팀 노트북의 기존 가상환경을 사용합니다.

```bash
cd "$HOME/문서/카카오톡 받은 파일/omx-live-gpu"
git clone --depth 1 --single-branch --branch 2차-개선 https://github.com/GC2026-Pproject/vision-robot-control.git hand-act-v2
.venv/bin/python -u hand-act-v2/omx_panel.py
```

이미 Git으로 설치했다면 같은 디렉터리에서 `git -C hand-act-v2 pull --ff-only`로 업데이트한 뒤 마지막 줄을 실행합니다. [OMX 조작 화면](http://127.0.0.1:8765)에서 **2차 개선 · 손 접근 3단계 감속**를 확인하세요. 첫 화면은 관찰 모드입니다. **ACT 실행**을 누르면 시작 자세 복귀와 원격 추론을 시작합니다. SSH나 sudo 인증은 실행 터미널에 입력합니다. 두 버전은 같은 포트와 장치를 쓰므로 한 번에 한 UI를 실행합니다.

### 거리 판정

| 기본 프리셋의 판정 거리 | 제어기 요청 속도 |
|---|---|
| 1 cm 이하 | 정지 · 0% |
| 1 cm 초과 ~ 5 cm 이하 | 감속 1 · 25% |
| 5 cm 초과 ~ 10 cm 이하 | 감속 2 · 50% |
| 10 cm 초과 ~ 20 cm 이하 | 감속 3 · 75% |
| 20 cm 초과 | 정상 · 100% |

UI의 판정 거리는 선택한 링크와 손 측정점 사이의 최소 거리에서 1.6 cm를 뺀 값입니다. 측정 거리가 4.6 cm이면 판정 거리는 3.0 cm입니다. 부분 깊이에서는 보수적으로 계산한 거리 하한을 사용하며 허용 속도는 최대 50%입니다.

패널과 직접 실행 프로그램 모두 아래 옵션을 받습니다.

| 옵션 | 기본값 | 다른 설정 |
|---|---|---|
| `--distance-preset` | `standard` · 20/10/5/1 cm | `wide` · 25/18/10/5 cm |
| `--link-scope` | `arm` · 링크 1–7 | `gripper` · 링크 5–7 |
| `--hand-points` | `tips-palm` · 손끝 5개와 손바닥 0·5·9·13·17번 | `tips` · 손끝 5개 |
| `--num-hands` | `1` | `2` · 두 손을 동시에 검사 |
| `--clear-seconds` | `3`초 | 손 미검출 후 재개까지의 양수 시간 |

`wide`에서 판정 거리가 25/18/10/5 cm 이하가 되면 각각 75/50/25/0%를 요청합니다. 한 손 모드에서는 동시에 관찰하는 손이 최대 하나입니다. 정지 거리는 제어 요청이 발생하는 경계이며 실제 정지 위치에는 촬영 지연과 기계의 제동 시간이 영향을 줍니다.

정지·감속 판정은 다음 제어 주기에 즉시 전달합니다. 더 먼 구간에서 0.25초가 확인되면 제어기 비율을 0.45초에 걸쳐 올립니다. 정지 후 보이는 손으로 재개하려면 정지 경계보다 0.5 cm 더 확보해야 합니다. 복귀 경로와 ACT 예측 묶음은 각각 하나의 연속 ROS 궤적으로 실행하며 다음 예측을 받는 동안에는 마지막 자세에서 기다립니다.

### 비전 성능 비교

카메라와 UI를 사용하는 다른 작업을 닫고 같은 위치·해상도에서 관찰 모드를 실행합니다.

```bash
.venv/bin/python -u hand-act-v2/supervised_act.py --monitor --distance-preset wide | tee vision-wide.log
```

약 3초마다 나오는 `[비전 구간별 최대 ms]`에서 읽기(RGB 읽기 호출), 처리시작대기(RGB 수신부터 분석 시작), 정렬(손 ROI 깊이 투영), 손검출(모델과 깊이 샘플링), 판정까지(RGB 읽기 시작부터 판정 전달), `vision_fps`(초당 완료된 판정)를 확인합니다. 손이 없는 구간에서는 정렬이 0 ms입니다. 시작 후 첫 5초를 제외하고 손 없음과 손 있음 각각 30초 이상을 같은 조건으로 비교하세요. 각 시간은 구간별 최댓값이라 더해서 FPS를 계산할 수 없습니다. ROS에 연결된 ACT 회차에서는 `metrics/<회차>/vision_timing.csv`에도 기록합니다. 버퍼 지연을 포함한 RGB·깊이 노출 시각 차이는 이 로그로 측정할 수 없습니다.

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

