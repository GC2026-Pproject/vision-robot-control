# 손바닥 접근에 따른 OMX-F 감속·정지 사전 시연

2026년 12월 3일, 작업자가 분리수거 작업대에 손을 뻗는 상황을 가정한 접근 제어 시연<br>
Astra Pro의 RGB 영상에서 손바닥을 검출하고, 손이 작업 구역 안으로 들어온 깊이에 따라 MuJoCo의 가상 OMX-F 왕복 속도를 조절<br>
분리수거 물체 분류, AquaSense 연동, 실물 로봇 제동은 이번 시연 범위에서 제외

## 영상에서 확인한 동작

| 11초 · 정상 100% | 14초 · 감속 58% | 15.5초 · 정지 0% |
| --- | --- | --- |
| [![손바닥 중심이 노란 경계 밖에 있고 NORMAL 100%가 표시된 화면](images/normal.jpg)](images/normal.jpg) | [![손바닥 중심이 두 경계 사이에 있고 SLOW 58%가 표시된 화면](images/slow.jpg)](images/slow.jpg) | [![손바닥 중심이 안쪽 경계를 넘어 STOP 0%가 표시된 화면](images/stop.jpg)](images/stop.jpg) |

약 27초 분량의 녹화에서 확인한 화면 표시<br>
백분율은 가상 로봇의 기본 왕복 속도를 100%로 둔 **속도 명령 비율**

| 영상 시각 | 화면에서 확인한 동작 |
| --- | --- |
| 약 7.5초와 9초 | 손이나 팔이 화면에 보이는 동안에도 손바닥 중심 미검출<br>`WAIT - SHOW PALM`과 0% 표시 |
| 11~16.5초 | 첫 접근<br>`NORMAL` 100%에서 12초 93%, 14초 58%, 15초 4%로 감속<br>15.5~16.5초에 `STOP` 0% 표시 |
| 17~20초 | 손을 물린 뒤 `HOLD`를 거쳐 18.5초에 `SLOW` 97%로 재개<br>20초에 `NORMAL` 100%로 복귀 |
| 22.5~26.5초 | 두 번째 접근<br>69%에서 42%로 감속 후 24.5~25.5초에 `STOP` 0% 표시<br>26초에 `HOLD`, 26.5초에 손바닥 미검출로 `WAIT - SHOW PALM` 표시 |

두 차례 접근에서 감속과 정지 확인<br>
첫 번째 접근에서는 손을 물린 뒤 정상 속도 복귀까지 확인<br>
실제 로봇의 정지거리·응답시간과 손 검출률은 미측정

## 거리와 제어 기준

1. Astra Pro의 640 × 480 RGB 영상에서 OpenCV Zoo의 MediaPipe Palm Detection ONNX 모델로 손바닥 검출<br>검출된 손바닥 박스의 중심을 초록 점으로 표시
2. 작업대 직사각형의 네 모서리와 실측한 가로 36 cm, 세로 38 cm를 이용해 영상 좌표를 작업대 평면 좌표(m)로 변환
3. 손바닥 중심에서 가장 가까운 직사각형 경계까지 거리 계산<br>바깥은 양수, 경계는 0, 안쪽은 음수로 표현<br>여러 손이 검출되면 부호를 포함한 거리가 가장 작은 손을 기준으로 제어

| 상태 | 조건과 속도 명령 |
| --- | --- |
| `NORMAL` | 손바닥 중심이 노란 경계 위나 바깥에 있을 때 100%로 왕복 |
| `SLOW` | 노란 경계에서 빨간 경계까지 6 cm 구간에서 안쪽으로 들어올수록 선형 감속<br>노란 경계에서 3 cm 안쪽일 때 50% |
| `STOP` | 손바닥 중심이 빨간 경계에 닿거나 더 안쪽으로 들어오면 0%로 정지하고 목표 자세 유지 |
| `WAIT - SHOW PALM` | 손바닥 미검출 또는 좌표 변환 실패 시 0%로 대기 |
| `HOLD` | 시작·정지·미검출 직후 0% 유지<br>손바닥이 노란 경계 바깥에 있거나 경계 안쪽 4 cm 이내에서 0.6초 연속 검출되면 현재 위치에 맞는 속도로 재개 |

6 cm와 4 cm는 작업대에서 감속·정지와 재개를 보여 주기 위한 시연 설정값<br>
RGB 영상의 손바닥 중심을 작업대 평면에 투영하므로 손을 높이 들면 위치 오차 발생 가능<br>
손끝이나 팔꿈치가 먼저 진입하는 경우에도 검출 한계<br>
실물 적용 전에는 작업자와 움직이는 로봇 링크 사이의 실제 거리, 감지·제어 지연, 속도별 제동거리, 위치 오차 측정 필요

## Windows에서 재현하기

**시연 환경** — Windows, Python 3.11.9, Astra Pro 한 대<br>
실물 로봇팔 USB 연결 없이 실행 가능

**1. 환경과 모델 준비**

저장소 루트에서 PowerShell을 열고 아래 명령 실행

```powershell
cd demos\astra-tabletop
py -3.11 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe prepare_models.py
```

`prepare_models.py` 실행 시 ROBOTIS의 OMX-F 장면·메시, OpenCV Zoo의 손바닥 모델, 각 라이선스를 `models/`에 저장<br>
최초 다운로드 시 인터넷 연결 필요 [ROBOTIS 모델](https://github.com/ROBOTIS-GIT/open_manipulator/tree/1938884c7697fb3e9e5aefaea307f5b570dd6fa0/open_manipulator_description) · [OpenCV Zoo 손바닥 모델](https://github.com/opencv/opencv_zoo/tree/48b10fa505aeb51fbd127fc60a5c660040e823b7/models/palm_detection_mediapipe)

**2. 작업대 보정**

카메라를 고정하고 네 표식이 모두 보이도록 배치<br>
직사각형 둘레를 따라 A, B, C, D를 정한 뒤 A→B(가로)와 B→C(세로)를 측정<br>
아래의 36과 38을 해당 작업대의 실측 길이(cm)로 바꿔 실행

```powershell
.\.venv\Scripts\python.exe mark_table_corners.py 36 38
```

미리보기에서 스페이스바로 화면 고정 → A, B, C, D 순서로 표식 중심 선택 → 윤곽선 확인 → Enter로 `astra_table_calibration.json` 저장<br>
Backspace로 마지막 점 취소, R로 재촬영, Esc로 종료<br>
카메라나 표식을 옮긴 경우 재보정 필요 [시연 당시 보정값 예시](calibration.example.json)

**3. 시연 시작**

```powershell
.\run_table_demo.cmd
```

카메라에 손바닥을 보인 채 노란 경계 바깥에서 빨간 경계 안쪽까지 천천히 진입한 뒤 다시 바깥으로 이동<br>
왼쪽 영상의 초록 점과 오른쪽의 상태·속도 비율을 함께 확인<br>
Esc 또는 Q로 종료
