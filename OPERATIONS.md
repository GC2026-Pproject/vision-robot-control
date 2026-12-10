# 2차 개선 운영 및 보정 안내

## 실물 설치

### 브라우저에서 팔로워 조작

설치와 보정을 마친 Ubuntu 노트북의 `omx-live-gpu` 폴더에서 기존 모니터를 종료한 뒤 `.venv/bin/python hand-act-v2/omx_panel.py`를 실행합니다. 같은 노트북에서 [OMX 조작 화면](http://127.0.0.1:8765)을 열면 모니터가 먼저 시작됩니다. 실행 터미널은 열어 두세요. Docker 접근에 sudo가 필요하면 프로그램이 터미널에서 인증을 요청합니다. 팀 GPU 접속에 SSH 비밀번호가 필요할 때도 같은 터미널에서 입력합니다.

| 버튼 | 동작 |
|---|---|
| 팔로워 실행 | ROS 드라이버를 시작하거나 기존 드라이버에 연결하고 모터 토크 상태를 읽습니다. 드라이버가 켜질 때 토크가 들어올 수 있습니다. |
| 시작 자세로 이동 | 드라이버에 연결해 학습 시작 자세를 명령하고 실측 관절값을 터미널에 표시합니다. |
| ACT 실행 | 필요한 드라이버에 연결하고 원격 GPU로 ACT를 준비해 시작 자세 이동과 추론을 수행합니다. |
| 작업 중지 | 현재 프로그램에 종료를 요청하고 모니터로 돌아갑니다. 구동 전원과 드라이버 토크는 별도로 관리합니다. |

카메라와 팔로워 포트를 다음 프로그램에 넘기는 동안 영상이 잠시 끊깁니다. 버튼으로 시작한 자세 이동과 ACT에는 모니터와 같은 손 거리 제어가 적용됩니다. 브라우저 탭만 닫으면 작업은 계속됩니다.

1. 기존 ACT 환경의 Ubuntu 노트북에서 아래를 실행합니다. v6와 같은 Docker 권한, 팔로워 드라이버 이미지, 서보 설정을 사용합니다. 팀원 GPU에서는 기존 학습 이미지와 체크포인트를 그대로 사용합니다. 팀 노트북의 기존 GPU 설정을 읽습니다. 새 환경에서는 README의 환경변수를 설정하세요.

   ```bash
   .venv/bin/python -m pip install -r hand-act-v2/requirements-linux.txt
   ```

2. Astra Pro의 **깊이 장치**까지 읽을 수 있는 Orbbec OpenNI2 Linux SDK와 드라이버, 해당 SDK의 USB 권한 규칙이 필요합니다. 컬러 장치만 잡혀 있으면 거리를 계산할 수 없습니다. `libOpenNI2.so`와 그 옆의 `OpenNI2/Drivers`가 있는 SDK의 실제 디렉터리를 `ASTRA_OPENNI_DIR`로 지정하세요. 시스템 로더가 올바른 SDK를 이미 찾으면 이 변수는 생략할 수 있습니다. 첫 명령의 경로를 설치한 경로로 바꿉니다.

   ```bash
   export ASTRA_OPENNI_DIR="/실제/Orbbec/OpenNI2/Redist"
   export LD_LIBRARY_PATH="$ASTRA_OPENNI_DIR${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
   export ASTRA_COLOR_DEVICE=/dev/video2
   .venv/bin/python hand-act-v2/vision/astra_calibrate.py --check
   ```

   깊이 USB ID는 이 팀 장치의 `2bc5:0403`입니다. 여러 깊이 장치가 열려 있거나 드라이버가 깊이를 읽지 못하면 시작을 멈춥니다. 설치 파일과 플랫폼별 지원은 [Orbbec OpenNI SDK](https://www.orbbec.com/developers/openni-sdk/)에서 확인하세요.

3. **현장 보정 파일 두 개**를 `hand-act-v2/calibration/`에 넣습니다. `astra_rgbd_candidate.json`은 같은 카메라·해상도의 RGB-깊이 보정이고, `astra_to_omx_base.json`은 현재 고정한 카메라에서 로봇 베이스까지의 변환입니다. 카메라나 베이스가 움직였으면 베이스 보정을 다시 해야 합니다. 다른 경로를 쓰면 각 실행 명령에 `--calibration 경로 --base-transform 경로`를 붙이세요.

   파일이 없으면 아래의 **보정 파일 만들기**를 따릅니다. 2D 작업대 호모그래피는 로봇 위로 들어 올린 손의 거리를 정하지 못합니다.

4. v6 ACT 프로그램이 실행 중이면 끝내고 팔로워 드라이버만 둡니다. **관찰 모드**를 사용하면 구동 명령 없이 거리 판정, 카메라 연결, 정지 상태, 카운트다운을 볼 수 있습니다.

   ```bash
   .venv/bin/python hand-act-v2/supervised_act.py --monitor
   ```

   관찰 모드는 실행 중인 v6 드라이버의 상태를 구독합니다. 드라이버가 꺼져 있으면 USB로 ID 11~16의 실측 위치만 읽습니다. 팔로워가 움직이지 않는 상태에서 실제 거리와 표시값을 대조한 뒤 `Ctrl+C`로 종료합니다.

5. **실물 ACT 실행**은 다음 명령입니다. 카메라 또는 시리얼 포트가 다르면 `--camera /dev/videoN` 또는 `--port /dev/serial/by-id/...`를 붙입니다.

   ```bash
   .venv/bin/python hand-act-v2/supervised_act.py --live
   ```

   드라이버가 없으면 실물 모드가 v6의 팔로워 전용 런치를 시작합니다. 기동 과정은 토크를 전환할 수 있으므로 팔은 안정적으로 두고 시작합니다. 작업 영역에 손이 없는 상태로 시작하면, 관절 피드백과 비전이 준비된 뒤 녹화 시작 자세로 이동합니다. 이후 Astra 원본 RGB와 관절값으로 원격 GPU에 추론을 요청합니다. 프로그램은 한 번에 하나의 ROS 목표만 전송합니다.

## 거리와 상태 전환

| 측정 상태 | 동작 |
|---|---|
| 정상 상태에서 접근, 그리퍼 판정 거리 5 cm 이상 | 정상 속도 |
| 1 cm 이상, 5 cm 미만 | ROS 제어기 속도 50% |
| 1 cm 미만 | ROS 제어기 속도 0%로 현재 목표 일시정지 |
| 정지 뒤 손끝이 멀어짐 | 1.5 cm 이상을 0.25초 유지하면 50%로 재개 |
| 감속 뒤 손끝이 멀어짐 | 6 cm 이상을 0.25초 유지하면 정상 복귀. 감속 중 손이 사라져도 0.25초 확인 |
| 정지 후 유효 영상에서 손이 3초 연속 미검출 | 아직 완료하지 않은 목표부터 재개 |
| 단순 영상 끊김에서 복구 | 정상 RGB-D 영상 2장에서 연속 손 미검출이면 재개 |
| 일부 손끝의 깊이 누락 | 그 손끝의 영상 위치에서 가능한 거리 하한을 계산. 1 cm 여유를 확인할 수 있으면 최대 50%. 하한은 ≥로 표시 |
| 손 거리 확인 불가 | 새 목표를 보류하고 유효한 거리 또는 3초 연속 손 미검출 대기 |

ACT 실행은 원격 GPU에서 받은 100개 목표의 순서와 간격을 유지합니다. 단회전 좌표(0~4095틱) 안에서 각 모터의 설정 범위를 벗어난 값은 해당 축의 가장 가까운 경계값으로 전송합니다. 예를 들어 ID 12의 하한이 830틱이면 823.2틱 예측은 830틱으로 전송되고, UI에 두 값이 표시됩니다. 범위 안의 각도는 원본 그대로 전송합니다. 시작 자세 복귀는 기존 모터 범위 검사를 사용합니다. 이 버전에서는 시작 자세 복귀와 ACT 이동 중 팔이나 집게가 탁자·다른 링크에 닿을 수 있습니다. 해당 접촉은 모델 기반 자동 정지 항목에서 제외했습니다. 로봇 모델은 손끝에서 가장 가까운 그리퍼 부위까지의 거리를 구하는 데 사용합니다. 손 접근과 비전 입력 누락은 계속 허용 속도에 반영됩니다.

재개 카운트가 중간에 끊기면 UI의 **최근 타이머 초기화 원인**을 확인하세요. 새 카운트가 시작돼도 직전 원인이 표시됩니다.

최대 두 손에서 엄지부터 새끼까지 다섯 손끝의 깊이만 읽습니다. MediaPipe는 내부적으로 손마다 21개 위치를 예측합니다. 화면의 점과 거리 판정에는 손끝만 사용합니다. 실측 관절각으로 구한 그리퍼 몸체와 두 집게의 외곽 상자 중 손끝에 가장 가까운 곳을 선택하며 16 mm의 여유를 반영합니다. 손바닥이나 손목이 손끝보다 로봇에 가까워도 이 거리에 포함되지 않습니다.

실물 모드에서는 시작 자세까지 관절별 최대 10°/초로 가속·감속합니다. 시작 자세 복귀와 ACT 모두 원본 목표를 최대 4개씩 하나의 ROS 궤적으로 보냅니다. 묶음 안에서도 손 접근 판정에 따라 속도가 바뀌며, 묶음 끝에서 ROS 완료 응답을 확인합니다. 손 접근 중에는 제어기 속도를 조절해 같은 목표에서 일시정지하고 재개합니다. UI의 **제어기 적용 속도**는 ROS가 보고한 값입니다. GPU를 기다리는 중 정지가 발생하면 새 관측으로 다시 추론합니다. 시작 시 상자 표시를 인식할 수 없다면 완료 시 직접 `Ctrl+C`로 끝냅니다.

**실측 시 유의점**. 정지 기준은 1 cm의 검출 거리입니다. 카메라 프레임, 손 검출, ROS 속도 반영, 기계 감속에 지연이 있어 실물 정지 거리는 달라집니다. 영상 가림, 시야 밖의 손, 미검출은 단일 카메라로 구별할 수 없습니다. 이 소프트웨어는 인증된 인체 보호 정지 장치가 아닙니다. 첫 실물 확인은 사람이 작업 영역에 들어가지 않은 상태에서 대체 표적 또는 비구동 관찰로 검출과 지연을 확인하고 독립 전원 차단을 준비하세요. 묶음 사이의 ROS 응답 시간과 다음 GPU 추론 시간은 실제 작업 시간에 포함됩니다.

## 보정 파일 만들기

기존 팀 보정 절차를 Ubuntu V4L2 + OpenNI2에서도 사용할 수 있게 연결했습니다. 아래 명령은 모두 `omx-live-gpu`에서 실행합니다.

```bash
mkdir -p hand-act-v2/calibration
.venv/bin/python hand-act-v2/vision/astra_calibrate.py --pattern hand-act-v2/calibration/board.png
.venv/bin/python hand-act-v2/vision/astra_calibrate.py --square-mm 28 --out hand-act-v2/calibration
.venv/bin/python hand-act-v2/vision/fit_astra_geometry.py --dir hand-act-v2/calibration
.venv/bin/python hand-act-v2/vision/astra_calibrate.py --preview-candidate --out hand-act-v2/calibration
.venv/bin/python hand-act-v2/vision/astra_base_calibrate.py --dir hand-act-v2/calibration
```

체크판의 체크 영역을 224 × 168 mm로 인쇄하고 한 칸 길이를 실측합니다. 28 mm와 다르면 `--square-mm`에 실측값을 넣습니다. RGB-D 수집 시 오른쪽 깊이 영상에서 판 중심을 선택하고 `Space`로 여러 거리·각도에서 12장 이상 저장한 뒤 `Q`로 끝냅니다. 베이스 보정에서는 표시된 판 윗변을 로봇 정면으로 놓고 `Space`로 저장합니다. 마지막으로 베이스 회전축 바로 아래 작업대 지점부터 판 중심까지의 앞·왼쪽·높이 거리를 mm로 재서 입력합니다.

```bash
read -r -p "판 중심까지 앞 왼쪽 높이(mm) 세 값을 입력: " FRONT LEFT HEIGHT
.venv/bin/python hand-act-v2/vision/astra_base_calibrate.py --dir hand-act-v2/calibration --axis-to-board-mm "$FRONT" "$LEFT" "$HEIGHT"
```

팀 베이스 보정에는 `astra_board_views.json`도 필요합니다. RGB-D 보정을 다른 PC에서 가져와 베이스만 다시 맞춘다면 원본 촬영 파일도 복사합니다. [팀 비전 코드와 보정 매뉴얼](https://github.com/GC2026-Pproject/vision-robot-control/tree/48242d999b75ae0947bc58b9a430b7a3403d3cda/vision)

## 구성과 확인

- `supervised_act.py`가 GPU 연결, Astra, ROS와 UI를 관리합니다. `proximity.py`의 상태 판정과 `guard_bridge.py`의 취소 처리는 팔로워 쪽에서 동작합니다. Docker와 호스트는 같은 Ubuntu 노트북의 단조 시계를 사용합니다.
- `vision/`은 팀 저장소의 MediaPipe, RGB-D 정렬, 보정 코드를 사용합니다. Linux 캡처와 다중 손 검출을 추가했습니다. 포함된 Google Hand Landmarker의 SHA-256을 팀 코드의 값과 대조합니다.
- `--demo`는 카메라·Docker·GPU 없이 실행합니다. `python3 hand-act-v2/test_supervised.py -v`로 경계값, 센서 끊김, 3초 연속 조건, 취소·재개 순서, UI HTTP 응답을 검증합니다.
- ROS 또는 모터의 오류로 종료하면 원인을 UI와 터미널에 남깁니다. 이때 재개 명령이나 목표를 보내지 않습니다. 화면에 기록된 상태는 로봇 전원 상태를 보증하지 않습니다. [ROS 2 Joint Trajectory Controller](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html)

