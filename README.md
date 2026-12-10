# 1차 개선

OMX-F가 ACT로 물체를 옮기는 동안 Astra가 손끝과 로봇 사이의 거리를 추적합니다. 접근 중 판정 거리 20 cm 이상은 정상, 10 cm 이상 20 cm 미만은 50% 감속, 10 cm 미만은 정지입니다. 그리퍼를 포함한 팔 전체에서 가장 가까운 부위를 사용합니다. 영상이 유효한 상태에서 정지 후 손이 3초 연속 사라지면 진행 중이던 동작을 재개합니다.

## 기존 팀 노트북에서 실행

기존 조작 UI를 해당 터미널에서 `Ctrl+C`로 종료하고, 팀 노트북의 기존 `omx-live-gpu` 폴더에서 아래를 실행하세요. 처음 한 번만 복제하면 됩니다.

```bash
git clone --depth 1 --branch 1차-개선 https://github.com/GC2026-Pproject/vision-robot-control.git hand-act-v1
.venv/bin/python -u hand-act-v1/omx_panel.py
```

브라우저에서 [OMX 조작 화면](http://127.0.0.1:8765)을 엽니다. 상단에 **1차 개선 · OMX 팔로워**가 표시되고 첫 화면은 관찰 모드입니다. 실제 구동은 UI의 팔로워 실행, 시작 자세로 이동, ACT 실행 버튼으로 조작합니다. SSH와 sudo 인증은 실행한 터미널에서 입력합니다.

[1차 개선 ZIP을 직접 받을 수도 있습니다.](https://github.com/GC2026-Pproject/vision-robot-control/archive/refs/tags/omx-hand-act-v1.zip) 압축을 풀고 `omx_panel.py`가 보이는 폴더 이름을 `hand-act-v1`으로 정해 위 `omx-live-gpu` 안에 두세요. 이후에는 위 명령의 마지막 줄만 사용합니다.

기존 `hand-act/`의 카메라 보정 두 파일과 장치·GPU 접속 설정을 읽습니다. 같은 카메라와 베이스의 위치를 유지했을 때만 이전 보정을 재사용하세요. 기존 설치가 다른 위치이면 `OMX_EXISTING_HAND_ACT`를 그 폴더의 절대경로로 지정할 수 있습니다. 노트북의 `orbbec-astra/include/openni2_redist/x64`에 있는 SDK는 패널이 실행 시 찾습니다. 기존 실험판은 기존 폴더에서 따로 실행할 수 있습니다.

## 처음 설치하는 경우

장비 없이 화면을 먼저 보려면 이 배포본 폴더에서 `python3 supervised_act.py --demo`를 실행하세요. 모의 화면에는 실물 명령을 보내는 기능이 없습니다.

실물 실행에는 로봇 노트북의 Docker, Orbbec OpenNI2 SDK와 USB 권한, 두 개의 현장 보정 JSON, Tailscale/SSH로 접근 가능한 GPU 서버가 필요합니다. 로봇 노트북에서 가상환경을 만들고 `python -m pip install -r requirements-linux.txt`를 실행하세요. SDK 설치와 보정 순서는 [운영 안내](OPERATIONS.md)에 있습니다. 보정 파일은 배포본의 `calibration/`에 두거나 `OMX_CALIBRATION_DIR`로 지정하세요.

새 노트북에서는 팔로워 USB 경로, 팀 GPU의 SSH 접속명, GPU PC에 있는 체크포인트의 절대경로를 지정합니다. 아래 꺾쇠 안의 값은 실제 환경에 맞춰 바꾸세요.

```bash
python -u omx_panel.py \
  --port '/dev/serial/by-id/<팔로워 장치>' \
  --server '<계정>@<GPU 호스트>' \
  --remote-model '/<GPU PC 저장소>/models/omx-act-box-o-20k/pretrained_model'
```

환경변수 이름은 각각 `OMX_FOLLOWER_PORT`, `OMX_GPU_SERVER`, `OMX_REMOTE_MODEL`입니다. GPU에는 팀 학습용 Docker 이미지 `omx-act-training:cyclo-v1`과 [20k ACT 체크포인트](https://github.com/GC2026-Pproject/vision-robot-control/tree/model/omx-act-box-o-20k/models/omx-act-box-o-20k/pretrained_model)가 필요합니다. 체크포인트를 새로 받을 때는 Git LFS로 실제 가중치 파일을 내려받으세요.

## 실험 기록

UI의 판정 거리는 손끝과 로봇 링크의 외곽 상자 사이 3D 거리에서 기존 여유 16 mm를 뺀 값입니다. 10 cm는 소프트웨어 정지 요청 경계이며 실제 제동 거리는 현장에서 측정해야 합니다. 그리퍼 몸체·양쪽 집게만 대상으로 하는 5 cm/1 cm 실험은 별도 버전입니다.

로봇 형상과 라이선스는 [ROBOTIS OpenMANIPULATOR](https://github.com/ROBOTIS-GIT/open_manipulator)와 [동봉 라이선스](models/LICENSE-ROBOTIS)를 참고하세요. 손 검출에는 동봉된 Google MediaPipe 모델을 사용합니다. [Google Hand Landmarker](https://developers.google.com/edge/mediapipe/solutions/vision/hand_landmarker) · [모델 카드 및 라이선스](https://huggingface.co/litert-community/MediaPipe-HandLandmarker-Full)
