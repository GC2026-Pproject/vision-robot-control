# OBot · 손과 로봇팔 사이의 거리에 따른 속도 제어

ROBOTIS OMX-F가 상자를 집어 **O 지점**에 놓고 시작 자세로 돌아오는 동안, OBot은 작업자의 손이 로봇팔에 얼마나 가까운지 계산해 이동 속도를 조절합니다. 손이 카메라에 보여도 로봇팔과 충분히 떨어져 있으면 작업을 계속하고, 가까워지면 단계적으로 감속하거나 멈춥니다.

[모의 UI 실행](#장비-없이-시작하기) · [Ubuntu 실물 제어](2차%20개선/README.md) · [실험 결과](#실물-비교-실험) · [데이터와 모델](#코드와-학습-자료)

## 장비 없이 시작하기

`main`에는 Windows용 비전 코드와 MuJoCo 시연이 있습니다. Ubuntu용 조작 화면과 로봇 제어 코드를 받으려면 [**2차-개선 브랜치**](https://github.com/GC2026-Pproject/vision-robot-control/tree/2차-개선)를 선택하세요. 모의 화면은 Git과 Python 3만으로 실행할 수 있습니다.

```bash
git clone --depth 1 --single-branch --branch 2차-개선 https://github.com/GC2026-Pproject/vision-robot-control.git hand-act-v2
cd hand-act-v2
python3 supervised_act.py --demo
```

브라우저에서 [작업 모니터](http://127.0.0.1:8765)를 열면 모의 손 거리에 따라 **100% → 75% → 50% → 25% → 정지 → 재개**가 반복됩니다. 카메라, 로봇, GPU에 연결하지 않습니다. 종료하려면 터미널에서 `Ctrl+C`를 누르세요.

## 작동 원리

원격 GPU에서 실행하는 모방학습 모델 ACT는 컬러 영상과 관절값을 받아 **로봇팔이 따라갈 경로**를 예측합니다. Ubuntu 노트북의 CPU는 손과 로봇팔 사이의 거리를 계산해 **그 경로를 따라가는 속도**를 조절합니다.

```mermaid
flowchart LR
    A["Astra Pro<br/>컬러·깊이 영상"] --> B["MediaPipe<br/>손 위치 추정"]
    B --> C["손과 로봇팔의<br/>최단 거리 계산"]
    D["OMX-F<br/>관절 측정값"] --> C
    C -->|속도 배율| E["ROS 2<br/>궤적 제어기"]
    F["원격 GPU<br/>ACT 추론"] -->|목표 관절 궤적| E
    E --> G["OMX-F<br/>상자 이송 및 복귀"]
```

ChArUco 보정판으로 카메라와 로봇의 좌표계를 맞춥니다. 이후에는 영상 촬영 시점의 관절값으로 로봇팔의 위치를 갱신합니다. 손끝 5개와 손바닥 5개 지점에서 로봇팔 전체까지의 거리 중 가장 짧은 값을 구합니다. 여기서 1.6 cm를 뺀 값이 **판정 거리**입니다.

### 2차 개선 기본 속도 설정

| 판정 거리 | 요청 속도 | 상태 |
|:---|---:|:---|
| 20 cm 초과 | 100% | 정상 |
| 10 cm 초과, 20 cm 이하 | 75% | 감속 3 |
| 5 cm 초과, 10 cm 이하 | 50% | 감속 2 |
| 1 cm 초과, 5 cm 이하 | 25% | 감속 1 |
| 1 cm 이하 | 0% | 정지 |

일부 지점의 깊이를 읽지 못하면 카메라에서 해당 픽셀 방향으로 가상의 선을 그어, 그 선과 로봇팔 사이의 최단 거리도 고려합니다. 이때 `2차-개선` 배포본은 속도를 최대 50%로 제한합니다. [거리 설정과 재개 조건](2차%20개선/README.md#거리와-속도-설정)

> 표의 거리는 속도 명령을 바꾸는 기준입니다. 실제로 멈출 때까지는 영상 처리와 제동에 시간이 걸립니다. 실물 실험 전 [장비 설치와 보정 절차](https://github.com/GC2026-Pproject/vision-robot-control/blob/2차-개선/OPERATIONS.md)를 확인하세요.

## 실물 비교 실험

같은 상자 이송 작업을 세 가지 제어 방식으로 각각 10회씩 수행해 **30회 모두 완료**했습니다. 손의 접근 방향과 머무는 시간은 회차마다 달랐습니다.

| 실험 조건 | 손이 접근할 때의 동작 | 평균 작업 시간 | 평균 정지 시간 | 회차당 정지 명령 |
|:---|:---|---:|---:|---:|
| 1-A · 즉시 정지 | 손이 보이면 거리에 관계없이 정지 | 38.63초 | 9.51초 | 1.0회 |
| 1-B · 단일 감속 | 20 cm 미만에서 50%, 5 cm 미만에서 정지 | **36.23초** | **3.26초** | 17.5회 |
| 1-C · 다단계 감속 | 75% → 50% → 25%로 감속, 1 cm 이하에서 정지 | 38.09초 | 5.03초 | 1.0회 |

평균 정지 시간은 엔코더로 확인한 실제 정지 시간을 회차별로 합산해 구했습니다. 1-C의 작업 시간에는 손이 사라진 뒤 3초간 기다리는 시간이 포함됩니다.

**1-B는 작업을 가장 빨리 끝냈고, 1-C는 1-B보다 정지 명령을 94.29% 적게 보냈습니다.** 실험에서 1-C는 한 번 멈추면 손이 보이는 동안 정지 상태를 유지했습니다. 이 때문에 손이 경계 부근을 오갈 때 정지 명령을 반복하는 횟수가 줄었습니다.

1-C의 평균 영상 처리율은 **30.04 FPS**, 손 검출 F1은 **95.61%**였습니다. 감속·정지 전환 53건 중 영상과 명령을 연결할 수 있었던 46건에서 RGB 입력부터 ROS 명령 발행까지 평균 **62.11 ms**가 걸렸습니다.

## 코드와 학습 자료

실험을 재현할 때는 **배포 버전과 최종 실험의 설정 차이**를 확인하세요. 1차 배포본의 정지 기준은 10 cm 미만이고, 실험 1-B에서는 5 cm 미만으로 설정했습니다. 2차 배포본에서는 손이 충분히 멀어지면 다시 움직일 수 있지만, 실험 1-C에서는 손이 사라진 뒤 3초를 기다렸습니다.

| 목적 | 바로가기 | 주요 내용 |
|:---|:---|:---|
| 손 위치 측정 | [Astra 비전](vision/README.md) | Windows에서 RGB-D 보정, 3차원 손 좌표 계산, JSON 출력 |
| 로봇 제어 | [1차 개선](1차%20개선/README.md) · [2차 개선](2차%20개선/README.md) | Ubuntu에서 단일 감속 또는 다단계 감속 실행 |
| 성능 평가 | [측정 방법](https://github.com/GC2026-Pproject/vision-robot-control/blob/2차-개선/EVALUATION.md) | 회차별 `result.html`과 `evaluation.csv` 해석 |
| 시연 데이터 | [Cyclo 데이터셋](https://github.com/GC2026-Pproject/vision-robot-control/tree/data/omx-box-to-o-67/datasets/omx_f_box_to_o_return) | 상자 이송 및 복귀 67회, 38,405프레임, 20 FPS |
| ACT 학습 | [원격 GPU 학습 가이드](https://github.com/GC2026-Pproject/vision-robot-control/blob/training/omx-act-remote-gpu/training/act/README.md) | 데이터 확인, Docker 학습, 체크포인트 재개 |
| 학습된 모델 | [ACT 체크포인트](https://github.com/GC2026-Pproject/vision-robot-control/tree/model/omx-act-box-o-20k/models/omx-act-box-o-20k/pretrained_model) | 20,000스텝 학습한 가중치와 설정 파일, Git LFS 사용 |

## MuJoCo 사전 시연

실물 실험에 앞서 Astra Pro의 컬러 영상에서 손바닥이 작업대 경계를 통과할 때 가상 로봇의 속도가 어떻게 바뀌는지 확인했습니다. 아래 58%는 이 시연에서 기록한 값입니다.

| 정상 100% | 감속 58% | 정지 0% |
|:---:|:---:|:---:|
| ![손바닥이 작업 구역 밖에 있을 때](demos/astra-tabletop/images/normal.jpg) | ![손바닥이 바깥 경계를 지날 때](demos/astra-tabletop/images/slow.jpg) | ![손바닥이 안쪽 경계를 지날 때](demos/astra-tabletop/images/stop.jpg) |

[시뮬레이션 실행 방법과 시간대별 관찰 결과](demos/astra-tabletop/README.md)
