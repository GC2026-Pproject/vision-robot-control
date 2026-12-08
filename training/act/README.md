# OMX-F 상자 옮기기 · 원격 GPU에서 ACT 학습

팀원 노트북에서는 VS Code를 열고, 집 GPU PC에서 저장소·데이터·학습 컨테이너를 실행합니다. 학습 대상은 **표시된 위치의 상자를 집어 O에 놓고 빈 집게를 처음 자세로 돌리는 동작**입니다.

## 1. 노트북에서 집 GPU PC 열기

1. 두 PC에서 Tailscale에 연결합니다. GPU PC에는 SSH 서버와 로그인할 계정이 있어야 합니다.
2. 노트북의 VS Code에 **Remote - SSH** 확장을 설치합니다. `Ctrl+Shift+P` → **Remote-SSH: Connect to Host...** 에서 `계정@GPU-PC의-Tailscale-IP`를 입력합니다. Tailscale 장치 이름으로도 접속할 수 있습니다.
3. 새 창 왼쪽 아래의 **SSH 호스트 이름**을 확인한 뒤 **Terminal → New Terminal**을 엽니다. 아래 명령은 이 원격 터미널에서 실행합니다.

학습 런타임은 **x86-64 Linux, NVIDIA GPU, Docker의 CUDA 지원**을 기준으로 합니다. GPU PC가 Windows라면 Docker GPU가 동작하는 WSL2 Linux 환경에서 아래 Bash 명령을 실행하세요. VS Code 작업 메뉴를 쓰려면 그 Linux 환경을 원격 폴더로 열어야 합니다. SSH가 Windows PowerShell로 연결됐다면 터미널에서 `wsl`로 들어가 아래 명령부터 사용할 수 있습니다. [VS Code Remote - SSH](https://code.visualstudio.com/docs/remote/ssh) · [NVIDIA Docker GPU 확인](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/sample-workload.html)

## 2. GPU PC에 코드와 데이터 받기

```bash
hostname
nvidia-smi
docker version
git clone --branch training/omx-act-remote-gpu --single-branch https://github.com/GC2026-Pproject/vision-robot-control.git
cd vision-robot-control
bash training/act/run.sh check
```

코드와 Cyclo 데이터는 같은 브랜치에 있습니다. 두 변경이 `main`에 병합된 뒤에는 기본 브랜치를 클론해도 됩니다. 첫 검사는 ROBOTIS 이미지를 받고, GPU를 확인한 뒤 67개 에피소드 각각의 첫 프레임과 마지막 프레임을 디코딩하고 실제 샘플 하나를 ACT에 통과시킵니다. 마지막에 `ACT forward on cuda`가 나오면 준비됐습니다. 첫 이미지 다운로드와 체크포인트 저장을 위해 GPU PC의 Docker 디스크와 작업 폴더에 여유 공간을 확보하세요. 기반 이미지는 이 프로젝트에서 확인한 Docker 표시 크기가 약 37 GB입니다.

### Docker에서 `AMD CDI spec not found`가 뜰 때

Ubuntu의 `nvidia-smi -L`에서 RTX가 보이는데 Docker에서 이 오류가 뜨면, 아래 명령으로 Docker에 NVIDIA 장치를 직접 지정해 확인하세요.

```bash
docker run --rm --device=nvidia.com/gpu=all --entrypoint nvidia-smi omx-act-training:cyclo-v1 -L
```

RTX 모델명이 나오면 현재 학습 브랜치에서 `git pull --ff-only` 후 `bash training/act/run.sh check`를 실행하세요. 검사·학습·재개는 NVIDIA CDI로 PyTorch의 CUDA 접근을 먼저 확인하며, 기존 Docker GPU 런타임도 지원합니다. 위 명령에서도 장치를 찾지 못하면 GPU PC에서 `nvidia-ctk --debug cdi list`로 `nvidia.com/gpu=all`이 등록됐는지 확인하세요. [Docker CDI 장치 지정](https://docs.docker.com/reference/cli/docker/container/run/#cdi-devices) · [NVIDIA CDI 진단](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/cdi-support.html)

## 3. VS Code에서 학습 시작

원격 VS Code의 **File → Open Folder...**에서 방금 받은 `vision-robot-control` 폴더를 엽니다. **Terminal → Run Task...**에서 아래 작업을 선택합니다. 실행 이름 기본값은 `box-o`입니다.

| VS Code 작업 | 원격 터미널에서 같은 동작 |
| --- | --- |
| ACT: GPU 및 데이터 검사 | `bash training/act/run.sh check` |
| ACT: 학습 시작 | `bash training/act/run.sh train box-o` |
| ACT: 학습 로그 | `bash training/act/run.sh logs box-o` |
| ACT: 체크포인트에서 재개 | `bash training/act/run.sh resume box-o` |

**학습 시작**은 집 GPU PC에 분리된 Docker 컨테이너를 띄웁니다. VS Code나 SSH를 닫아도 GPU PC와 Docker가 켜져 있으면 학습이 계속됩니다. **학습 로그**에서 `Start offline training` 뒤에 `step`과 `loss`가 올라가는지 확인하세요. 로그 보기에서 `Ctrl+C`를 눌러도 학습은 계속됩니다.

기본 설정은 **20,000스텝, 배치 8, 2,000스텝마다 저장**입니다. 이 값은 첫 실험용 설정입니다. **GPU 메모리 부족**이면 새 이름으로 배치를 줄여 시작할 수 있습니다.

```bash
BATCH_SIZE=4 bash training/act/run.sh train box-o-b4
```

실행시간을 가늠하고 저장까지 빠르게 시험하려면 **집 GPU에서** 다음 명령을 사용하세요. 성공하면 별도의 `box-o` 실행으로 본학습을 시작합니다.

```bash
STEPS=2 BATCH_SIZE=2 SAVE_FREQ=1 bash training/act/run.sh train smoke
bash training/act/run.sh logs smoke
```

## 4. 결과와 재개

- 로그는 `outputs/act/logs/box-o.log`에 쌓입니다. 정상 종료 시 `End of training`과 `ACT exit code 0`이 남습니다.
- 배포할 모델 폴더는 `outputs/act/box-o/checkpoints/last/pretrained_model/`입니다. `model.safetensors`와 설정 파일을 함께 가져가세요. `last`는 저장된 최신 스텝을 가리킵니다.
- 중단하려면 GPU PC에서 `docker stop omx-act-box-o`를 실행하세요. 재개는 같은 이름으로 마지막 **저장이 끝난** 체크포인트에서 시작합니다. 모델과 최적화 상태를 복구하므로 `checkpoints` 전체를 보관하세요. 첫 저장 전에 중단했다면 새 실행 이름으로 시작하세요. GPU PC 재부팅 후에도 같은 작업 폴더에서 재개할 수 있습니다.

## 학습 입력

`datasets/omx_f_box_to_o_return`의 LeRobot v2.1 데이터 **67회, 총 38,405프레임, 기록 메타데이터 기준 20 fps**를 모두 사용합니다. 짧은 시연도 포함됩니다. ACT 입력은 Astra RGB 영상 `observation.images.camera1`(640×480)과 6개 관절의 `observation.state`이며, 출력은 같은 관절 순서의 `action`입니다. 기본 ACT는 100스텝 행동 묶음을 예측합니다.

Cyclo와 같은 LeRobot 커밋 `989f3d05`가 들어간 ROBOTIS Docker 이미지를 고정했습니다. ACT 로봇 정책은 시연으로 새로 학습합니다. 학습용 ResNet-18 영상 백본의 ImageNet 가중치는 첫 학습 때 torchvision이 다운로드해 `outputs/act/.cache`에 보관합니다. Hugging Face나 W&B 로그인, 로봇 USB 연결은 필요 없습니다. 실제 상자를 옮기는 성공률은 학습 후 별도 시연으로 평가하세요.
