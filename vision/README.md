# Astra Pro 실시간 손 거리 측정

Orbbec Astra Pro의 컬러·깊이 영상에서 MediaPipe Hand Landmarker가 찾은 손 관절점을 3차원으로 복원한다. 화면에서는 검지 끝과 고정점의 거리 또는 부분 조립한 OMX-F 링크까지의 거리를 볼 수 있다. ACT 연동에서는 프레임별 관절점과 검출 상태를 읽고, 로봇 제어 쪽의 현재 링크 위치와 비교한다. 속도 비율 계산과 로봇 구동은 제어 담당 코드에서 구현한다.

## 1. 설치와 모델 준비

검증 환경은 Windows x64 빌드 26300, Python 3.12.10 x64, CPU 추론, Astra Pro 및 Orbbec OpenNI 2.3.0.86 Windows x64이다. 컬러는 DirectShow MJPG, 깊이는 OpenNI 1 mm 단위이며 둘 다 640×480으로 동작한다. 카메라 캡처는 네이티브 Windows에서 검증했다.

Python 3.12 x64와 Git을 설치한 뒤 PowerShell에서 실행한다.

```powershell
git clone https://github.com/GC2026-Pproject/vision-robot-control.git
cd vision-robot-control\vision
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe hand_tracker.py
```

`hand_tracker.py`는 Google의 Hand Landmarker Float16 v1 가중치를 `models/hand_landmarker.task`에 내려받아 SHA-256을 검증한다. 오프라인 PC에는 이 파일을 같은 경로에 복사하면 된다. [MediaPipe Hand Landmarker](https://developers.google.com/edge/mediapipe/solutions/vision/hand_landmarker)

## 2. 카메라 연결과 보정

1. [Orbbec OpenNI SDK 안내](https://www.orbbec.com/developers/openni-sdk/)에서 Windows용 카메라 드라이버를 설치하고 OpenNI SDK **2.3.0.86** Windows 압축을 `vision/sdk/`에 푼다. Astra를 PC USB에 직접 연결한다. 장치 관리자에서 `Astra Pro HD Camera`와 Orbbec 깊이 장치가 모두 보이는지 확인한다.
2. PowerShell에서 SDK 폴더를 지정하고 컬러·깊이 프레임을 확인한다. 새 PowerShell을 열면 환경 변수를 다시 지정한다.

```powershell
$sdk = @(Get-ChildItem .\sdk -Recurse -Filter OpenNI2.dll |
    Where-Object FullName -Like '*\Win64-Release\sdk\libs\OpenNI2.dll')
if ($sdk.Count -ne 1) { throw 'Select the Win64-Release/sdk/libs folder from the Orbbec SDK' }
$env:ASTRA_OPENNI_DIR = $sdk[0].DirectoryName
.\.venv\Scripts\python.exe astra_calibrate.py --check
```

3. 새 카메라라면 보정판을 생성한다. 그림의 체크 패턴을 **가로 224 mm × 세로 168 mm**로 출력하고 한 칸이 28 mm인지 잰다. 패턴의 윗변 방향을 표시한다. 출력 후 한 칸의 실측 길이가 다르면 수집할 때 `--square-mm`에 그 값을 넣는다.

```powershell
.\.venv\Scripts\python.exe astra_calibrate.py --pattern output\charuco.png
.\.venv\Scripts\python.exe astra_calibrate.py --square-mm 28
```

4. 보정판을 평평하게 유지한 채 화면의 여러 위치와 거리에서 기울기를 바꿔 촬영한다. 오른쪽 깊이 화면에서 보정판 중앙을 클릭하고, 왼쪽에 코너가 12개 이상 잡혔을 때 `Space`로 저장한다. 서로 다른 자세를 최소 12개, 가능하면 20개 이상 모은 뒤 `Q`로 닫는다. 아래 명령으로 정렬을 계산하고, `Space`로 영상을 고정한 뒤 양쪽에서 같은 모서리를 찍어 픽셀 차이를 확인한다.

```powershell
.\.venv\Scripts\python.exe fit_astra_geometry.py
.\.venv\Scripts\python.exe astra_calibrate.py --preview-candidate
```

보정값은 `output/astra_alignment/astra_rgbd_candidate.json`에 저장된다. 같은 카메라와 해상도에서 검증된 파일이 있으면 이 경로에 복사해 재사용할 수 있다. 보정 출력의 판 간격 오차는 손과 팔 사이의 거리 정확도와 별도로 검증한다.

### 로봇 베이스 좌표가 필요한 경우

카메라와 베이스를 고정하고 보정판을 평평하게 놓는다. 표시한 윗변이 로봇 정면을 가리키도록 놓고, 아래 첫 명령의 창에서 `+X FRONT`가 로봇 정면, `+Y LEFT`가 로봇 왼쪽인지 확인한다. 보정판 코너가 12개 이상 잡히면 `Space`로 저장하고 `Q`로 닫는다. 베이스 회전축 바로 아래의 작업대 지점에서 보정판 중심까지의 앞/왼쪽/높이 차이를 mm로 잰다. 판 중심이 뒤쪽이나 오른쪽이면 해당 값은 음수이다. 아래의 `200 0 0`은 예시이다.

```powershell
.\.venv\Scripts\python.exe astra_base_calibrate.py
.\.venv\Scripts\python.exe astra_base_calibrate.py --axis-to-board-mm 200 0 0
```

결과는 `output/astra_alignment/astra_to_omx_base.json`에 저장된다. 보정판 윗변을 실제 정면의 반대로 놓고 촬영한 경우에만 계산 명령에 `--board-rotated-180`을 추가한다. 카메라나 로봇 베이스를 옮겼으면 이 단계부터 다시 진행한다.

## 3. 실행

보정 미리보기, 손 거리 창, JSON 스트림은 카메라를 사용하므로 한 번에 하나씩 실행한다.

```powershell
# 검지 끝과 고정점의 거리, 줄자 대조 모드
.\.venv\Scripts\python.exe astra_calibrate.py --hand-benchmark

# 프레임별 JSON 스트림, 로봇 없이 실행 가능
.\.venv\Scripts\python.exe stream.py

# 로봇 베이스 좌표의 JSON 스트림
.\.venv\Scripts\python.exe stream.py --base-transform output\astra_alignment\astra_to_omx_base.json
```

거리 창에서 `Space`로 정지하고 왼쪽 컬러 화면의 평평한 기준점을 클릭한 뒤 `Space`로 재개한다. 화면의 거리는 검지 끝부터 기준점까지의 3D 거리(cm)이다. `1`, `2`, `3`을 누르면 각각 실측 10, 20, 30 cm 조건으로 2초 준비 후 3초 동안 기록한다. 검지 끝과 기준점의 높이를 맞춘다. `R`은 기준점 초기화, `Q`는 종료이다. 결과는 `output/astra_alignment/astra_hand_benchmark.jsonl`에 저장된다.

ID 11·12 부분 팔 오버레이는 베이스 보정을 마친 뒤 다음 명령으로 연다.

```powershell
.\.venv\Scripts\python.exe -m pip install -r requirements-partial-arm.txt
.\.venv\Scripts\python.exe astra_calibrate.py --live-partial-arm
```

부분 팔 모드는 OpenRB-150 한 대를 Windows에 직접 연결해 두 모터의 위치 레지스터를 읽는다. 베이스 기둥과 위팔을 표시하므로 두 파란 원이 실제 어깨 축과 위팔 끝 축을 가리키는 것을 확인한 후 `V`를 눌러 추정 거리를 표시한다. COM 포트는 다른 제어 프로그램과 공유할 수 없다. ACT 연동에는 포트를 점유하지 않는 `stream.py`를 사용한다.

## 4. 제어 코드에서 결과 읽기

최소 예제는 [examples/read_proximity.py](examples/read_proximity.py)이다. 같은 PC에서 비전 프로세스를 자식으로 실행해 stdout의 JSON Lines를 읽는다. `stream.py`로 넘길 옵션을 예제 뒤에 함께 붙일 수 있다.

```powershell
.\.venv\Scripts\python.exe examples\read_proximity.py --frames 30
.\.venv\Scripts\python.exe examples\read_proximity.py --base-transform output\astra_alignment\astra_to_omx_base.json
```

| 필드 | 의미 |
|---|---|
| `schema_version`, `seq` | 현재 형식 버전 1, 프로세스 시작 시 0부터 증가하는 일련번호 |
| `timestamp_unix_ns` | RGB와 깊이 프레임을 모두 받은 직후의 호스트 Unix 시각(ns). `camera_error`에서는 오류를 처리한 시각 |
| `timestamp_monotonic_ns` | 같은 PC에서 최신성 계산에 쓰는 단조 시각(ns). 실제 하드웨어 노출 시각과는 차이가 있을 수 있음 |
| `hand_detected` | MediaPipe에서 손을 검출하면 `true`, 검출 결과가 비어 있으면 `false`, 카메라 오류 시 `null` |
| `coordinate_frame` | 기본 `astra_rgb_optical`은 +X 오른쪽, +Y 아래, +Z 전방. `--base-transform` 사용 시 `omx_base`는 +X 정면, +Y 왼쪽, +Z 위쪽 |
| `landmarks` | 센서 깊이가 유효한 손 관절점 목록. 각 항목의 `id`는 MediaPipe 인덱스(검지 끝은 8), `xyz_m`는 해당 좌표계의 X/Y/Z(미터) |
| `reference_point_m`, `distance_m` | `--reference-m X Y Z`로 같은 좌표계에서 지정한 고정점과 가장 가까운 유효 손 관절점 사이의 3D 거리(미터). 기준점이나 유효 관절점이 없으면 거리 `null` |

`status`는 다음과 같이 구분한다.

- `ok` — 손 관절점 중 하나 이상에 실측 깊이가 있다.
- `no_hand` — 영상 쌍과 정렬된 깊이가 들어왔으나 모델이 손을 검출하지 않았다. 가림, 시야 밖, 검출 실패가 포함될 수 있다.
- `depth_unavailable` — 영상 쌍은 들어왔으나 정렬된 깊이 또는 손 관절점 깊이가 없다.
- `camera_error` — 장치 열기나 프레임 읽기에 실패했다. 오류 레코드 이후 비전 프로세스는 종료 코드 1을 반환한다.

예제는 샘플의 단조 시각으로 지연을 확인한다. 기본 500 ms 안에 새 줄이 없거나 샘플이 500 ms를 넘으면 `unavailable`로 표시한다. 카메라 응답이 멈추거나 프로세스가 종료되어 오류 레코드조차 못 받는 상황에는 이 타임아웃과 EOF를 사용한다. `no_hand`는 카메라가 동작하면서 손을 찾지 못한 상태로, 작업 영역이 비었다는 것을 보장하지 않는다.

실제 Astra에서 `stream.py --frames 30 --reference-m 0 0 0.8`을 실행했을 때의 레코드이다. 읽기 쉽게 가장 가까웠던 관절점만 남겼다. 이 프레임의 검지 끝과 지정한 고정점 사이 거리는 약 14 cm였다.

```json
{
  "schema_version": 1,
  "seq": 0,
  "timestamp_unix_ns": 1796713253745472900,
  "timestamp_monotonic_ns": 3342453000000,
  "status": "ok",
  "hand_detected": true,
  "coordinate_frame": "astra_rgb_optical",
  "landmarks": [{"id": 8, "xyz_m": [0.085284, -0.035233, 0.904]}],
  "reference_point_m": [0.0, 0.0, 0.8],
  "distance_m": 0.139035
}
```

ACT 제어에서는 `omx_base`의 손 좌표를 관절 피드백으로 계산한 현재 링크와 같은 좌표계에서 비교한다. 링크를 캡슐로 근사하는 경우 [nearest_capsule](geometry.py)에 손 점들과 `(이름, 시작점_m, 끝점_m, 반경_m)` 목록을 전달하면 최소 거리(미터)를 구할 수 있다. 손 검출 결과와 관절 피드백 모두 최신값인지 확인한다. 이 스트림은 속도 비율을 발행하지 않는다.

예제의 단조 시각 비교는 비전과 수신기가 같은 네이티브 Windows 환경에 있을 때 사용한다. ACT가 WSL이나 별도 PC에 있으면 JSON을 전달하는 부분을 붙이고, 해당 수신 환경의 시계로 수신 타임아웃을 관리한다.

## 5. 로봇 없는 검증 명령

```powershell
.\.venv\Scripts\python.exe -m unittest discover -s tests -v
.\.venv\Scripts\python.exe astra_calibrate.py --check
.\.venv\Scripts\python.exe stream.py --frames 30
.\.venv\Scripts\python.exe examples\read_proximity.py --frames 30
```
