# 2차 개선 ACT 실험 지표

팀 노트북의 `hand-act-v2`에서 기존처럼 `omx_panel.py`를 실행하고 **ACT 실행**을 누르면 한 번의 실행 기록이 생성됩니다. 파일은 `hand-act-v2/metrics/<날짜_회차_시각>/`에 저장됩니다. 패널과 터미널에 전체 경로가 나옵니다. `OMX_V2_METRICS_DIR`로 기록 위치를 지정할 수 있습니다. 관찰·데모·팔로워 연결·단독 자세 복귀는 실험 횟수에서 제외합니다.

## 무엇을 측정하는가

- **성공과 시간**. O에 상자가 놓이고 팔이 시작 자세로 돌아왔다는 기존 완료 판정이 성립하면 `success=true`입니다. `act_duration_s`는 시작 자세 준비 후부터 완료·중지·오류까지, `preparation_and_act_s`는 시작 자세 복귀를 포함한 시간입니다. ACT에 진입하기 전의 오류는 시도 횟수에 포함하지 않습니다. 중간 중지와 오류는 별도 상태로 기록합니다.
- **거리와 감속**. `vision.csv`의 `measured_mm`는 모든 손끝 깊이가 유효할 때 손끝과 그리퍼 모델 사이의 최소 거리 추정값입니다. `clearance_mm`는 기존 16 mm 여유를 차감한 판정 거리입니다. `hand_bound`는 일부 깊이가 빠져 하한만 계산된 프레임입니다. 거리 유효성이 없으면 해당 칸은 비어 있습니다.
- **실제 이동 속도 추정**. 관절 엔코더 6개와 동봉된 로봇 모델의 `end_effector_link`로 계산한 공구 중심점 속도를 `motion.csv`에 mm/s로 기록합니다. `normal_tcp_mm_s`와 `slow_tcp_mm_s`는 ACT 목표가 활성이고, 구간 양 끝에서 제어기가 각각 100% 또는 동일한 감속 단계(25%, 50%, 75%)를 보고한 표본의 총 이동거리 ÷ 시간입니다. `observed_speed_ratio_pct`는 이 두 평균의 비율입니다. 각 단계를 따로 계산한 값은 slow25_tcp_mm_s, slow50_tcp_mm_s, slow75_tcp_mm_s입니다. 서로 다른 경로·가감속 구간의 영향이 포함되므로 같은 경로 구간 비교에는 `robot.csv`와 `motion.csv`를 사용하세요.
- **정지 반응**. `stops.csv` 한 줄은 ACT 중 온전한 관측으로 판정 거리 1 cm 이하에 진입한 사건입니다. 직전 유효 프레임에서 구역 밖 또는 손 미검출이 확인돼야 합니다. `to_command_ms`는 진입 프레임을 읽기 시작한 시각부터 실제 0% 속도 요청을 발행할 때까지입니다. `to_still_ms`는 같은 진입부터 엔코더 정지가 관측된 구간의 시작까지입니다. 0% 제어기 피드백이 있고, 6축 각각의 변동 폭이 2틱 이하인 상태를 최소 3표본·0.20초간 확인합니다. 진입 전 TCP 이동이 5 mm/s보다 크고 관측 공백이 0.25초 이하인 구간에서 계산합니다. 이미 정지했거나 표본이 부족한 항목은 빈칸이며 사건별 `status`가 이유를 표시합니다. `estimated_clearance_at_still_mm`는 이때 가까운 유효 영상의 여유 차감 전 모델 거리입니다. 독립 실측에 의한 제동거리와 구분해야 합니다.
- **시간축과 누락**. CSV의 `t_s`는 실행 시작을 0으로 한 초입니다. 영상은 호스트 프레임 읽기 시작, `commands.csv`는 ROS 발행 직후, 관절값은 ROS 피드백 타임스탬프를 노트북의 단조 시계로 환산합니다. 노트북과 로컬 ROS 컨테이너의 시계를 사용합니다. 표본 사이의 진입 시각, 미검출된 손, 실제 접촉 여부는 이 로그만으로 확인할 수 없습니다. `recording_dropped`가 0보다 크면 해당 실행을 불완전 기록으로 표기하세요.

## 보고서 파일

| 파일 | 용도 |
|---|---|
| `summary.csv` / `summary.json` | 1회 결과. 속도, 정지 건수, 지연 중앙값·최댓값과 유효 표본 수 |
| `vision.csv`, `robot.csv`, `commands.csv`, `events.csv` | 영상별 거리, 관절 틱과 허용·제어기 속도, 실제 속도 명령, 단계 시각 |
| `motion.csv`, `stops.csv` | TCP 이동 궤적과 진입 사건별 정지 분석 |
| `run.json` | 실행 상태, UTC 시작 시각, 기록 누락·오류. 강제 종료로 `recording`에 남은 실행은 자동 성공 집계에서 제외 |
| `reference.csv` | 독립 기준 측정 입력용. 처음에는 헤더만 있음 |

팀 노트북의 `omx-live-gpu` 폴더에서 여러 실행을 한 표로 모읍니다. `metrics/runs.csv`와 `metrics/totals.json`이 생성됩니다.

```bash
.venv/bin/python hand-act-v2/metrics_report.py --all hand-act-v2/metrics
```

## 독립 영상으로 정지 구간을 평가할 때

`stop_trial`은 독립 영상에서 정지 요청이 필요하다고 판독한 **1회 접근**의 시작·끝입니다. `no_hand`는 손이 없다고 독립 확인한 구간입니다. 구간은 ACT 수행 시간 안에, 같은 종류끼리 중복 없이 시작 시각 순으로 넣으세요. `stop_request_miss_rate`는 라벨 구간 중 새 0% 요청도 없고 이미 정지 적용 중이지도 않았던 비율입니다. `zero_commands_per_10min`은 라벨링한 무손 구간에서 10분당 0% 전환 횟수이며 센서 고장 등 정당한 정지 원인도 포함할 수 있습니다. 표본이 없으면 비율은 공란입니다.

```csv
label,start_s,end_s,distance_mm
stop_trial,9.5,10.2,
no_hand,14.0,19.0,
```

위 숫자는 형식 예시입니다. 입력한 뒤 해당 실행 폴더로 보고서를 다시 만들고 전체 집계를 갱신하세요.

```bash
.venv/bin/python hand-act-v2/metrics_report.py hand-act-v2/metrics/<실행ID>
.venv/bin/python hand-act-v2/metrics_report.py --all hand-act-v2/metrics
```
