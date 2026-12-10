# 2차 개선 · 그리퍼 거리 제어

Astra 영상의 손끝과 OMX-F의 움직이는 그리퍼 몸체·양쪽 집게 사이에서 가장 짧은 거리를 구합니다. 판정 거리 1 cm 이하는 정지, 1~5 cm는 25%, 5~10 cm는 50%, 10~20 cm는 75%, 20 cm 초과는 100%를 요청합니다. 각 경계값은 더 낮은 속도에 포함합니다. 판정 거리는 모델 외곽까지의 측정 거리에서 1.6 cm를 뺀 값입니다. 회차별 평가 결과는 ACT 종료 후 UI에 표시됩니다.

[Ubuntu 실행 코드 및 설치 안내](https://github.com/GC2026-Pproject/vision-robot-control/tree/2차-개선) · [Ubuntu용 ZIP 다운로드](https://github.com/GC2026-Pproject/vision-robot-control/archive/refs/heads/2차-개선.zip)

팀 Ubuntu 노트북에서 기존 UI를 종료한 뒤 실행합니다.

```bash
cd "$HOME/문서/카카오톡 받은 파일/omx-live-gpu"
git clone --depth 1 --single-branch --branch 2차-개선 https://github.com/GC2026-Pproject/vision-robot-control.git hand-act-v2
.venv/bin/python -u hand-act-v2/omx_panel.py
```

이후에는 같은 디렉터리에서 마지막 줄로 실행합니다. [조작 화면](http://127.0.0.1:8765)에서 **ACT 실행**을 누릅니다. 회차별 HTML과 CSV는 `hand-act-v2/metrics/`에 저장됩니다. 팔 전체 기준 20/10 cm 실험은 [1차 개선](../1차%20개선/README.md)을 사용하세요.
