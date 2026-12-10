# 1차 개선

손끝에서 OMX-F 팔 전체까지의 판정 거리가 20 cm 미만이면 50%로 감속하고, 10 cm 미만이면 정지합니다.

**[1차 개선 Ubuntu ZIP 다운로드](https://github.com/GC2026-Pproject/vision-robot-control/archive/refs/tags/omx-hand-act-v1.zip)** · [코드 및 설치 안내](https://github.com/GC2026-Pproject/vision-robot-control/tree/omx-hand-act-v1)

기존 UI를 실행한 터미널에서 `Ctrl+C`로 종료하세요. 팀 노트북의 기존 `omx-live-gpu` 폴더에서 처음 한 번 복제합니다.

```bash
git clone --depth 1 --branch 1차-개선 https://github.com/GC2026-Pproject/vision-robot-control.git hand-act-v1
.venv/bin/python -u hand-act-v1/omx_panel.py
```

다음부터는 마지막 줄만 실행하세요. 화면에 **1차 개선 · OMX 팔로워**가 표시됩니다. 기존 설치의 현장 보정과 GPU 접속 설정을 읽어 사용합니다. 다른 실험 버전은 각자의 폴더에서 실행하세요.
