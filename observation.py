"""Independent human observations in the run's monotonic time base."""
import csv
import os
from pathlib import Path
import secrets
import threading
import time
from tempfile import NamedTemporaryFile

LABELS = {"0": "worker_absent", "1": "worker_present"}


class ObservationConflict(Exception):
    pass


class Observation:
    def __init__(self, folder, origin):
        self.path = folder / "observer.csv"
        self.origin = origin
        self.lock = threading.Lock()
        self.rows = []
        self.state = dict(token=secrets.token_hex(16), revision=0, selected=None, enabled=True)

    def _save(self, rows, first=False):
        if first:
            # Exclusive creation also arbitrates with the original terminal observer.
            try:
                f = self.path.open("x", encoding="utf-8", newline="")
            except FileExistsError:
                raise ObservationConflict("이 회차에는 이미 다른 관찰 기록이 있습니다.") from None
        else:
            f = NamedTemporaryFile(mode="w", encoding="utf-8", newline="", delete=False, dir=self.path.parent)
        try:
            with f:
                writer = csv.writer(f)
                writer.writerow(("label", "start_s", "end_s"))
                writer.writerows(rows)
            if not first:
                os.replace(f.name, self.path)
        except BaseException:
            Path(f.name).unlink(missing_ok=True)
            raise

    def select(self, key, token, revision):
        with self.lock:
            state = self.state
            if not state["enabled"] or state["token"] != token:
                raise ObservationConflict("회차가 바뀌었거나 기록이 종료됐습니다.")
            if state["revision"] != revision:
                raise ObservationConflict("관찰 상태가 변경됐습니다. 현재 선택을 확인하세요.")
            if state["selected"] == key:
                return state
            now = time.monotonic() - self.origin
            rows = self.rows.copy()
            if rows:
                rows[-1] = (*rows[-1][:2], now)
            rows.append((LABELS[key], now, ""))
            self._save(rows, first=not self.rows)
            self.rows = rows
            self.state = dict(state, revision=revision + 1, selected=key)
            return self.state

    def finish(self):
        with self.lock:
            if self.state["enabled"]:
                self.state = dict(self.state, enabled=False)
                if self.rows:
                    self.rows[-1] = (*self.rows[-1][:2], time.monotonic() - self.origin)
                    self._save(self.rows)
