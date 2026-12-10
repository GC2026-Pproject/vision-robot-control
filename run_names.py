"""Daily ACT run numbers, using the Korea Standard Time calendar."""
from contextlib import closing
from dataclasses import dataclass
from datetime import datetime, timedelta, timezone
from html import escape
import json
from pathlib import Path
import re
import sqlite3

KST = timezone(timedelta(hours=9))
OLD = re.compile(r"(\d{8}T\d{6}Z)-[0-9a-fA-F]{8}")
NEW = re.compile(r"(\d{4}-\d{2}-\d{2})_(\d{3,})회차_(\d{2}시\d{2}분\d{2}초)")


@dataclass(frozen=True)
class RunName:
    folder: Path
    started: datetime
    number: int

    @property
    def title(self):
        return f"{self.started:%Y-%m-%d} · {self.number:03d}회차 · {self.started:%H:%M:%S}"


def identify(folder):
    new = NEW.fullmatch(folder.name)
    old = OLD.fullmatch(folder.name)
    requested = int(new[2]) if new else None
    try:
        data = json.loads((folder / "run.json").read_text(encoding="utf-8-sig"))
        stamp = datetime.fromisoformat(data["started_utc"].replace("Z", "+00:00"))
        if stamp.tzinfo is not None:
            return stamp.astimezone(KST), requested
    except (OSError, UnicodeError, ValueError, TypeError, KeyError, AttributeError):
        pass
    try:
        if new:
            return datetime.strptime(new[1] + new[3], "%Y-%m-%d%H시%M분%S초").replace(tzinfo=KST), requested
        if old:
            utc = datetime.strptime(old[1], "%Y%m%dT%H%M%SZ").replace(tzinfo=timezone.utc)
            return utc.astimezone(KST), None
    except ValueError:
        pass
    return None


def sync_runs(root, start=None):
    root = Path(root).expanduser().resolve()
    if start is None and not root.is_dir():
        return []
    root.mkdir(parents=True, exist_ok=True)
    with closing(sqlite3.connect(root / ".omx-run-names.sqlite3", timeout=15)) as db, db:
        db.execute("BEGIN IMMEDIATE")
        db.execute("CREATE TABLE IF NOT EXISTS runs (folder TEXT PRIMARY KEY, day TEXT NOT NULL, number INTEGER NOT NULL, stamp TEXT NOT NULL, UNIQUE(day, number))")
        known = {}
        occupied = {}
        for name, day, number, stamp in db.execute("SELECT folder,day,number,stamp FROM runs"):
            known[name] = RunName(root / name, datetime.fromisoformat(stamp), number)
            occupied.setdefault(day, set()).add(number)

        def register(folder, stamp, number):
            day = stamp.date().isoformat()
            db.execute("INSERT INTO runs VALUES (?,?,?,?)", (folder.name, day, number, stamp.isoformat()))
            occupied.setdefault(day, set()).add(number)
            return RunName(folder, stamp, number)

        visible, pending = [], []
        for folder in root.iterdir():
            if folder.is_symlink() or not folder.is_dir():
                continue
            if folder.name in known:
                visible.append(known[folder.name])
            else:
                parsed = identify(folder)
                if parsed:
                    stamp, requested = parsed
                    pending.append((requested is None, stamp, folder.name, requested))
        for _, stamp, name, requested in sorted(pending):
            used = occupied.setdefault(stamp.date().isoformat(), set())
            number = requested or 1
            while number in used:
                number += 1
            visible.append(register(root / name, stamp, number))
        if start is None:
            return sorted(visible, key=lambda r: (r.started, r.number), reverse=True)

        stamp = start.astimezone(KST)
        number = max(occupied.get(stamp.date().isoformat(), ()), default=0) + 1
        while True:
            folder = root / f"{stamp:%Y-%m-%d}_{number:03d}회차_{stamp:%H시%M분%S초}"
            try:
                folder.mkdir()
                break
            except FileExistsError:
                number += 1
        return register(folder, stamp, number)


def result_link(folder):
    from urllib.parse import quote
    return (f'<a href="/result/{quote(folder.name,safe="")}">결과 보기</a>'
            if (folder/"result.html").is_file() else "—")


def runs_page(root):
    rows = sync_runs(root)
    body = "".join(
        f'<tr><td>{row.started:%Y-%m-%d}</td><td><strong>{row.number:03d}회차</strong></td>'
        f'<td>{row.started:%H:%M:%S}</td><td><code>{escape(row.folder.name)}</code></td><td>{result_link(row.folder)}</td></tr>'
        for row in rows
    )
    if not body:
        body = '<tr><td colspan="5">저장된 ACT 회차가 없습니다.</td></tr>'
    return ('''<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>ACT 회차 목록</title><style>body{margin:2rem auto;padding:0 1rem;max-width:58rem;font:1rem/1.5 system-ui;color:#173632}h1{font-size:1.4rem}
table{border-collapse:collapse;width:100%}td,th{padding:.55rem .6rem;border-bottom:1px solid #ccd7d4;text-align:left;white-space:nowrap}th{background:#edf4f1}main{overflow-x:auto}</style>
<h1>ACT 회차 목록</h1><main><table><thead><tr><th>날짜</th><th>회차</th><th>시작 시각 (한국)</th><th>저장 폴더</th><th>평가 결과</th></tr></thead><tbody>'''
            + body + '</tbody></table></main></html>').encode("utf-8")
