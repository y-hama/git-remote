#!/usr/bin/env python3
"""作業ボード (doc/process/board.md) のタスクの状態を更新する。
使い方: scripts/board.py S01-T01 完了 "記録の文字列" [完了日]
"""
import sys, re, datetime, pathlib
tid, status = sys.argv[1], sys.argv[2]
note = sys.argv[3] if len(sys.argv) > 3 else ""
date = sys.argv[4] if len(sys.argv) > 4 else (datetime.date.today().isoformat() if status == "完了" else "")
p = pathlib.Path(__file__).resolve().parent.parent / "doc/process/board.md"
lines = p.read_text().split("\n")
for i, l in enumerate(lines):
    c = l.split("|")
    if len(c) > 7 and c[1].strip() == tid:
        c[3], c[5], c[6] = f" {status} ", f" {date} ", f" {note} "
        lines[i] = "|".join(c)
        break
else:
    sys.exit(f"{tid} not found")
# 工程の状態を集計して更新
stage = tid[:3]
rows = [l.split("|") for l in lines if re.match(rf"\| {stage}-T\d\d ", l)]
sts = {r[3].strip() for r in rows}
st = "完了" if sts == {"完了"} else ("未着手" if sts == {"未着手"} else "進行中")
for i, l in enumerate(lines):
    c = l.split("|")
    if len(c) > 5 and c[1].strip() == stage:
        c[4] = f" {st} "; lines[i] = "|".join(c)
lines = [re.sub(r"^- 最終更新: .*", f"- 最終更新: {datetime.date.today().isoformat()}", l) for l in lines]
p.write_text("\n".join(lines))
print(f"{tid}: {status} / {stage}: {st}")
