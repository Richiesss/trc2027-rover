#!/usr/bin/env python3
"""夜間の回帰試験の結果を、前の晩と比べて summary.md にまとめる（scripts/nightly.sh から呼ぶ）。

    python3 scripts/nightly_compare.py ~/trc2027/logs/nightly ~/trc2027/logs/nightly/20261202_0030

<日付のフォルダ>/scenarios_*/results.csv を全部読み、シナリオ名ごとに前の晩（同じシナリオを回した直前の晩）と比べる。
悪くなったもの（合格 → 不合格）を先頭に出す。終了コード：悪くなったもの・ビルド失敗があれば 1。
"""
import csv
import sys
from pathlib import Path


def load(day: Path) -> dict:
    rows = {}
    for f in sorted(day.glob('scenarios_*/results.csv')):
        with open(f, newline='') as fh:
            for r in csv.DictReader(fh):
                rows[r['name']] = r
    return rows


def read(path: Path) -> str:
    return path.read_text().strip() if path.exists() else ''


def compare(prev: dict, now: dict):
    """(悪くなった, 良くなった, 新しく不合格, 続けて不合格) のシナリオ名のリスト。"""
    worse, better, new_fail, still_fail = [], [], [], []
    for name, r in now.items():
        ok = r['result'] == '合格'
        p = prev.get(name)
        if p is None:
            if not ok:
                new_fail.append(name)
        elif p['result'] == '合格' and not ok:
            worse.append(name)
        elif p['result'] != '合格' and ok:
            better.append(name)
        elif not ok:
            still_fail.append(name)
    return worse, better, new_fail, still_fail


def summarize(out: Path, day: Path) -> tuple:
    now = load(day)
    status = read(day / 'status.txt')
    # 前の晩：このフォルダより前で、結果があるもののうちいちばん新しいもの
    prev_day = None
    for d in sorted((p for p in out.iterdir() if p.is_dir() and p.name < day.name), reverse=True):
        if load(d):
            prev_day = d
            break
    prev = load(prev_day) if prev_day else {}
    worse, better, new_fail, still_fail = compare(prev, now)
    passed = sum(r['result'] == '合格' for r in now.values())

    head = '問題なし'
    if status == 'build_failed':
        head = 'ビルド失敗'
    elif worse or new_fail:
        head = f'悪くなった {len(worse) + len(new_fail)} 本'
    elif status == 'pytest_failed':
        head = '単体テスト失敗'
    elif passed < len(now):
        head = f'前から不合格 {len(now) - passed} 本'

    lines = [f'# 夜間の回帰試験 {day.name}：{head}', '',
             f'- main：{read(day / "commit.txt")}',
             f'- 合格 {passed} / {len(now)}'
             + (f'（前の晩 {prev_day.name}：合格 {sum(r["result"] == "合格" for r in prev.values())} / {len(prev)}）'
                if prev_day else '（比べる前の晩なし）')]
    if status:
        lines.append(f'- 状態：{status}（ログ：{day}/build.log・pytest.log）')

    def section(title, names, src):
        if names:
            lines.extend(['', f'## {title}', ''])
            for n in names:
                r = src[n]
                lines.append(f'- `{n}`：{r["result"]}　{r.get("problems", "")}　ログ {r.get("log", "")}')

    section('悪くなった（前の晩は合格）', worse, now)
    section('新しく不合格（前の晩は回していない）', new_fail, now)
    section('良くなった', better, now)
    section('前から不合格', still_fail, now)
    for f in sorted(day.glob('scenarios_*/results.md')):
        lines.extend(['', f'## 結果の表（{f.parent.name}）', '', f.read_text().strip()])

    text = '\n'.join(lines) + '\n'
    (day / 'summary.md').write_text(text)
    latest = out / 'latest.md'
    if latest.is_symlink() or latest.exists():
        latest.unlink()
    latest.symlink_to(day / 'summary.md')
    bad = status == 'build_failed' or bool(worse or new_fail)
    return text, bad


def main():
    if len(sys.argv) != 3:
        print(__doc__, file=sys.stderr)
        return 2
    text, bad = summarize(Path(sys.argv[1]), Path(sys.argv[2]))
    print(text.split('\n## 結果の表')[0])
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
