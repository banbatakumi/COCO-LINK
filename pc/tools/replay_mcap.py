"""MCAP ログを再生して、モードをオフラインで再実行する (docs/data_logging.md §再生).

    python tools/replay_mcap.py logs/coco_20261129_120000.mcap --mode フォーメーション
    python tools/replay_mcap.py logs/xxx.mcap --mode 人追従（隊列） --csv out.csv

記録された「ビジョン + テレメトリ」を入力にして、今のコードのモードがどんな指令を出すかを確かめられる
（ロボットには何も送らない）。--csv で 時刻・ロボット・再生の指令・記録時の指令 を書き出す。
"""

from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from coco_link.datalog.replay import replay  # noqa: E402


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("mcap", type=Path)
    ap.add_argument("--mode", help="再実行するモード名（省略時は入力を流すだけ）")
    ap.add_argument("--hz", type=float, default=20.0, help="制御周期 [Hz]")
    ap.add_argument("--csv", type=Path, help="指令の比較を CSV に書き出す")
    args = ap.parse_args(argv)
    res = replay(args.mcap, args.mode, control_hz=args.hz)
    print(res.summary())
    if res.statuses:
        print("最後の状態:", res.statuses[-1][1])
    if args.csv:
        with args.csv.open("w", newline="", encoding="utf-8-sig") as f:
            w = csv.writer(f)
            w.writerow(["t", "robot", "replay_vx", "replay_wz"])
            for t, cmds in res.commands:
                for rid, (vx, wz) in sorted(cmds.items()):
                    w.writerow([f"{t:.3f}", rid, f"{vx:.4f}", f"{wz:.4f}"])
            w.writerow([])
            w.writerow(["t", "robot", "recorded_vx", "recorded_wz"])
            for t, rid, vx, wz in res.recorded:
                w.writerow([f"{t:.3f}", rid, f"{vx:.4f}", f"{wz:.4f}"])
        print(f"書き出しました: {args.csv}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
