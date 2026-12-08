"""MCAP ログから通信・応答の遅延を集計して表示する（遅延対策の前後比較用）.

測り方: coco-operator --record で記録しながら、手動操作で「止まった状態から発進」を何回か行う。
ビジョンを使っていれば world_state の遅延・受信間隔も出る。

例:
    python tools/latency_report.py logs/coco_20261209_120000.mcap --robot 1
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from coco_link.datalog import read_mcap  # noqa: E402
from coco_link.datalog.latency import analyze, summarize  # noqa: E402


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mcap", type=Path)
    ap.add_argument("--robot", type=int, default=1)
    args = ap.parse_args(argv)

    st = analyze(read_mcap(str(args.mcap)), args.robot)
    rows = [
        ("RTT (ping→pong)", st.rtt_ms),
        ("cmd_vel 送信間隔", st.cmd_interval_ms),
        ("world_state 受信間隔", st.vision_interval_ms),
        ("ビジョン推定遅延 latency_ms", st.vision_latency_ms),
        ("発進指令 → duty 出力", st.to_applied_ms),
        ("発進指令 → 車輪回転開始", st.to_motion_ms),
    ]
    for name, vals in rows:
        print(f"{name:<28s} {summarize(vals)}")
    print("\n※「発進指令 → 〜」は telemetry が戻る片道分を含む（RTT/2 が目安）。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
