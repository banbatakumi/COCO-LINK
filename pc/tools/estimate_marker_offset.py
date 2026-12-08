"""MCAP ログのその場旋回区間から、マーカーの取り付け位置（回転中心からのずれ）を推定する.

結果を config/robots/robot_XX.yaml の marker_offset_x / marker_offset_y に書くと、
操作GUIがビジョン姿勢を回転中心の姿勢に直して制御する。

測り方: 手動操作で「その場旋回（左右どちらでも）」を 1 秒以上 × 数回して MCAP に記録する。

例:
    python tools/estimate_marker_offset.py logs/coco_20261202_144142.mcap --robot 1
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from coco_link.datalog import read_mcap  # noqa: E402
from coco_link.vision.marker_offset import estimate_marker_offset, spin_windows  # noqa: E402


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mcap", type=Path)
    ap.add_argument("--robot", type=int, default=1)
    ap.add_argument("--delay", type=float, default=0.4, help="指令から動き出すまでの遅れ [s]")
    args = ap.parse_args(argv)

    vis, cmd = [], []
    for topic, t, d in read_mcap(str(args.mcap)):
        if topic == "/vision/world_state":
            for r in d["robots"]:
                if r["id"] == args.robot:
                    vis.append((t - d.get("latency_ms", 0.0) / 1000.0, r["x"], r["y"], r["th"]))
        elif topic == f"/robot/{args.robot}/cmd/cmd_vel":
            cmd.append((t, d["vx"], d["wz"]))
    if not vis or not cmd:
        print("ビジョンまたは cmd_vel のデータがありません", file=sys.stderr)
        return 1
    v, c = np.array(vis), np.array(cmd)
    fits = estimate_marker_offset(v[:, 0], v[:, 1:], spin_windows(c[:, 0], c[:, 1], c[:, 2], args.delay))
    if not fits:
        print("その場旋回の区間が見つかりません（vx≈0, |wz|>0.5 が 0.6 s 以上必要）", file=sys.stderr)
        return 1
    t_base = c[0, 0]
    for f in fits:
        print(f"{f.t0 - t_base:6.2f}-{f.t1 - t_base:6.2f} s  回転 {np.degrees(f.rotation):+6.0f}°  "
              f"d=({f.offset_x:+.3f}, {f.offset_y:+.3f}) m  残差 {f.rms * 1000:.1f} mm")
    dx = float(np.median([f.offset_x for f in fits]))
    dy = float(np.median([f.offset_y for f in fits]))
    spread = max(abs(f.offset_x - dx) + abs(f.offset_y - dy) for f in fits)
    print(f"\n推定値（中央値）: marker_offset_x: {dx:.3f}, marker_offset_y: {dy:.3f}")
    if spread > 0.05:
        print("※ 区間ごとのばらつきが 5 cm を超えています。マーカーのずれだけでなく、キャスターの引っかかりや"
              "左右モータの差で回転中心自体が動いている可能性があります。機構も確認してください。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
