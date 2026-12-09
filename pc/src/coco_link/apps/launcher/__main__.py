"""coco-launcher: 操作GUI・シミュレータ・ビジョンをボタンで起動・停止するランチャー.

例:
    coco-launcher
"""

from __future__ import annotations

import argparse
from pathlib import Path


def parse_args(argv=None):
    ap = argparse.ArgumentParser(prog="coco-launcher", description="COCO-LINK ランチャー")
    ap.add_argument("--quit-after", type=float, help="指定秒数後に終了（テスト用）")
    ap.add_argument("--screenshot", type=Path, help="終了時にウィンドウを PNG 保存（テスト用）")
    return ap.parse_args(argv)


def main(argv=None) -> int:
    args = parse_args(argv)
    from ..common.app import create_app, run_for
    from .main_window import LauncherWindow

    app = create_app("COCO-LINK Launcher")
    win = LauncherWindow()
    win.show()
    shot = (lambda: win.grab().save(str(args.screenshot))) if args.screenshot else None
    code = run_for(app, args.quit_after, shot)
    win.stop_all()
    return code


if __name__ == "__main__":
    raise SystemExit(main())
