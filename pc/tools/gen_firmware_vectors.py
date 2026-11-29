"""ファームウェア用のゴールデンテストベクタを作り直す (docs/firmware_spec.md §12).

    python tools/gen_firmware_vectors.py      → ../firmware/test_vectors/firmware_model_v1.json

robot/firmware_model.py（ESP32 の参照実装）を変えたら実行してコミットする。
pytest（tests/test_golden.py）が、コミット済みのベクタと参照実装の出力が一致することを確かめている。
"""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from coco_link.robot.golden import write  # noqa: E402

if __name__ == "__main__":
    print(f"書き出しました: {write()}")
