# COCO-LINK アーキテクチャ

## 0. リポジトリ構成

PC ソフトとロボットのファームウェアを 1 つのリポジトリで管理する（モノレポ）。両者をつなぐ通信仕様は `docs/` に置き、どちらからも参照する。

```
COCO-LINK/
├── pc/         PC 側ソフト（Python）: 操作GUI・シミュレータ・ビジョンと共通ライブラリ coco_link
│   ├── pyproject.toml, src/coco_link/, tests/, tools/, config/, scenarios/
│   └── CLAUDE.md   PC 側の開発ガイド
├── firmware/   ESP32 ファームウェア（PlatformIO / Arduino。XIAO ESP32-C3 向けに実装済み）
│   └── CLAUDE.md   ファーム側の開発ガイド
├── docs/       共通の設計文書（★protocol.md と firmware_spec.md が PC ⇄ ファームの契約）
├── .github/    CI
├── .claude/    Claude Code のスキル
└── CLAUDE.md   リポジトリ全体のガイド
```

PC 側のコマンド（`pip install -e`, `pytest`, `coco-*`）は `pc/` ディレクトリで実行する。

## 1. システム全体像

COCO-LINK は **3つの独立したPCプロセス** と **N台の同一構成ロボット** から成る。プロセス間・ロボット間はすべて UDP + JSON（[protocol.md](protocol.md)）でつながる。ROS は使わない。

```mermaid
flowchart LR
    subgraph Field[現場 / 実機]
        R1[ESP32 Robot #1]
        R2[ESP32 Robot #2]
        CAM[天井カメラ]
    end
    subgraph PC
        VIS[ビジョン<br/>coco-vision]
        OP[操作GUI = 上位制御<br/>coco-operator]
        SIM[シミュレータ<br/>coco-sim]
    end
    CAM --> VIS
    VIS -- world_state :50001 --> OP
    R1 -- hello/telemetry :50000 --> OP
    R2 -- hello/telemetry :50000 --> OP
    OP -- cmd_vel 他 :50100 --> R1
    OP -- cmd_vel 他 :50100 --> R2
    SIM -. 仮想ロボット×N: 実機と同じメッセージ .-> OP
    SIM -. world_state: ビジョンと同じメッセージ .-> OP
```

**設計の核心**: シミュレータは「仮想 ESP32 を N 個」と「仮想ビジョン」を同時に演じる。操作GUIから見ると、実機環境とシミュレータ環境は **ポート番号以外区別がつかない**。したがって、

- 上位制御（モード・同定・ログ）はシミュレータで開発・テストし、そのまま実機で動く
- シミュレータ内の仮想ロボット（`robot/firmware_model.py`）は ESP32 ファームウェアの **参照実装** でもある。ファーム担当者は同じ状態機械・制御則を C++ で書けばよい

## 2. レイヤ構成（`pc/src/coco_link/`）

```
apps/         GUI (PySide6)。ロジックは持たず、下のレイヤを呼ぶだけ
  operator/ simulator/ vision/
─────────────────────────────── ここより下は Qt 非依存（pytest でテスト可能）
modes/        上位制御モード（プラグイン）: idle, manual, formation, follow_person, ...
sysid/        システム同定: 試験シーケンス・推定器・実行ランナ
control/      制御則: 姿勢追従, 経路追従, 全モード共通ナビゲーション(占有格子+A*), 隊形生成と割当, 安全(衝突回避)
fleet/        ロボット群の管理: 発見・状態・指令送信, ワールドモデル, ControlCore
sim/          物理シミュレーション, センサモデル, 仮想ロボットノード, ビジョンエミュレータ
vision/       ArUco 追跡, 色領域検出, 床面キャリブレーション, 送信
robot/        ロボットの物理パラメータ, 差動2輪運動学, ファームウェア参照モデル
datalog/      MCAP ロガー
net/          UDP エンドポイント（受信スレッド）
protocol/     メッセージ定義 (dataclass) とエンコード
common/       幾何 (Pose2D), 設定ファイル読込, 時刻
```

依存は **上から下への一方向のみ**。`apps` 以外は Qt を import しない。

## 3. 操作GUI（上位制御）の内部

```mermaid
flowchart TB
    UDP1[UdpEndpoint :50000] --> FM[FleetManager<br/>RobotProxy × N]
    UDP2[UdpEndpoint :50001] --> WM[WorldModel]
    FM --> WM
    WM --> CC[ControlCore<br/>専用スレッド 50 Hz＋観測時に即時]
    CC -->|step| MODE[現在の Mode]
    CC -->|step| SYSID[SysIdRunner]
    CC -->|Command| ARB[指令調停<br/>E-STOP > Manual > SysID > Mode]
    ARB --> FM
    CC --> LOG[McapLogger]
    CC -->|snapshot| GUI[Qt GUI 30 Hz 描画]
```

- **ControlCore** は Qt から独立したスレッドで回る。タイマー（既定 50 Hz, `control_hz`）に加えて、
  `world_state` の受信と手動操作の変化でも次のタイマーを待たずに即座に回る（上限 `control_max_hz` = 100 Hz）。
  新しい観測から指令送信までの待ちを無くすため（[control.md §遅延](control.md#10-遅延の内訳と対策)）。各周期で
  1. `WorldModel.snapshot()` で最新のビジョン情報＋テレメトリを取得
  2. 有効なコントローラ（Mode / SysIdRunner / Manual）の `step()` を呼んで各ロボットの `Command` を得る
  3. 優先順位で調停し、`FleetManager` 経由で送信
  4. 有効ならすべての入出力を MCAP に記録
- GUI はスナップショットを読むだけで、制御周期に影響しない（GUI が固まってもロボットは安全側に動く）。

### 3.1 モード（プラグイン）

`modes/base.py` の `Mode` を継承し `@register_mode` を付けたクラスを `modes/` に置くだけで GUI のモード一覧に出る。パラメータは `dataclass` で宣言し、GUI が自動でフォームを生成する。詳細は [adding_a_mode.md](adding_a_mode.md)。

## 4. シミュレータの内部

```
SimEngine (固定 200 Hz, Qt 非依存)
 ├─ SimRobot × N : 真の物理パラメータ (個体差) + 差動2輪の剛体運動
 │    └─ FirmwareModel : ESP32 と同じ状態機械・車輪PI・ウォッチドッグ
 ├─ Person / Obstacle / Cargo
 └─ Sensors : 超音波レイキャスト, IMU, AS5600 量子化, 電池放電
VirtualRobotNode × N : UDP 127.0.0.1:(50100+id) で FirmwareModel を公開
VisionEmulator       : 真値にノイズ・遅延を加えて world_state を送信
```

GUI 上でロボットをドラッグすると、その間は運動学が上書きされる（＝人が持ち上げて動かす外乱）。

## 5. ビジョンの内部

```
Camera/VideoFile → ArUco検出 → 床面ホモグラフィ(四隅マーカー ID40–43) → ロボット (x, y, θ)
                 → HSV 色領域 (緑:人 / 赤:障害物 / 青:物資) → 重心を床面へ射影
                 → world_state を operator:50001 へ
```

## 6. スレッドとタイミング

| プロセス | スレッド | 周期 |
|---|---|---|
| operator | Qt メイン（描画） | 30 Hz |
| | ControlCore | 50 Hz＋world_state 受信・手動操作で即時（上限 100 Hz） |
| | UDP 受信 ×2 | イベント駆動 |
| simulator | Qt メイン（描画） | 30–60 Hz |
| | SimEngine | 200 Hz 物理 / 50 Hz テレメトリ / 30 Hz ビジョン |
| vision | Qt メイン | カメラフレームレート |

## 7. 設定ファイル

| ファイル | 内容 |
|---|---|
| `pc/config/network.yaml` | ポート、ホスト |
| `pc/config/field.yaml` | フィールド寸法、四隅マーカーID、色閾値 |
| `pc/config/robots/default.yaml` | ロボット物理パラメータの公称値 |
| `pc/config/robots/robot_XX.yaml` | 個体ごとのシステム同定結果（あれば default を上書き） |
| `pc/scenarios/*.yaml` | シミュレータの初期配置 |
