# COCO-LINK プロジェクトレビュー（2026-11-29）

対象: `main`（f210ffd）時点のリポジトリ全体（`pc/` 約 6,500 行、`docs/`、`firmware/` は未着手のため仕様書 `docs/firmware_spec.md` を対象）

## 対応状況（2026-11-29 更新）

レビューで挙げた全項目に対応した。テストは 127 件 → **195 件**（`ruff check` / `pytest` 通過、GUI スモークテスト含む）。
「△」は PC 側でできる部分まで実施し、残りがファームウェア（未着手）や実機での確認に依存するもの。

| 項目 | 状態 | 対応内容（主なファイル） |
|---|---|---|
| B1 cmd_wheel 後の急発進 | ✅ | 指令切替・ウォッチドッグで目標と PI を現在の角速度で初期化（`firmware_model.py`, spec §5.3） |
| B2 不正パケットで受信停止 | ✅ | decode で型・NaN・null を検査し `ProtocolError` に統一、受信ループは例外で止まらない（`codec.py`, `udp.py`） |
| B3 FAULT 素通り | ✅ | 故障を毎周期判定、clear_estop の戻り先を FAULT/LOW_BATT/IDLE に、エンコーダ固着 `enc_stall_*` を検出（spec §4, §5.1） |
| B4 押しっぱなし・Esc | ✅ | フォーカス喪失・非アクティブでキー解除、Esc はアプリ全体のショートカット（`main_window.py`） |
| B5 NaN 伝播 | ✅ | 非有限値の指令を破棄、clamp で NaN を 0 に（`firmware_model.py`, spec §7） |
| B6 world_state サイズ超過 | ✅ | `fit_world_state` で丸め → 小さい物体 → 低 conf ロボットの順に削る（`codec.py`） |
| B7 viz の共有 | ✅ | スナップショットにコピーを渡す（`control_core.py`） |
| B8 E-STOP 時の同定 | ✅ | `abort()` を呼び、テレメトリ周期を確認つきで戻す（`sysid/runner.py`） |
| B9 モード例外 | ✅ | そのモードだけ停止、手動操作・E-STOP は継続、GUI に表示 |
| B10 密な隊形 | ✅ | `RobotCommand.us_stop_dist/us_slow_dist`、間隔に合わせて超音波・回避を縮める。8 台の格子（間隔 0.2 m）が 20 s 以内に完成（以前は未完成）。円形で間隔が直径の 2 倍未満だと内側に入ったロボットが出られない幾何的な詰まりは残る（control.md §5 に明記） |
| B11 ループの近道 | ✅ | 先頭から最初の一続きだけ捨てる（`path_follow.py`） |
| B12 スレッド安全性 | ✅ | Sender の seq・カウンタをロック、`WorldModel.snapshot` をロック |
| B13 隊形のはみ出し | ✅ | 外接矩形（回転中は外接円）でフィールド内に中心をずらす |
| B14 チャタリング | ✅ | 到着 3 cm / 解除 5 cm のヒステリシス |
| B15 同定データ | ✅ | ロボット時刻で整列・重複除去、params 応答を待って開始、周期の復帰を確認・再送 |
| B16 複数オペレータ・なりすまし | ✅ | 制御権 `claim`（estop は誰からでも）＋任意の HMAC 認証 `auth` と seq による再送対策（protocol §2.2, §3.1） |
| B17 細かい点 | ✅ | `kanayama_tracking` は物資運搬で使用、`forget_disconnected` を 60 s で実行、`_sensor_cache` のリーク修正、ビジョン遅延の警告、src と robot_id の不一致を破棄 |
| O1 MCAP | ✅ | 専用スレッドで書き込み、スキーマをキャッシュ |
| O2 シム送信 | ✅ | 真値・hello は送信時だけ生成 |
| O3 キャリブレーション | ✅ | 四隅の画像座標を指数移動平均、20 px 超は即追従 |
| O4 色検出 | ✅ | 1/2 縮小画像で検出（精度差 1 cm 未満をテストで確認） |
| O5 オドメトリ外挿 | ✅ | 車輪累積角の差分で積分（`kinematics.integrate_wheel_odometry`） |
| O6 人位置の平滑化 | ✅ | α-β フィルタ（`control/filters.py`） |
| O7 ロック外送信 | ✅ | 指令の計算はロック内、送信はロック外 |
| O8 デコーダ | ✅ | 型ごとのフィールド表をキャッシュ |
| L1 カメラのバッファ | △ | `LatestFrameGrabber`、MJPG/60fps/BUFFERSIZE=1/露出固定（`sources.py`）。実カメラでの効果は未確認 |
| L2 ビジョン同期 | ✅ | world_state 受信で tick（`sync_to_vision`） |
| L3 先読み | ✅ | RTT/2 + 5 ms だけ先を予測 |
| L4 時刻同期 | ✅ | ping/pong の最小 RTT サンプルで時計のずれを推定 |
| L5 E-STOP | ✅ | 3 連送 + 100 ms 再送、未確認ロボットを表示 |
| L6 ジッタの見える化 | ✅ | 周期の平均/p99/最大と処理時間を GUI・MCAP に |
| L7 Wi-Fi 運用 | △ | hello の unicast 化（参照実装・シム）、RSSI 警告表示、spec に省電力オフ・チャネル固定・ダブルバッファを追記。実機の設定はファーム実装時 |
| L8 通信劣化の注入 | ✅ | `sim/netem.py`、`coco-sim --net-latency/--net-jitter/--net-loss` |
| F1 協調物資運搬 | ✅ | `modes/cargo_transport.py`（シミュレータで目的地まで運べることをテスト） |
| F2 経路計画 | ✅ | `control/path_planning.py`（A*）, `modes/goto.py` |
| F3 振付 | ✅ | `modes/choreography.py`, `pc/choreo/demo.yaml`（bpm 対応） |
| F4 通信品質 | ✅ | 操作GUI「通信品質」タブ（`link_panel.py`） |
| F5 遅延計測 | ✅ | `vision/latency.py`, `tools/measure_latency.py`（実機での計測はこれから） |
| F6 ログ再生 | ✅ | `datalog/replay.py`, `tools/replay_mcap.py` |
| F7 テストベクタ | △ | Python 側（生成・照合・`firmware/test_vectors/`、spec §12）は完了。C++ 側のテストランナーはファーム実装時に作る |
| F8 バッテリー管理 | ✅ | `fleet/battery_manager.py`（退避・隊形の組み直し・復帰） |
| F9 人の近くの速度制限 | ✅ | `control/safety.py::person_speed_limit`（全モード、ツールバーで切替） |
| F10 Web リモコン | ✅ | `remote/web.py`、`coco-operator --web 8080`（トークン付き） |
| F11 ID 割当・OTA | △ | ID 重複の検出と MAC 指定の書き込みは完了。OTA は spec §8.1 に仕様化（ファーム実装時に作る） |
| F12 セッションと認証 | ✅ | B16 と同じ |

レビューの過程で見つかった追加の不具合も直した: 同定の推定中にロックを二重に取ってデッドロックする（`experiments.py`）、
認証タグを `mac` という名前にすると `hello` の `mac`（MAC アドレス）と衝突する（`auth` に変更）。

---

## 0. 総評

- 設計の方向性はとても良いです。「実機とシミュレータが同じ UDP プロトコルを話す」「ファームの Python 参照実装（`firmware_model.py`）を正とする」「Qt 非依存レイヤを pytest で検証する」という3本柱があり、レイヤの依存方向もきれいに守られています。`ruff check` は通り、`pytest` は GUI スモークテスト（この環境に `libEGL` が無いので除外）以外の **124 件がすべて通りました**。
- 一方で、**異常系（不正パケット・指令の切り替え・フォーカス喪失・故障状態）** にはまだ穴があります。下の B1〜B4 は実際に再現スクリプトで確かめたもので、どれも実機で「ロボットが勝手に動く」「止まらない」につながり得ます。ファームの C++ 実装を始める前に直しておくのがおすすめです（参照実装のバグはそのまま C++ に移るため）。
- 遅延については、いちばん大きいのは通信そのものよりも **カメラのフレームバッファ** と **制御周期（20 Hz）とビジョン（30 Hz）が同期していないこと** だと見積もっています（§3）。

### 重要度の定義

| 記号 | 意味 |
|---|---|
| 🔴 高 | 安全（暴走・停止しない）に関わる、または1パケットでシステムが止まる |
| 🟠 中 | 条件がそろうと機能が壊れる・誤動作する |
| 🟡 低 | 品質・保守性・まれな条件で起きる問題 |

「再現済」と書いたものは、実際にコードを動かして確かめています。

---

## 1. 潜在的なバグと改善案

### B1 🔴 `cmd_wheel` の後にウォッチドッグがかかると、duty 0.99 で急発進する（再現済）

- **場所**: `pc/src/coco_link/robot/firmware_model.py:296`（`tick()` の `elif self._mode == "wheel"`）、`:253`
- **現象**: `cmd_wheel` を受けている間は車輪目標 `_w_target` と PI の内部状態が更新されず、その前の `cmd_vel` のときの値が残ります。その後に次のどちらかが起きると、**古い目標速度から減速ランプが始まります**。
  - ウォッチドッグで IDLE になる
  - `cmd_vel` が再開する
- **再現**: `cmd_vel(0.3, 0)` を 1 秒 → `cmd_wheel(0, 0)` を 0.5 秒 → 指令を途絶えさせる
  ```
  w_target after wheel(0,0) [14.3, 14.3]
  after watchdog state IDLE duty [0.99, 0.99] target [8.6, 8.6]   ← 停止のはずがほぼ全開
  ```
  システム同定の `coast` 区間（`cmd_wheel(0,0)`）の最中に通信が切れたり、同定を中断したりすると、この状況になります。
- **改善案**: 指令モードが切り替わる瞬間に、目標と制御器を「いまの実速度」で初期化します。仕様書 §5.3 にも1行加えます。
  ```python
  # handle_message 内
  new_mode = "wheel" if isinstance(msg, m.CmdWheel) else "vel"
  if new_mode != self._mode:
      self._w_target = list(self._omega)      # 実速度から滑らかに引き継ぐ
      for c in self._ctrl:
          c.reset()
  self._mode = new_mode
  ```
  ウォッチドッグで止めるときも `_mode == "wheel"` なら同じ初期化をします。テストとして「wheel → watchdog で |duty| が増えない」を `test_robot_model.py` に追加します。

### B2 🔴 不正なパケット 1 個で UDP 受信スレッドが止まる（再現済）

- **場所**: `pc/src/coco_link/net/udp.py:87-88`、`pc/src/coco_link/protocol/codec.py:133,137`
- **現象**: `decode()` の中で `ProtocolError` 以外の例外が出ることがあります。`_loop` はそれを捕まえないので、**受信スレッドが終了します**。以後そのポートでは何も受信できなくなり、テレメトリもビジョンも届かず、操作GUIは全台「切断」と表示します。
  ```
  {"seq":"abc"}  → UNCAUGHT ValueError
  {"type":["x"]} → UNCAUGHT TypeError (unhashable)
  ```
  同じ Wi-Fi にいる別の機器や、書きかけのファームからの壊れた JSON 1 個でこれが起きます。
- **改善案**:
  1. `decode()` で、エンベロープの型（`type` が str か、`seq`/`t_ms` が int か）を検査し、変換をすべて `try` で包んで `ProtocolError` にそろえる
  2. 念のため `_loop` でも `except Exception` で捕まえて `rx_errors` を数える（スレッドは絶対に殺さない）
  3. `_from_jsonable` の `dict[str, float]` は値の型を検査していないので（`{"kp":"x"}` がそのまま通る）、値の型も確認する
  4. 上の 2 パターンを `test_protocol.py` にファジング的に追加する

### B3 🔴 FAULT 状態を `estop` → `clear_estop` で抜けられる。走行中の故障でも FAULT にならない（再現済）

- **場所**: `firmware_model.py:223`（`ClearEStop`）、`:342`、`:356`（`_update_state`）
- **現象**:
  ```
  state FAULT → estop → clear_estop → IDLE → cmd_vel を受け付けて RUNNING
  ```
  エンコーダが壊れたロボットが走れてしまいます。また、故障は BOOT のときしか判定していないので、走行中に I2C が切れても（`faults` に `enc_l` が載っても）RUNNING のまま走り続けます。エンコーダが固着すると速度は 0 と推定されるので、PI 制御が duty を張り付かせて暴走します。
- **改善案**（仕様書 §4 の状態遷移図と表も同時に直す）:
  - `clear_estop` から戻る先を「故障があれば FAULT、低電圧なら LOW_BATT、それ以外は IDLE」にする
  - `_update_state` で毎周期 `faults` を確認し、必須デバイスが故障したら即 FAULT にしてモータを 0 にする
  - ファーム側でも、エンコーダの値が duty を出しているのに一定時間変化しなければ `enc_stall` という故障にする（spec に追加）

### B4 🔴 手動操作でキーを押したままフォーカスが外れると走り続ける。Esc はフォーカスがないと効かない

- **場所**: `pc/src/coco_link/apps/operator/main_window.py:139`（`_KeyFilter`）、`teleop_panel.py:156`
- **現象**: キーの状態は `KeyPress`/`KeyRelease` だけで管理しています。W を押したまま Alt+Tab したり、ダイアログが開いたりすると `KeyRelease` が届かず、`self.keys` に W が残ります。`_drive()` は 50 ms ごとに `set_manual` を送り続けるので、`MANUAL_TIMEOUT_S` も効かず **ロボットが前進し続けます**。
  また、`Esc`（全台 E-STOP）はフィールドビューか一覧にフォーカスがあるときしか効きません。モードパネルの入力欄を触った直後などは効かないので、非常停止としては不十分です。
- **改善案**:
  - `QEvent.WindowDeactivate` / `FocusOut` / `QGuiApplication.applicationStateChanged` で `teleop.keys.clear()` を呼び、同時に停止指令を送る
  - E-STOP は `QShortcut(QKeySequence(Qt.Key_Escape), win, context=Qt.ApplicationShortcut)` にして、どこにフォーカスがあっても効くようにする。スペースキーにも割り当てると操作者が迷いません
  - 物理的な非常停止（USB のフットスイッチや大きな E-STOP ボタンを HID キーとして使う）を本番では推奨します

### B5 🟠 NaN / Inf が参照ファームの中で伝播し、二度と回復しない（再現済）

- **場所**: `firmware_model.py:83`（`clamp`）、`codec.py`（`decode`）
- **現象**: Python の `json.loads` は `NaN` / `Infinity` を受け付けます。また `clamp(nan, lo, hi)` は nan をそのまま返します。`cmd_vel(vx=NaN)` を 1 回受けると `_w_target` が nan になり、その後 `cmd_vel(0,0)` を送っても `applied` は `(nan, nan)` のままです。実機の PWM に NaN が入ると、どう動くかは実装次第になります。
- **改善案**: `decode` で `json.loads(..., parse_constant=_reject)` を使って非有限値を `ProtocolError` にする。ファーム側（spec §7）にも「`isfinite` でない数値を含む指令は捨てる」と明記する。`clamp` は `if not math.isfinite(x): return 0.0` を入れて防御する。

### B6 🟠 `world_state` が 1400 byte を超えると、フレームが丸ごと黙って捨てられる（再現済）

- **場所**: `codec.py:68`、`vision/publisher.py`、`sim/vision_emulator.py`
- **現象**: protocol.md §5.3 には「1400 byte を超えそうなら conf の低い順・面積の小さい順に要素を削る」と書いてありますが、**実装されていません**。`encode` が `ProtocolError` を出し、`UdpEndpoint.send` は `log.debug` を出して `False` を返すだけです。試算すると次のとおりで、**ロボット 15 台程度で（物体も多いと 12 台前後で）ビジョンが完全に途絶えます**（ログも debug レベルなので気づけません）。

  | ロボット数（+ 物体 13 個） | サイズ |
  |---|---|
  | 10 台 | 1184 B |
  | 15 台 | 1469 B ✗ |

- **改善案**: 送信前に、仕様どおり間引く関数 `fit_world_state(ws, limit=1400)` を `protocol/` に置き、vision と sim の両方から使う。あわせて次も行う。
  - 座標を mm 単位の整数にする、または小数 3 桁に丸める（4 桁から 3 桁にするだけで約 15 % 減ります）
  - 送信に失敗したら `log.warning` を出して、GUI に件数を表示する

### B7 🟠 `Visualization` を GUI スレッドと制御スレッドで共有しており、データ競合がある

- **場所**: `fleet/control_core.py:206`（`viz=mode.viz`）、`modes/formation.py:82`、`modes/follow_person.py:74-75`
- **現象**: `CoreSnapshot.viz` はモードが持っている `self.viz` そのもの（参照）です。モードは `step()` の中で `viz.targets.clear()` してから詰め直します。GUI（30 Hz の描画）は同じ dict をループで回しているので、タイミングによっては `RuntimeError: dictionary changed size during iteration` が出たり、目標が一瞬消えたりします。
- **改善案**: スナップショットを作るときに `copy.deepcopy(mode.viz)`（または `Visualization(dict(viz.targets), {k: list(v) ...}, list(viz.points))`）でコピーする。`World` も含めて「スナップショットは不変」というルールを `base.py` の docstring に書いておく。

### B8 🟠 システム同定中に E-STOP すると、同定が中途半端な状態で残る

- **場所**: `control_core.py:157`
- **現象**: `estop_all()` は `override.active = False` にするだけなので、`SysIdRunner.abort()` が呼ばれません。その結果、次のことが起きます。
  - ① ロボットの `telemetry_hz` が 100 Hz のまま戻らない
  - ② `current` や `phase` が残り、GUI の表示が「実行中の試験あり」のまま
  - ③ 次に `start()` すると古い `recording` と混ざるおそれがある
- **改善案**: `Controller` プロトコルに `abort(reason)` を追加し、E-STOP や通信断のときは `override.abort("E-STOP")` を呼ぶ。テレメトリ周期を戻す `set_param` は、届いたことを `params` 応答で確認し、届いていなければ再送する（通信断の直後は届かないため）。

### B9 🟠 モードの `step()` で例外が出ると、手動操作を含む全台への指令が止まり、ログが毎秒 20 行流れ続ける

- **場所**: `control_core.py:193`、`_loop` の `except Exception`
- **現象**: 例外が出ると tick 全体がスキップされます。ロボットはウォッチドッグで止まるので安全側ですが、**手動操作で退避させることもできなくなり**、ログには同じ traceback が 20 Hz で出続けます。
- **改善案**: `mode.step` だけを try で包み、例外が出たらモードを停止し、`_emit("mode_error", ...)` で GUI に赤く表示する。手動操作・E-STOP・同定の処理は続ける。

### B10 🟠 密な隊形では、超音波セーフティが隣のロボットに反応して収束が遅れる・止まる

- **場所**: `control/safety.py:11`（`stop_dist=0.08, slow_dist=0.30`）、`modes/formation.py`
- **現象**: 既定の `spacing=0.25 m` では、隣のロボットとの表面間距離は約 0.13 m です。スロットへ向かう途中で隣の機体が前方 ±15° に入ると速度がほぼ 0 まで絞られ、`avoid_robots` と合わせて二重に減速します。シミュレータでも、円形 6 台以上で到着が遅くなる傾向が出るはずです（定量評価はまだしていません）。
- **改善案**:
  - `RobotCommand` に安全距離を上書きするフィールド（例: `safety_stop_dist`）を持たせ、モードごとに設定できるようにする
  - ビジョンで位置が分かっている他ロボットは `avoid_robots` に任せ、超音波は「ビジョンに映っていない物（人の足・壁）」への最後の砦として、停止距離だけを効かせる
  - `tests/helpers.py::run_closed_loop` で「超音波あり・8 台・spacing 0.2」の収束テストを追加する

### B11 🟡 `Trail.prune_before` が「最後に半径内に入った点」を使うので、ループ状の経路を近道する

- **場所**: `control/path_follow.py:22`
- **現象**: 人が円を描くように歩いて、軌跡がロボットの近くに戻ってきた場合、**最も新しい一致点** までを捨てるので、ループ1周分を飛ばして近道します（人がよけた障害物の上を通る）。
- **改善案**: 先頭から順に探し、「半径内の点が続いている範囲の最後」で止める。ループ全体を探さず、先頭から一定数の点（例: 先頭 0.3 m 分）だけを見るようにすれば、計算量も O(N) から O(1) 程度に減ります。

### B12 🟡 スレッド安全性の細かい穴

- `Sender._seq`（`codec.py:149`）と `UdpEndpoint.tx_count` は、制御スレッドと GUI スレッド（LED・パラメータ・ping）から同時に更新されます。seq の重複や飛びが起きるので、パケットロス評価の数字がずれます → `threading.Lock` を使う。
- `WorldModel.snapshot()` は制御スレッドに加えて、`start_mode`/`stop_mode` 経由で GUI スレッドからも呼ばれます。`_last_vision_pose` と `_params` の更新はロックで保護されていません → `snapshot()` 全体を `self.lock` で保護するか、GUI 側では `core.snapshot.world` を使う。

### B13 🟡 フォーメーションの目標がフィールドの外に出る

- **場所**: `modes/formation.py:32`（`center_x/y` は 0〜10 m）
- **現象**: 中心を端の近くでクリックしたり、ハート形の大きい隊形にしたりすると、スロットが壁の外に出ます。ロボットは壁に押し付けられたまま「到着しない」状態になります。
- **改善案**: スロット群の外接矩形がフィールドに収まるように中心をクランプする。収まらない場合は `status` で警告する。

### B14 🟡 到着判定と LED のチャタリング

- **場所**: `go_to_pose()`（`pos_tol=0.03`）、フォーメーションの LED
- **現象**: 到着判定の境界付近で `ok` が毎周期反転すると、「その場旋回」と「前進」が切り替わり続けます。LED も「白点滅」と「色」を往復するので、`SetLed` が 20 Hz で送られます。
- **改善案**: 到着判定にヒステリシスを入れる（判定は 0.03 m、解除は 0.05 m）。LED は状態が 0.3 s 以上続いたときだけ切り替える。

### B15 🟡 システム同定のデータの細かい問題

- テレメトリは「届いた順」に追加しています（`sysid/runner.py::_on_robot_msg`）。UDP なので順序が逆転したり重複したりすることがあります → 解析前に `t_robot` でソートし、重複を除く（`seq` を記録しておく）。
- 元の `telemetry_hz` を `proxy.params` から読んでいますが、`get_params` の応答が届く前は空なので、常に 50 に戻ります → 応答を待ってから試験を始める。

### B16 🟡 複数のオペレータ・なりすましに無防備

- ロボットは「最後にメッセージをくれた送信元」に telemetry を送ります。そのため、**別の PC で `coco-operator` を起動するとテレメトリを横取りされ、2 台の PC が同時に指令を出す** 状態になります。避難所や施設の Wi-Fi では、第三者が `estop`/`cmd_vel` を送ることもできます。
- **改善案**:
  - 運用面: 専用の AP（WPA2）を立て、ステルス SSID にし、クライアント間通信を許可する設定にする
  - プロトコル面（v2 の候補）: オペレータの「セッション ID」を `hello` 応答で確立し、ロボットは確立済みのセッション以外の走行指令を無視する。必要なら共有鍵による HMAC（数十バイト）を付ける。いずれも `change-protocol` スキルの手順で行う

### B17 🟡 細かい点

- `kanayama_tracking()` と `FleetManager.forget_disconnected()` はどこからも呼ばれていません。切断されたロボットは一覧に残り続けます → 使うか、削除する。
- `SimEngine.remove_robot` で `_sensor_cache` が消えません（小さなリーク）。
- 姿勢を保持する時間 `odom_timeout_s=0.5` より `latency_ms` が大きいと、全台が「姿勢不明」になって何も動きません。カメラのバッファ遅延（§3 L1）があると現実に起こり得ます → 起動時に遅延を計測して警告する。
- Telemetry に `robot_id` がないと `rid=0` として扱われ、存在しないロボット #0 が生成されます → `src` の ID と一致しなければ捨てる。

---

## 2. 最適化できる箇所

現状の台数（〜10 台）では CPU がボトルネックになっている箇所はありません。ここでは **GIL を持ったまま制御スレッドの時間を食う処理** と **精度に効く処理** を優先して挙げます。

| # | 場所 | 現状 | 改善案 | 効果 |
|---|---|---|---|---|
| O1 | `datalog/mcap_logger.py:131` | 記録中は **受信 1 件ごとに `json_schema(cls)` を生成**（毎回 `get_type_hints` を呼ぶ）。さらに、受信スレッドと制御スレッドの中で同期的にファイルへ書き込んでいる | スキーマは `functools.cache` でキャッシュする。書き込みは `queue.Queue` と専用の書き込みスレッドに分ける | 記録中の制御周期の揺らぎ（ジッタ）とディスク I/O のブロックを除く |
| O2 | `sim/virtual_robot_node.py:60` | 200 Hz の物理ステップごとに、全台分の `truth_dict()` と `hello()` を生成している（送るのは 1 Hz） | 送信するタイミングでだけ生成する | シミュレータの CPU 使用率を下げ、台数を増やしやすくする |
| O3 | `vision/pipeline.py:51` | 四隅マーカーが見えると **毎フレーム** ホモグラフィを計算し直す。マーカー検出の揺れがそのまま全ロボットの座標の揺れになる | 「キャリブレーション確定」ボタンで固定し、自動モードでも指数移動平均をとるか、ずれが閾値を超えたときだけ更新する | 位置ノイズの低減（精度）と処理の削減 |
| O4 | `vision/pipeline.py` 色検出 | フル解像度で HSV 変換とモルフォロジーを 3 色分行っている | 色検出は 1/2 に縮小した画像で行う（重心と面積はスケールを戻せばよい）。ArUco はフル解像度のまま | 色検出の処理時間を約 1/4 にし、ビジョン遅延を短縮 |
| O5 | `fleet/world_model.py:159` | 遅延補償と欠測中の推測航法で「最新の (vx, wz) が一定」と仮定して、最大 0.5 s 外挿している | テレメトリの車輪累積角 `left_rad/right_rad` の **差分** で、観測時刻から現在までのオドメトリを積分する（加減速中も正確） | 旋回中や加減速中の外挿誤差を数 cm から 1 cm 以下へ |
| O6 | `modes/follow_person.py` | 人の位置（色の重心）を生のまま Trail に入れている | α-β フィルタか 1D カルマンで平滑化してから入れる。速度推定も得られるので、注視点を先読みできる | 隊列のふらつき低減。止まっている人の前でじわじわ近づく現象の予防 |
| O7 | `fleet/control_core.py` `tick()` | `self.lock` を持ったまま全台へ送信している | 指令の計算はロックの中、`_send` はロックの外で行う | GUI 操作（`set_manual` など）との待ち合わせを減らす |
| O8 | `protocol/codec.py` | `_from_jsonable` が毎回リフレクションで型を辿る | 型ごとのデコーダ関数を初回に作ってキャッシュする（必要になってからでよい） | 30 台・100 Hz 規模にするときの備え |

---

## 3. 通信などによる遅延の解消

### 3.1 現状のレイテンシバジェット（「ロボットが動く → 操作GUIの指令に反映され、ロボットが反応する」の推定値）

| 区間 | 推定 | 根拠 |
|---|---|---|
| 露光 + カメラ内部 + **OpenCV のバッファ** | 33〜130 ms | `cv2.VideoCapture` は既定で数フレーム分バッファする。処理が fps に追いつかないと、古いフレームを読み続ける |
| ビジョン処理 | 10〜30 ms | ArUco + 3色の HSV 処理（720p） |
| world_state 送信（ローカル） | < 1 ms | |
| **制御周期の待ち（20 Hz）** | 平均 25 ms / 最大 50 ms | ビジョン（30 Hz）と同期していないのでビートが生じる |
| Wi-Fi で cmd_vel をロボットへ | 2〜20 ms（省電力時は 100 ms 超） | spec で `WiFi.setSleep(false)` を指定済み（良い） |
| ファームの制御周期 + 加速度制限 | 5〜10 ms | |
| **合計** | **約 80〜240 ms** | |

`WorldModel` は「ビジョン遅延 `latency_ms` + 受信からの経過時間」を外挿で補償していますが、`latency_ms` に **カメラのバッファ遅延は含まれていません**（`CameraSource.read()` が返った時刻を撮像時刻としているため）。そのうえ、**指令がロボットに届くまでの時間** も補償していません。

### 3.2 改善案（効果の大きい順）

**L1. カメラのバッファ遅延をなくす（効果: 大、作業量: 小）** — `vision/sources.py:17`
```python
self.cap = cv2.VideoCapture(index, cv2.CAP_DSHOW if sys.platform == "win32" else cv2.CAP_ANY)
self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))   # USB 帯域を確保し 60fps を狙う
self.cap.set(cv2.CAP_PROP_FPS, 60)
self.cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, ...)   # 露出を固定（短く）してモーションブラーと自動露出の揺れを防ぐ
```
バックエンドによっては `BUFFERSIZE` が効きません。その場合は **専用の取り込みスレッドで常に `grab()` し、処理側は最新の1枚だけを `retrieve()`** する方式にします。`camera_latency_ms=50` という固定値は、後述の遅延計測ツール（F5）で実測した値に置き換えます。

**L2. 制御周期をビジョンに同期させる（効果: 中〜大、作業量: 小）** — `control_core.py:98`
- `world_state` を受信したら制御スレッドを起こす（`threading.Event`）。タイムアウト（例 60 ms）を付けておけば、ビジョンが止まっても周期送信は続けられる。
- これで平均 25 ms の待ちとビートによるジッタがなくなります。`control_hz` を 30 Hz 相当に上げても、ネットワーク負荷は 1 台あたり約 2 kB/s にしかなりません。

**L3. 指令の伝送遅延も先読みで補償する（効果: 中、作業量: 小）** — `world_model.py`
- 外挿の終点を「現在」ではなく「現在 + 指令がロボットに届いて効くまでの時間（`rtt_ms/2` + 制御周期の半分）」にする。`RobotProxy.rtt_ms` はすでに計測済みなので、それを使えます（スミス予測器の簡易版）。

**L4. PC とロボットの時刻を同期する（効果: 中、作業量: 中）**
- 現状はロボットの `t_ms` と PC の時計の対応が分からないため、テレメトリの値が「いつの値か」を PC 時刻で表せません。
- `ping`/`pong` に `t_ms` が入っているので、NTP 方式で `offset = t_robot − (t_send + t_recv)/2` を推定し、RTT が最小のサンプルを採用します。これをもとに、テレメトリ（車輪速度）とビジョンを **同じ時間軸で融合** できます。プロトコルの変更は不要です（`pong` の `t_ms` は既にあるため）。

**L5. E-STOP を確実かつ即時に届ける（効果: 安全面で大、作業量: 小）**
- 現状は最初の 1 パケットが失われると、次の再送まで最大 500 ms かかります → 押した瞬間に 3 連送（間隔 5 ms）し、その後も 100 ms 周期で再送する。
- テレメトリの `state == ESTOP` を受け取ったロボットは「確認済み」とし、GUI に **台ごとの E-STOP 確認状態** を表示する。

**L6. 制御スレッドの揺らぎ（ジッタ）を見える化する（効果: 中、作業量: 小）**
- `loop_hz = 1/dt` しか表示していません。tick の所要時間と周期誤差の最大値・p99 を `CoreSnapshot` に入れ、ステータスバーと MCAP に出します。
- GIL を取り合う相手（描画・MCAP・ビジョン受信）の影響が大きいと分かったら、O1・O7 を行い、それでも足りなければ ControlCore を別プロセスにします（UDP 境界はすでにあるので分離しやすい構造です）。

**L7. Wi-Fi 側の運用（firmware_spec に追記する推奨事項）**
- 専用の AP を使い、2.4 GHz のチャネルを固定して周囲の空いているチャネルを選ぶ。AP の「マルチキャスト/ブロードキャスト強化」「クライアント分離」は無効にする。
- `hello` は operator が確定した後は **unicast** に切り替える。ブロードキャストは最低レートで送られ、再送もありません。また、Windows の PC で NIC が複数あると、意図しないインタフェースから出ることがあります。
- `esp_wifi_set_ps(WIFI_PS_NONE)`、送信電力は最大にし、受信 RSSI が −70 dBm を下回ったら GUI で警告する（`rssi` はテレメトリに既にある）。
- UDP の受信処理（`comm_rx_task`）から `ctrl_task` へは、最新値だけを保持するダブルバッファで渡す（キューに溜めない）。古い指令を処理しても遅延が増えるだけです。

**L8. シミュレータにネットワーク劣化を注入する（検証基盤）**
- `VirtualRobotNode` と `VisionEmulator` の送受信に、遅延・ジッタ・ロス率・順序入れ替えを設定できるフィルタを入れます（`NetworkConfig` か scenario YAML で指定）。
- これで上の L1〜L5 の効果や、B1・B15 のような異常系を **pytest で再現可能に** できます。実機で調べる前に「何 ms の遅延まで隊形が崩れないか」を数値で示せるので、口頭試問の材料にもなります。

---

## 4. 新機能の提案

| # | 機能 | 内容 | 価値 | 規模 |
|---|---|---|---|---|
| F1 | **協調物資運搬モード** | 物資（青）の周りにロボットを配置し（既存の隊形と割り当てを流用）、隊形を保ったまま目的地まで押していく。押す相手は `Cargo` の位置から推定する | プロジェクトの目的「物資運搬」の中核。シミュレータには cargo が押される物理がすでにある | 中 |
| F2 | **障害物回避の経路計画** | ビジョンの障害物（赤）と人から占有格子を作り、A* や Theta* で経路を計画して、既存の Pure Pursuit で追従する。フォーメーション移動にも使う | 「クリックした場所へ障害物を避けて行く」デモができる。避難所の現場に即している | 中 |
| F3 | **振付（タイムライン）モード** | YAML か GUI で「t=0 s 円 → t=8 s ハート → t=12 s 回転…」というキーフレームと LED・ブザーを記述し、BPM に同期して再生する | 「人を楽しませる」パフォーマンスの本命。班員が振付を作れるのでチームで分担しやすい | 中 |
| F4 | **通信品質ダッシュボード** | 台ごとの seq 欠落率、RTT の p50/p99、テレメトリ受信レート、RSSI の時系列グラフ。`rx_count` と `seq` は既にある | 実機導入時のトラブルシュートが速くなる。遅延改善（§3）の効果を可視化できる | 小 |
| F5 | **end-to-end 遅延の計測ツール** | ロボットの LED を指令で点灯させ、カメラ画像で輝度変化を検出するまでの時間を自動で測る（ビジョン側に「LED 検出」デバッグモードを追加） | `camera_latency_ms` を実測値にできる。改善前後を数値で比べられる | 小 |
| F6 | **MCAP ログ再生** | 記録したログの `world_state` とテレメトリを `WorldModel.inject()` に流し、モードをオフラインで再実行する（`inject` は既にある） | 実機で起きた不具合を PC 上で再現・デバッグできる | 小〜中 |
| F7 | **ファーム用ゴールデンテストベクタ** | `firmware_model.py` に「入力列（指令・センサ値）→ 期待される duty・状態」を JSON で書き出す機能を付け、C++ 側でも PlatformIO の `pio test`（native 環境）で同じベクタを流して比較する | 「参照実装と同じ挙動」を **機械的に保証** できる。ファーム着手前に用意しておく価値が高い | 中 |
| F8 | **バッテリー管理・自動交代** | `batt_v` の推定残量が少なくなったロボットを充電位置へ戻し、隊形を残りの台数で組み直す（割り当ては再計算するだけ） | 長時間のデモや運用での安心感 | 小〜中 |
| F9 | **人の近くでの速度制限ゾーン** | 人（緑）の半径 0.5 m 以内では最大速度を自動で下げる安全フィルタを `control/safety.py` に追加し、全モードに適用する | 介護施設・避難所の高齢者や子どもへの配慮。説明責任の観点でも重要 | 小 |
| F10 | **タブレット / Web リモコン** | スタッフがスマホから「整列」「ついてきて」「止まれ」だけを押せる簡易 UI（ControlCore の API を小さな HTTP/WebSocket で公開する） | 専門知識のない現場スタッフが使える | 中 |
| F11 | **ロボットの自動 ID 設定と OTA 更新** | `hello` の MAC から未設定のロボットを検出し、GUI から `robot_id` を割り当てる。ArduinoOTA でファームを一括更新する | 台数が増えたときの運用負担を減らす | 中 |
| F12 | **プロトコル v2: セッションと認証** | B16 の対策。`claim`/`release` メッセージでオペレータを排他にし、必要なら HMAC を付ける | 公共の場で動かすための最低限のセキュリティ | 中 |

---

## 5. 推奨する対応順（ロードマップ）

1. **ファーム着手前にすぐ直す（1〜2日）**: B1, B2, B3, B4, B5。修正には参照実装・仕様書・テストをセットで含める。CLAUDE.md のルールにより `docs/study/`（特に `03_robot_model.md` の状態機械と `08_qa.md`）も同じ PR で更新する。
2. **実機導入の前に直す**: B6, B7, B8, B9, L1, L2, L5, F4, F7
3. **精度・体験の向上**: O3, O5, O6, L3, L4, B10, F5, L8
4. **機能拡張**: F1 → F3 → F2 → F9、そして運用系の F6, F8, F10〜F12

---

### 付録: 再現に使った確認コード（要旨）

```python
# B1: cmd_wheel 後のウォッチドッグで急発進
fw = FirmwareModel(1); s = SensorInputs(batt_adc_v=2.4); fw.tick(0.01, s)
for _ in range(100): fw.handle_message(m.CmdVel(0.3, 0)); fw.tick(0.01, s)
for _ in range(50):  fw.handle_message(m.CmdWheel(0, 0)); fw.tick(0.01, s)
for _ in range(40):  fw.tick(0.01, s)
print(fw.state, fw.applied)          # IDLE (0.99, 0.99)

# B2: 受信スレッドを止める入力
decode(b'{"v":1,"type":"ping","src":"op","seq":"abc","t_ms":0}')   # ValueError（ProtocolError ではない）

# B3: FAULT から抜けられる
fw.tick(0.01, SensorInputs(faults=["enc_l"]))   # FAULT
fw.handle_message(m.EStop()); fw.handle_message(m.ClearEStop())     # → IDLE、cmd_vel で RUNNING

# B6: world_state のサイズ
# ロボット 10 台 + 物体 13 個 = 1184 B、15 台 = 1469 B → ProtocolError で送信されない
```
