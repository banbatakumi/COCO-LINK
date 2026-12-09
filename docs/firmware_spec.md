# COCO-LINK ロボット ファームウェア仕様書（ESP32）

| 項目 | 内容 |
|---|---|
| 対象 | COCO-LINK 移動ロボット（全台同一構成） |
| 版 | v1.0（プロトコル v1 対応） |
| 参照実装 | `pc/src/coco_link/robot/firmware_model.py`（シミュレータで動く Python 版。状態機械・制御則は本書と同一） |
| 通信仕様 | [protocol.md](protocol.md) |

本書は ESP32 ファームウェアを実装する人が **これだけ読めば作れる** ことを目標に書かれている。未定事項は **【TBD】** と記す。

---

## 1. ハードウェア構成

### 1.1 構成要素

| 機能 | 部品（候補） | インタフェース | 備考 |
|---|---|---|---|
| マイコン | Seeed Studio XIAO ESP32-C3 | – | Wi-Fi 2.4 GHz |
| 駆動 | DC ギヤードモータ ×2（N20 等）【TBD】 | – | 2輪 + キャスタ |
| モータドライバ | 2入力Hブリッジ（型番未確定） | IN1/IN2 ×2 | PWMは片側ずつ出力。STBY/EN端子がある場合は有効状態に固定する |
| エンコーダ | AS5600 ×2（磁気式 12bit 絶対角） | アナログ OUT ×2 | アナログ出力を D1/D2 で読む。観測した電圧範囲（未学習時は10〜90%電源レンジ）を角度へ換算 |
| IMU | MPU6050 | I2C (0x68) | 3軸加速度 + 3軸ジャイロ |
| 距離センサ | 超音波 ×2（前・後）HC-SR04 / HC-SR04P / RCWL-1601 | GPIO (Trig/Echo) | HC-SR04 は 5V 品。Echo を 3.3 V に分圧すること |
| LED | 未接続 | – | この配線では未実装 |
| ブザー | 圧電ブザー（パッシブ） | PWM (LEDC) | |
| 電源 | 単3 or 単4 NiMH ×4（公称 4.8 V）【TBD】 | – | 3.3 V は LDO（低ドロップ品）で生成 |
| 電圧監視 | 未接続 | – | `batt_v=0.0` は未計測を表す。未搭載は故障として通知せず、LOW_BATT 遷移・電圧補償を行わない |

### 1.2 ハードウェア上の注意（設計レビュー観点）

1. AS5600 は本実装では I2C ではなくアナログ OUT で読む。センサは 3.3 V で給電し、OUT を D1/D2 に接続する。
2. XIAO ESP32-C3 の D8(GPIO8) と D9(GPIO9) は起動ストラップピン。D9 は BOOT ボタンとも共用されるため、
   モータドライバ入力がリセット中にピンを誤ったレベルへ引かないことを確認する。
3. MPU6050 の基板軸をロボット座標系（x 前、y 左、z 上）に合わせて取り付ける。軸が違う場合は変換を調整する。
4. このピン配置には電池分圧入力・超音波・LED がない。ファームはそれらを未実装として明示し、値を捏造しない。
5. Hブリッジの `STBY` / `EN` 端子はファームで制御しない。ドライバ仕様に従い有効状態へ接続する。
   ESP32 の GPIO に 5 V を入力しない。信号GNDを共通にする。
6. モータ電源とロジック電源はノイズ対策としてコンデンサで分離する。モータ出力の初回確認は車輪を浮かせて行う。

### 1.3 ピン割り当て（XIAO ESP32-C3）

| 信号 | GPIO | 備考 |
|---|---|---|
| BUZZER | D0 / GPIO2 | LEDC。起動ストラップピン |
| ENC_L / ENC_R | D1 / GPIO3, D2 / GPIO4 | AS5600 アナログ OUT、ADC |
| I2C SDA / SCL | D4 / GPIO6, D5 / GPIO7 | MPU6050 |
| MOTOR_L_IN1 / IN2 | D7 / GPIO20, D8 / GPIO8 | LEDC PWM 20 kHz / 10 bit。GPIO8 は起動ストラップピン |
| MOTOR_R_IN1 / IN2 | D9 / GPIO9, D10 / GPIO10 | LEDC PWM 20 kHz / 10 bit。GPIO9 は起動ストラップピン・BOOT共用 |

## 2. ソフトウェア構成

### 2.1 開発環境

- PlatformIO + Arduino-ESP32
- ライブラリ: `ArduinoJson` (v7)
- 置き場所: `firmware/`（PlatformIO プロジェクト）

### 2.2 実装構成

```
firmware/
  platformio.ini     XIAO ESP32-C3 / Arduino / ArduinoJson
  include/config.h   ピン定義・定数
  src/main.cpp       通信、状態機械、制御、センサ、ブザー
```

### 2.3 周期処理

実装は単一の非ブロッキング `loop()` で処理する。制御・センサ取得は 100 Hz、telemetry は既定 50 Hz
（制御周期の直後に、周期を積算して送る。`telemetry_hz` は 100 の約数以外だと近い周期に丸まる）、`hello` は 1 Hz。UDP受信、シリアル設定、Wi-Fi再接続、ブザーのメロディ再生も同じループで短時間に処理し、
`delay()` や `pulseIn()` は使わない。

## 3. 起動シーケンス

1. シリアル 115200 bps 初期化、パラメータ読込（NVS、無ければ既定値）
2. 周辺初期化（I2C, MPU6050, AS5600 ×2, PWM, ブザー）。失敗したデバイスは `faults` に記録
3. Wi-Fi STA 接続（SSID/パスワードは NVS。§9 のシリアルコマンドで設定）。`WiFi.setSleep(false)`（省電力を切り遅延を減らす）
   - IP は既定で DHCP。NVS に固定IP（`ip` コマンド）があれば `WiFi.config()` で設定してから接続する
   - AP 未接続なら 10 s ごとに再接続。**AP 接続済みで IP 待ちのときは `WiFi.begin()` し直さない**（自分で切断して DHCP がやり直しになるため）。15 s 経っても IP が取れなければシリアルに警告を出す
4. UDP ソケットを `50100` で開く
5. ブザー `startup` メロディ、状態 → IDLE（必須デバイスに故障があれば FAULT）

## 4. 状態機械

```mermaid
stateDiagram-v2
    [*] --> BOOT
    BOOT --> IDLE: 初期化成功
    BOOT --> FAULT: 必須デバイス故障(エンコーダ/モータ系)
    FAULT --> IDLE: 必須デバイスが1秒連続で正常
    IDLE --> RUNNING: cmd_vel / cmd_wheel 受信
    RUNNING --> IDLE: stop 受信 / ウォッチドッグ(300ms)
    IDLE --> ESTOP: estop
    RUNNING --> ESTOP: estop
    LOW_BATT --> ESTOP: estop
    ESTOP --> IDLE: clear_estop
    IDLE --> LOW_BATT: batt_v < batt_low_v が 2 s 継続
    RUNNING --> LOW_BATT: 同上
    LOW_BATT --> IDLE: batt_v > batt_low_v + 0.2 V (ヒステリシス)
```

| 状態 | モータ | 受理する指令 | LED（operator の set_led より優先） |
|---|---|---|---|
| BOOT | 停止 | なし | LED未接続 |
| IDLE | 停止（速度制御で減速） | すべて | LED未接続 |
| RUNNING | 指令に従う | すべて | LED未接続 |
| ESTOP | **即時 duty 0**（減速制限なし） | `clear_estop`, `ping`, `get_params`, `buzzer` 以外は無視 | LED未接続 |
| LOW_BATT | この配線では遷移しない | – | LED未接続 |
| FAULT | 停止 | `ping`, `get_params`, `set_param` | 必須デバイスが1秒連続で正常ならIDLEへ復帰 |

- **ウォッチドッグ**: 最後の `cmd_vel`/`cmd_wheel` 受信から `watchdog_ms` 経過で目標 0・状態 IDLE。
- ESTOP 中に届いた `cmd_vel` は無視し、状態を変えない。
- このピン構成では電池電圧を測れないため、`LOW_BATT` への遷移は無効。
- **必須デバイス**はモータ系と、`wheel_fb=1` のときのエンコーダ（`enc_l`/`enc_r`）。`wheel_fb=0`（開ループ）では
  エンコーダ故障は `faults` に出すだけで FAULT にしない。`enc_l_stall`/`enc_r_stall`（§5.3）も FAULT にしない。

## 5. 走行制御

### 5.1 エンコーダ（AS5600）

- アナログ OUT を `analogReadMilliVolts()` で 100 Hz 読み、換算範囲（下記）を12bit角度 `raw ∈ [0, 4095]` に換算する。
- 換算範囲は観測した mV の最小〜最大（起動後の累積。再起動でリセット）。観測範囲が 1000 mV 未満の間は 3.3 V × 10〜90% を使う。
  AS5600 の出力設定（0〜100% 出力）や ESP32-C3 の ADC の頭打ち（上限が 2970 mV より低い）でずれていても、1 回転すれば合う。
  - 応急処置: 実機ログで、1 回転のうち 2〜4 割の角度で読み値が張り付き、残りの角度に 0〜4095 が割り当てられていた
    （平均角速度は合うが瞬時値が使えない）。恒久対策は I2C で出力範囲を設定するか角度を直接読むこと。
- 換算後の `raw` が端（0〜40 または 4055〜4095）にあり、前回からの変化が 10 count 以下なら「張り付き」とし、最大 300 ms は角速度 ω を更新せず保持する
  （ADC の頭打ちで読めない区間に ω が 0 へ落ち、PI が誤って加速するのを防ぐ）。300 ms を超えたら通常どおり更新する。
- **unwrap**: `d = raw - raw_prev` を `[-2048, 2047]` に折り返して累積 `count += d`。
- 角度 `θ = enc_dir * count * 2π / 4096` [rad]（前進方向が正）。
- 角速度推定: `ω_raw = (θ - θ_prev) / Δt`、一次ローパス `ω = ω + α (ω_raw - ω)`、`α = 0.3`（≒ 時定数 23 ms）。
  - 分解能 2π/4096 ≈ 1.5 mrad、100 Hz では ω の量子化が約 0.15 rad/s あることを理解しておく。
- Δt は `micros()` の実測値を使う（周期の揺らぎを補正）。

### 5.2 機体速度 → 車輪速度（逆運動学）

`r = wheel_radius`, `b = tread` として

```
ω_L* = (vx - wz * b / 2) / r
ω_R* = (vx + wz * b / 2) / r
```

1. `vx` を `±max_v`、`wz` を `±max_w` にクランプ
2. どちらかの車輪が `ω_max = max_v / r` を超える場合、**両輪を同じ比率で縮小**（旋回半径を保つ）
3. 目標値の変化率を `accel_limit / r` [rad/s²] で制限

### 5.3 車輪速度制御（左右独立）

モータを一次遅れ $\tau\dot\omega + \omega = K u$ とみなし、**モデルの逆系によるフィードフォワード + PI フィードバック**（2自由度制御）で制御する。

```
dω*   = (ω* - ω*_prev) / Δt                 (§5.2 の加速度制限後の目標の変化率)
r_f   = r_f + α (ω* - r_f)                  (目標値にも §5.1 と同じローパス α を通す)
e     = r_f - ω                             (遅れを揃えた偏差)
I     = I + ki * e * Δt                     (アンチワインドアップ: 出力飽和中は積分しない)
u_ff  = kff * (ω* + tau_ff * dω*)           (逆系: u = (ω + τ dω/dt) / K)
u_dz  = sign(ω*) * u_deadzone               (|ω*| < 0.05 rad/s のときは 0)
u     = u_ff + u_dz + kp * e + I
u     = u * batt_nominal_v / batt_v         (電池電圧入力がある場合)
u     = clamp(u, -1, 1)
```

- `|ω*| < 0.05` かつ `|ω| < 0.2` のときは `u = 0`、`I = 0`, `r_f = 0`（停止時のうなり防止）。
- **目標値フィルタ `r_f` の理由**: 速度推定 ω はローパスにより約 23 ms 遅れる。生の ω* と比べると加速中に偽の偏差が生じ、
  PI が押し過ぎてオーバーシュートする（シミュレータで約 15 % → 3 % に改善することを確認済み）。
- **開ループ（`wheel_fb=0`）**: `kp * e + I` を使わず `u = u_ff + u_dz` とする（`I = 0`、停止判定は `|ω*| < 0.05` のみ）。
  エンコーダが無い・壊れているときの暫定運用。速度精度は `kff`・`u_deadzone` の合わせ込みに依存する。
- **エンコーダ固着検出**（`wheel_fb=1` のとき）: 各車輪で `|u| ≥ 0.6` かつ `|ω| < 0.5 rad/s` が **0.5 s** 続いたら固着と判定し、
  `faults` に `enc_l_stall` / `enc_r_stall` を出す。どちらかが固着中は**両輪とも開ループ**に切り替える
  （エンコーダが 0 のままだと PI の積分が貯まり duty ±1 に張り付いて暴走するため）。
  その車輪の `|ω| > 1.0 rad/s` を観測したら解除して PI に戻る。停止・ウォッチドッグでは解除しない。
- **`cmd_wheel` 受信中は PI を通さず** `u = left/right` をそのまま出す（電圧補償もしない）。同定はこの開ループ応答を使う。
- **指令の種類が変わったとき**（`cmd_vel`/`stop`/ウォッチドッグ ⇄ `cmd_wheel`）は、§5.2 の加速度制限後の目標 `ω*` と
  目標値フィルタ `r_f` を **現在の推定角速度 ω**（開ループ中は 0）で、PI の積分 `I` を 0 で初期化する。
  `cmd_wheel` の間は `ω*` が更新されないので、初期化しないと **古い目標速度からランプが始まり、停止のはずが急発進する**。
- 現在のピン配置に電池電圧入力がないため、実装では電圧補償と LOW_BATT 遷移を無効にする。
- ゲインの決め方は [system_identification.md](system_identification.md) を参照（同定した K, τ から IMC 法で kp, ki を、
  `kff = 1/K`, `tau_ff = τ` を算出し `set_param` で書き込む）。

### 5.4 モータ出力

- LEDC 20 kHz、分解能 10 bit。正の `u` では IN1 = PWM, IN2 = LOW、負では IN1 = LOW, IN2 = PWM（2入力Hブリッジ）。
- `motor_dir_*` で回転方向を反転。

## 6. センサ・アクチュエータ

### 6.1 超音波距離センサ

この配線では未接続。`telemetry.us_front_m` / `us_rear_m` は `null` を送る。

### 6.2 IMU（MPU6050）

- 設定: ジャイロ ±500 dps, 加速度 ±4 g, DLPF 42 Hz, サンプル 100 Hz。
- センサ基板をロボット座標系（x 前, y 左, z 上）に合わせて取り付け、読み取った生値を送る（バイアス補正なし）。

### 6.3 電池電圧

この配線では未接続。`batt_v=0.0` で未計測を示し、`faults` には含めない。LOW_BATT 遷移・電圧補償も行わない。

### 6.4 LED

この配線では未接続。`set_led` は実装せず、`hello.caps` に `led_rgb` を含めない。

### 6.5 ブザー

- LEDC の別チャネルで `freq_hz` の矩形波、`dur_ms` 後に停止（ノンブロッキング）。
- `D0(GPIO2)` を使用する。GPIO2 は起動ストラップピンのため、ブザー回路がリセット時のレベルを妨げないこと。
- メロディ（音階, ms）:
  - `startup`: C5 100, E5 100, G5 150
  - `ok`: G5 80, C6 120
  - `error`: C4 200, 休 50, C4 200
  - `chime`: E5 150, C5 300

## 7. 通信

- プロトコル詳細は [protocol.md](protocol.md)。
- `WiFiUDP` で 50100 番を listen。受信ごとに `JsonDocument` で解析、`v != 1` は破棄。
  `loop()` 1 周で溜まっているパケットを最大 8 個（`MAX_PACKETS_PER_LOOP`）まで処理する（Wi-Fi が詰まった後にまとめて届いても次の周回まで待たせない）。
- **古い走行指令の破棄**: `cmd_vel` / `cmd_wheel` / `stop` は、最後に受理した走行指令と送信元 `(IP, port)` が同じで、
  その受理から `watchdog_ms` 以内で、`seq` が同じか古い（`(int32)(seq - last_seq) <= 0`、uint32 の巻き戻りを考慮）なら捨てる。
  遅れて届いた古い指令でロボットが一瞬過去の速度に戻るのを防ぐ。送信元が変わったとき（operator 再起動で `seq` が 0 に戻る）と
  `watchdog_ms` 以上空いたときは比較せずに受理する。`estop` など走行指令以外は `seq` に関係なく処理する。
- 送信元 `(IP, port)` を operator アドレスとして記憶（§2.1 of protocol）。
- `hello` は 1 Hz で `operator_host`（既定 255.255.255.255）:50000 へ。
- `telemetry` は operator 確定後 `telemetry_hz` で、センサを読んだ制御周期の直後に送信する（取得から送信までの遅れを最小にする）。1 メッセージ ≈ 400 byte。
- `seq` は送信ごとに +1。`t_ms` は `millis()`。
- **`telemetry` の `t_ms` は、含まれるエンコーダ値・IMU 値を取得した制御周期の時刻とする**（送信時刻ではない）。
  システム同定はこの時刻で微分・積分を行うため、Wi-Fi の遅延揺らぎの影響を受けなくなる。
- `hello.caps` は `buzzer`, `imu`, `enc`。未接続の機器の機能は通知しない。
- 認証情報はソースへ書かず、シリアルコマンドで NVS に保存する。
- 解析に失敗したパケットは捨てる。

## 8. パラメータ（NVS）

- `Preferences` 名前空間 `"coco"` に保存。キーは [protocol.md §7](protocol.md#7-パラメータキー一覧set_param--params) と同じ。
- `set_param` 受信時は値域チェック → RAM 反映 → NVS 保存 → `params` 応答。
- 追加の非公開キー: `wifi_ssid`, `wifi_pass`, `operator_host`, `ip_addr`, `ip_gw`, `ip_mask`（シリアルからのみ設定。`ip_addr` が無ければ DHCP）。

## 9. シリアルコンソール（115200 bps）

| コマンド | 動作 |
|---|---|
| `id <n>` | robot_id 設定 |
| `wifi <ssid> <pass>` | Wi-Fi 設定 |
| `ip <addr> [gw] [mask]` | 固定IP設定（gw 省略時は同じサブネットの .1、mask 省略時は 255.255.255.0）。即座に再接続 |
| `ip dhcp` | 固定IPを消して DHCP に戻す |
| `host <ip>` | operator_host 設定 |
| `param <key> <value>` | パラメータ設定 |
| `show` | 全設定と状態表示 |
| `enc` | エンコーダ診断（ADC電圧 mV・raw・count・θ・ω・fault を左右1行ずつ表示） |
| `reboot` | 再起動 |

Wi-Fi パスワードはシリアルから入力し、`show` の出力にも表示しない。

## 10. 受入試験チェックリスト

実装済みの機能を実機で確認する。未配線の機能は、対応するセンサを追加するまで「対象外」とする。

- [ ] 電源投入後 2 秒以内に `startup` 音が鳴り、操作GUIの一覧に表示される
- [ ] `telemetry` が 50 Hz ± 5 Hz で届く（操作GUIで受信レート表示）
- [ ] `loop_dt_us` が 10000 ± 500 µs に収まる
- [ ] 車輪を手で前進方向に回すと `enc.left_rad` / `right_rad` が増加する
- [ ] ロボットを左旋回させると `imu.gz` が正になる
- [対象外] 前方に手をかざすと `us_front_m` が変化する（超音波センサ未配線）
- [対象外] テスターで測った電池電圧と `batt_v` の差が 0.1 V 以内（電圧入力未配線）
- [ ] テレオペで前進・後退・左右旋回が指令通りの向きに動く
- [ ] 操作GUIを強制終了すると 300 ms 以内に停止する（ウォッチドッグ）
- [ ] `estop` で即停止し、`clear_estop` まで動かない
- [ ] ブザーが指令通りに出る
- [対象外] LED 色・パターンが指令通りに出る（LED未配線）
- [ ] `cmd_vel` で走らせた後 `cmd_wheel(0, 0)` を送り、指令を止めても急発進しない（ウォッチドッグで滑らかに止まる）
- [ ] システム同定（操作GUI）がすべて完走する

## 11. 参照実装との対応

| 本書 | `firmware_model.py` |
|---|---|
| §4 状態機械 | `FirmwareModel.state`, `_update_state()` |
| §5.2 逆運動学 | `kinematics.body_to_wheel()`, `limit_wheel_speeds()` |
| §5.3 車輪 PI | `WheelController.update()` |
| ウォッチドッグ | `FirmwareModel.tick()` |
| メッセージ処理 | `FirmwareModel.handle_message()` |
| 古い走行指令の破棄（§7） | `FirmwareModel._is_stale()` |

迷ったら Python 版の挙動を正とし、差異を見つけたら本書と Python 版の両方を直すこと。
