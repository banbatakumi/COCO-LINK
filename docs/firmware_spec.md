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
| マイコン | ESP32 系（ESP32-DevKitC / ESP32-S3-DevKitC など）【TBD】 | – | Wi-Fi 2.4 GHz |
| 駆動 | DC ギヤードモータ ×2（N20 等）【TBD】 | – | 2輪 + キャスタ |
| モータドライバ | DRV8835 / TB6612FNG 等の低電圧対応品【TBD】 | PWM ×4 | 電源が 4.8 V 程度なので低電圧で動くものを選ぶ |
| エンコーダ | AS5600 ×2（磁気式 12bit 絶対角） | I2C | **I2C アドレスが 0x36 固定**（後述） |
| IMU | MPU6050 | I2C (0x68) | 3軸加速度 + 3軸ジャイロ |
| 距離センサ | 超音波 ×2（前・後）HC-SR04 / HC-SR04P / RCWL-1601 | GPIO (Trig/Echo) | HC-SR04 は 5V 品。Echo を 3.3 V に分圧すること |
| LED | フルカラーLED【TBD】 | WS2812B(1線) または RGB PWM(3線) | §6.4 の抽象化で両対応 |
| ブザー | 圧電ブザー（パッシブ） | PWM (LEDC) | |
| 電源 | 単3 or 単4 NiMH ×4（公称 4.8 V）【TBD】 | – | 3.3 V は LDO（低ドロップ品）で生成 |
| 電圧監視 | 分圧抵抗 R1/R2 | ADC | 例: R1 = R2 = 100 kΩ → 比 2.0 |

### 1.2 ハードウェア上の注意（設計レビュー観点）

1. **AS5600 は2個とも I2C アドレス 0x36 固定**。次のどちらかで解決する。
   - (推奨) ESP32 の I2C コントローラ2系統を使う: `Wire`(左エンコーダ + MPU6050)、`Wire1`(右エンコーダ)
   - I2C マルチプレクサ TCA9548A を使う
2. **ADC2 は Wi-Fi 使用中に使えない**。電池電圧は必ず **ADC1** のピンで読む。
3. ESP32 の ADC は非線形なので `analogReadMilliVolts()`（eFuse 校正値を使う）で読む。
4. HC-SR04 の Echo は 5 V 出力。3.3 V に分圧（例 1 kΩ/2 kΩ）するか 3.3 V 動作品を使う。
5. NiMH 4本は満充電 ≈ 5.6 V、放電終止 ≈ 4.0 V。モータ電源とロジック電源はノイズ対策としてコンデンサで分離する。
6. 起動時ストラッピングピン（ESP32: GPIO 0, 2, 5, 12, 15）にはモータや LED を繋がない。

### 1.3 ピン割り当て（ESP32-DevKitC 例）【TBD: 基板設計時に確定】

| 信号 | GPIO | 備考 |
|---|---|---|
| MOTOR_L_IN1 / IN2 | 25 / 26 | LEDC PWM 20 kHz |
| MOTOR_R_IN1 / IN2 | 27 / 14 | |
| I2C0 SDA / SCL | 21 / 22 | AS5600(左) + MPU6050 |
| I2C1 SDA / SCL | 18 / 19 | AS5600(右) |
| US_FRONT_TRIG / ECHO | 4 / 34 | 34 は入力専用 |
| US_REAR_TRIG / ECHO | 16 / 35 | |
| LED (WS2812B) | 13 | RGB PWM の場合 13/32/33 |
| BUZZER | 23 | LEDC |
| VBAT_ADC | 36 (VP) | ADC1_CH0 |

## 2. ソフトウェア構成

### 2.1 開発環境

- PlatformIO + Arduino-ESP32（core 2.x / 3.x）
- ライブラリ: `ArduinoJson` (v7), `Adafruit NeoPixel` または `FastLED`（WS2812B の場合）
- 置き場所: `firmware/`（PlatformIO プロジェクト）

### 2.2 モジュール構成（推奨）

```
firmware/src/
  main.cpp           setup()/loop(), タスク起動
  config.h           ピン定義, 定数
  params.{h,cpp}     パラメータ (NVS: Preferences) — §8
  comm.{h,cpp}       Wi-Fi, UDP 送受信, JSON エンコード/デコード — §7
  state.{h,cpp}      状態機械 — §4
  motor.{h,cpp}      PWM 出力, 方向反転
  encoder.{h,cpp}    AS5600 読み取り, unwrap, 角速度推定 — §5.1
  wheel_ctrl.{h,cpp} 車輪速度 PI + FF + 不感帯補償 — §5.3
  imu.{h,cpp}        MPU6050
  ultrasonic.{h,cpp} 割り込み式エコー計測 — §6.1
  battery.{h,cpp}    電圧計測 — §6.3
  led.{h,cpp}        LED 抽象化・パターン — §6.4
  buzzer.{h,cpp}     トーン・メロディ — §6.5
```

### 2.3 FreeRTOS タスク

| タスク | 周期 | 優先度 | コア | 内容 |
|---|---|---|---|---|
| `ctrl_task` | **100 Hz** (10 ms, `vTaskDelayUntil`) | 高 (5) | 1 | エンコーダ読取 → 速度推定 → 車輪PI → PWM、ウォッチドッグ判定、IMU 読取 |
| `comm_rx_task` | イベント駆動 | 中 (4) | 0 | UDP 受信 → JSON 解析 → 指令キュー/共有変数へ |
| `telem_task` | 50 Hz | 中 (3) | 0 | telemetry 送信、1 Hz で hello |
| `sensor_task` | 50 Hz | 中 (3) | 1 | 超音波トリガ（前後交互）、電池電圧 |
| `ui_task` | 50 Hz | 低 (1) | 0 | LED パターン、ブザー |

共有データは `portMUX`/mutex で保護するか、単一書き込み者の構造体をダブルバッファで渡す。`ctrl_task` 内でブロッキング処理（`delay`, `pulseIn`, `Serial.print` の多用）を **しない**。

## 3. 起動シーケンス

1. シリアル 115200 bps 初期化、パラメータ読込（NVS、無ければ既定値）
2. 周辺初期化（I2C ×2, MPU6050, AS5600 ×2, PWM, ADC, LED, ブザー）。失敗したデバイスは `faults` に記録
3. Wi-Fi STA 接続（SSID/パスワードは NVS。§9 のシリアルコマンドで設定）。`WiFi.setSleep(false)` と
   `esp_wifi_set_ps(WIFI_PS_NONE)`（省電力を切り、受信待ちの遅延 100 ms 超をなくす）、`WiFi.setTxPower(WIFI_POWER_19_5dBm)`
   - 運用の推奨: 専用 AP を使い、2.4 GHz のチャネルを周囲の空いているものに固定する。AP の「クライアント分離」と
     「マルチキャスト/ブロードキャストの最適化」は無効にする（hello のブロードキャストが届かなくなる）。RSSI が −70 dBm を下回るロボットは操作GUIの一覧で赤く表示される
4. UDP ソケットを `50100` で開く
5. ブザー `startup` メロディ、状態 → IDLE（必須デバイスに故障があれば FAULT）

## 4. 状態機械

```mermaid
stateDiagram-v2
    [*] --> BOOT
    BOOT --> IDLE: 初期化成功
    BOOT --> FAULT: 必須デバイス故障(エンコーダ/モータ系)
    IDLE --> RUNNING: cmd_vel / cmd_wheel 受信
    RUNNING --> IDLE: stop 受信 / ウォッチドッグ(300ms)
    IDLE --> ESTOP: estop
    RUNNING --> ESTOP: estop
    LOW_BATT --> ESTOP: estop
    ESTOP --> IDLE: clear_estop（故障・低電圧なし）
    ESTOP --> FAULT: clear_estop（必須デバイス故障あり）
    IDLE --> LOW_BATT: batt_v < batt_low_v が 2 s 継続
    RUNNING --> LOW_BATT: 同上
    LOW_BATT --> IDLE: batt_v > batt_low_v + 0.2 V (ヒステリシス)
    IDLE --> FAULT: 走行中の故障検出
    RUNNING --> FAULT: 同上（エンコーダ固着を含む）
    FAULT --> IDLE: clear_estop（故障の原因が消えていれば）
```

| 状態 | モータ | 受理する指令 | LED（operator の set_led より優先） |
|---|---|---|---|
| BOOT | 停止 | なし | 白 点灯 |
| IDLE | 停止（PI 積分リセット） | すべて | operator 指定（既定: 緑 breath） |
| RUNNING | 指令に従う | すべて | operator 指定 |
| ESTOP | **即時 duty 0**（減速制限なし） | `clear_estop`, `ping`, `get_params`, LED/ブザー以外は無視 | 赤 速い点滅 |
| LOW_BATT | 停止 | `ping`, `get_params`, `estop` | 橙 点滅 + 30 s ごとに警告音 |
| FAULT | 停止 | `ping`, `get_params`, `set_param`, `estop`, `clear_estop`（故障解除の要求） | 紫 点灯 |

- **ウォッチドッグ**: 最後の `cmd_vel`/`cmd_wheel` 受信から `watchdog_ms` 経過で目標 0・状態 IDLE。
- ESTOP 中に届いた `cmd_vel` は無視し、状態を変えない。
- **必須デバイス**（`faults` の名前が `enc` / `motor` で始まるもの）の故障は、BOOT 時だけでなく **毎制御周期** 判定する。
  IDLE / RUNNING / LOW_BATT 中に検出したら即座に FAULT へ移り、モータ出力 0。
- **`clear_estop` の戻り先**: 必須デバイスの故障があれば FAULT、`batt_v < batt_low_v` なら LOW_BATT、それ以外は IDLE。
  E-STOP を経由して FAULT から抜けられないようにするため（「故障したロボットが走れる」ことを防ぐ）。
- FAULT 中の `clear_estop` は、走行中に検出して保持している故障（`enc_stall_*`）を解除する。原因が残っていれば再検出される。

## 5. 走行制御

### 5.1 エンコーダ（AS5600）

- レジスタ `RAW ANGLE` (0x0C–0x0D) の 12bit 値 `raw ∈ [0, 4095]` を 100 Hz で読む。
- **unwrap**: `d = raw - raw_prev` を `[-2048, 2047]` に折り返して累積 `count += d`。
- 角度 `θ = enc_dir * count * 2π / 4096` [rad]（前進方向が正）。
- 角速度推定: `ω_raw = (θ - θ_prev) / Δt`、一次ローパス `ω = ω + α (ω_raw - ω)`、`α = 0.3`（≒ 時定数 23 ms）。
  - 分解能 2π/4096 ≈ 1.5 mrad、100 Hz では ω の量子化が約 0.15 rad/s あることを理解しておく。
- Δt は `esp_timer_get_time()` の実測値を使う（周期の揺らぎを補正）。
- **エンコーダ固着の検出**: `|applied| ≥ 0.5` かつ `|ω| < 0.5 rad/s` が **1.0 s** 続いたら、その車輪の故障
  `enc_stall_l` / `enc_stall_r` を `faults` に加えて保持する（→ FAULT）。エンコーダが固着すると速度が 0 と推定され、
  PI が duty を張り付かせて暴走するのを防ぐ。機械的に拘束された（壁に押し付けた）場合も同じく止まる。解除は `clear_estop`。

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
u     = u * batt_nominal_v / batt_v         (電池電圧補償)
u     = clamp(u, -1, 1)
```

- `|ω*| < 0.05` かつ `|ω| < 0.2` のときは `u = 0`、`I = 0`, `r_f = 0`（停止時のうなり防止）。
- **目標値フィルタ `r_f` の理由**: 速度推定 ω はローパスにより約 23 ms 遅れる。生の ω* と比べると加速中に偽の偏差が生じ、
  PI が押し過ぎてオーバーシュートする（シミュレータで約 15 % → 3 % に改善することを確認済み）。
- **指令の種類が変わったとき**（`cmd_vel` ⇄ `cmd_wheel`、ウォッチドッグ、`stop`）は、§5.2 の加速度制限後の目標 `ω*` を
  **現在の推定角速度 ω** で、PI の積分 `I` を 0、目標値フィルタ `r_f` を ω で初期化する。
  `cmd_wheel` の間は `ω*` が更新されないので、初期化しないと **古い目標速度からランプが始まり、停止のはずが急発進する**。
- **`cmd_wheel` 受信中は PI を通さず** `u = left/right` をそのまま出す（電圧補償もしない）。同定はこの開ループ応答を使う。
- ゲインの決め方は [system_identification.md](system_identification.md) を参照（同定した K, τ から IMC 法で kp, ki を、
  `kff = 1/K`, `tau_ff = τ` を算出し `set_param` で書き込む）。

### 5.4 モータ出力

- LEDC 20 kHz、分解能 10 bit。`u > 0` で IN1 = PWM, IN2 = LOW（ドライバの方式に合わせる）。
- `motor_dir_*` で回転方向を反転。

## 6. センサ・アクチュエータ

### 6.1 超音波距離センサ

- 前後を **交互に** 20 ms ごとにトリガ（相互干渉防止）→ 各 25 Hz。
- Echo はピン変化割り込みで立ち上がり/立ち下がり時刻を `esp_timer_get_time()` で記録（`pulseIn` 禁止）。
- 距離 `d = t_echo[s] * 343 / 2`。12 ms 以内にエコーが無ければ `null`（≒ 2 m 以上）。
- 直近 3 サンプルのメディアンフィルタ。

### 6.2 IMU（MPU6050）

- 設定: ジャイロ ±500 dps, 加速度 ±4 g, DLPF 42 Hz, サンプル 100 Hz（`ctrl_task` 内で読む）
- telemetry はロボット座標系（x 前, y 左, z 上）に軸変換した **生値**（バイアス補正は PC 側が同定値で行う）。

### 6.3 電池電圧

- ADC1 ピンを `analogReadMilliVolts()` で 50 Hz 読み、16 サンプル移動平均。
- `batt_v = mV / 1000 * batt_div_ratio`

### 6.4 LED

- `led_set(r, g, b)` を共通APIとし、WS2812B / RGB PWM の実装を `config.h` のマクロで切替。
- パターン: `solid`, `blink`（50% デューティ, `period_ms`）, `breath`（正弦波輝度）, `rainbow`（色相回転）。
- 状態による強制表示は §4 の表に従う。

### 6.5 ブザー

- LEDC の別チャネルで `freq_hz` の矩形波、`dur_ms` 後に停止（ノンブロッキング）。
- メロディ（音階, ms）:
  - `startup`: C5 100, E5 100, G5 150
  - `ok`: G5 80, C6 120
  - `error`: C4 200, 休 50, C4 200
  - `chime`: E5 150, C5 300

## 7. 通信

- プロトコル詳細は [protocol.md](protocol.md)。
- `WiFiUDP` で 50100 番を listen。受信ごとに `JsonDocument` で解析、`v != 1` は破棄。
- 送信元 `(IP, port)` を operator アドレスとして記憶（§2.1 of protocol）。
- `hello` は 1 Hz で送る。operator が未確定の間は `operator_host`（既定 255.255.255.255）:50000 へ、
  確定後は **その operator へ unicast** する（ブロードキャストは Wi-Fi の最低レートで送られ再送もない。複数 NIC の PC で
  別インタフェースに出ることもある）。operator から **3 s** 何も届かなければ未確定に戻す（operator の再起動・PC の交代に追従）。
- `telemetry` は operator 確定後 `telemetry_hz` で送信。1 メッセージ ≈ 400 byte。
- `seq` は送信ごとに +1。`t_ms` は `millis()`。
- **`telemetry` の `t_ms` は、含まれるエンコーダ値・IMU 値を取得した制御周期の時刻とする**（送信時刻ではない）。
  システム同定はこの時刻で微分・積分を行うため、Wi-Fi の遅延揺らぎの影響を受けなくなる。
- 受信した指令は `comm_rx_task` から `ctrl_task` へ **最新値だけを保持するダブルバッファ**（または `portMUX` で守った構造体）で渡す。
  キューに溜めると、遅れて処理される古い指令の分だけ遅延が増える。
- 解析に失敗したパケットは黙って捨てる（`log` で通知してもよい）。
- 数値フィールドに **NaN / Infinity / null** を含む指令は捨てる（`rx_count` も増やさない）。`isfinite()` で確認する。
  NaN は比較がすべて偽になるのでクランプを素通りし、PI の積分に入ると二度と回復しない。

### 7.1 制御権（protocol §2.2）

- `owner_session`（0 = なし）と `owner_addr`（IP, port）を持つ。制御権を持つ送信元から何か届くたびに時刻を更新し、3 s 途絶えたら手放す
- `claim`: `owner_session == 0`、同じ `session`、または `force` のときに受け入れる。結果にかかわらず `telemetry` を 1 回返す
- 制御権があるとき、`owner_addr` 以外からの `cmd_vel` / `cmd_wheel` / `stop` / `set_param` / `set_led` / `buzzer` / `clear_estop` は無視する
  （`set_param` には現在の `params` を返す）。`estop` / `ping` / `get_params` / `claim` は誰からでも受ける
- `telemetry` は `owner_addr` があればそこへ、無ければ最後に指令をくれた送信元へ送る。`telemetry.owner` に `owner_session` を入れる

### 7.2 認証（任意, protocol §3.1）

- NVS の非公開キー `auth_key`（シリアルの `auth <key>` で設定。空なら無効）
- 送信: JSON を `serializeJson` したバイト列で `mbedtls_md_hmac`（SHA-256）を計算し、先頭 8 byte を 16 進にして末尾に `,"auth":"…"` を付け足す
- 受信: 末尾の `,"auth":"…"` を切り離して検証してから `deserializeJson` する。送信者（`src`）ごとの `seq` が進んでいなければ捨てる

## 8. パラメータ（NVS）

- `Preferences` 名前空間 `"coco"` に保存。キーは [protocol.md §7](protocol.md#7-パラメータキー一覧set_param--params) と同じ。
- `set_param` 受信時は値域チェック → RAM 反映 → NVS 保存 → `params` 応答。
- 追加の非公開キー: `wifi_ssid`, `wifi_pass`, `operator_host`, `auth_key`, `ota_pass`（シリアルからのみ設定）。
- `set_param robot_id` は NVS に保存するだけで、**再起動後に反映** する（動作中に ID が変わると operator 側の対応が崩れるため）。
  出荷時は全台 `robot_id = 1` なので、1 台ずつ電源を入れて操作GUIの「制御権・ロボット ID」で MAC を選んで ID を書き込む。
  ID が重複していると操作GUIの一覧に「ID重複」と出る

### 8.1 OTA 更新（ArduinoOTA）

台数が増えると USB で 1 台ずつ書き込むのが大変なので、Wi-Fi 経由の書き込みに対応する。

- `ArduinoOTA.setHostname("coco-<robot_id>")`、パスワードは NVS の `ota_pass`（空なら OTA 無効）
- `ArduinoOTA.handle()` は `comm_rx_task` から呼ぶ（`ctrl_task` では呼ばない）
- **IDLE または FAULT のときだけ** 受け付ける（`onStart` で状態を確認し、走行中なら `ArduinoOTA` の更新を中止する）。開始時はモータ出力 0
- 書き込み中は LED を青の速い点滅にする
- 一括更新: `pio run -t upload --upload-port coco-3.local` を ID ごとに実行する（スクリプト化してよい）

## 9. シリアルコンソール（115200 bps）

| コマンド | 動作 |
|---|---|
| `id <n>` | robot_id 設定 |
| `wifi <ssid> <pass>` | Wi-Fi 設定 |
| `host <ip>` | operator_host 設定 |
| `auth <key>` | 認証の共有鍵（空文字で無効, §7.2） |
| `otapass <pass>` | OTA 更新のパスワード（空文字で無効, §8.1） |
| `param <key> <value>` | パラメータ設定 |
| `show` | 全設定と状態表示 |
| `test motor` / `test us` / `test imu` / `test led` / `test buzzer` | 単体動作試験 |
| `reboot` | 再起動 |

## 10. 受入試験チェックリスト

実装完了時、以下をすべて確認する（操作GUIの「ロボット一覧」「テレオペ」で確認できる）。

- [ ] 電源投入後 2 秒以内に `startup` 音が鳴り、操作GUIの一覧に表示される
- [ ] `telemetry` が 50 Hz ± 5 Hz で届く（操作GUIで受信レート表示）
- [ ] `loop_dt_us` が 10000 ± 500 µs に収まる
- [ ] 車輪を手で前進方向に回すと `enc.left_rad` / `right_rad` が増加する
- [ ] ロボットを左旋回させると `imu.gz` が正になる
- [ ] 前方に手をかざすと `us_front_m` が変化する（後方も同様）
- [ ] テスターで測った電池電圧と `batt_v` の差が 0.1 V 以内
- [ ] テレオペで前進・後退・左右旋回が指令通りの向きに動く
- [ ] 操作GUIを強制終了すると 300 ms 以内に停止する（ウォッチドッグ）
- [ ] `estop` で即停止し、`clear_estop` まで動かない
- [ ] エンコーダのケーブルを抜く（または車輪を手で押さえて duty 0.8 を 1 s 以上）と FAULT になり止まる。`estop`→`clear_estop` では走れない
- [ ] `cmd_wheel` で回した直後に指令を止めても急発進しない（ウォッチドッグで滑らかに止まる）
- [ ] LED 色・パターン、ブザーが指令通りに出る
- [ ] システム同定（操作GUI）がすべて完走する

## 11. 参照実装との対応

| 本書 | `firmware_model.py` |
|---|---|
| §4 状態機械 | `FirmwareModel.state`, `_update_state()` |
| §5.2 逆運動学 | `kinematics.body_to_wheel()`, `limit_wheel_speeds()` |
| §5.3 車輪 PI | `WheelController.update()` |
| ウォッチドッグ | `FirmwareModel.tick()` |
| メッセージ処理 | `FirmwareModel.handle_message()` |

| §7.1 制御権 | `FirmwareModel.handle_message()`（`owner_session`, `OWNER_ONLY`） |
| §5.1 エンコーダ固着 | `FirmwareModel._detect_stall()` |

迷ったら Python 版の挙動を正とし、差異を見つけたら本書と Python 版の両方を直すこと。

## 12. ゴールデンテストベクタ（C++ 実装の照合）

`firmware/test_vectors/firmware_model_v1.json` は、参照実装に入力を与えて出力を記録したもの
（`pc/tools/gen_firmware_vectors.py` で生成。参照実装を変えたら作り直してコミットし、pytest がずれを検出する）。

```json
{"version":1, "tolerance":{"duty":0.002,"omega":0.01,"batt_v":0.001},
 "scenarios":[{"name":"wheel_then_watchdog","dt":0.01,"params":{...},
   "ticks":[{"in":{"packets":[{"from":"10.0.0.10:50000","raw":"{\"v\":1,\"type\":\"cmd_wheel\",...}"}],
                  "enc_raw":[1234,3020],"batt_adc_v":2.4,"faults":[]},
             "out":{"duty":[0.0,0.0],"state":"RUNNING","faults":[],"omega":[0.1,0.1],"batt_v":4.8,"owner":0}}, ...]}]}
```

C++ 側のテストランナー（PlatformIO の native 環境 `pio test -e native`、ハードウェア抽象化した制御部をホスト PC でビルド）は、
シナリオごとにファームの状態を初期化し、各周期で

1. `packets` の `raw` をその順に通信部の受信処理へ渡す（`from` は送信元アドレス。NaN を含むものは捨てられることの試験）
2. `enc_raw`・`batt_adc_v`・`faults` をセンサ値として `ctrl_task` の 1 周期（Δt = `dt`）を実行
3. 出力が `out` と一致することを確かめる（`state`・`faults`・`owner` は完全一致、数値は `tolerance` 以内。C++ は float32 なので少し緩い）

シナリオ: 起動、速度指令とウォッチドッグ、旋回、`cmd_wheel` 後のウォッチドッグ（急発進しない）、E-STOP のラッチと解除、
低電圧、走行中の故障、エンコーダ固着、NaN の指令、制御権。
