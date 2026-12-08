# firmware/ — XIAO ESP32-C3 ファームウェア

COCO-LINK のプロトコル v1 を実装した PlatformIO + Arduino ファームウェア。
対象ボードは Seeed Studio XIAO ESP32-C3。制御周期は100 Hz、通信は UDP + JSON。

- 仕様: [../docs/firmware_spec.md](../docs/firmware_spec.md)
- 通信: [../docs/protocol.md](../docs/protocol.md)
- 参照実装（Python, 状態機械・制御則の正解）: [../pc/src/coco_link/robot/firmware_model.py](../pc/src/coco_link/robot/firmware_model.py)
- 開発ガイド（Claude Code 向け）: [CLAUDE.md](CLAUDE.md)

## ビルドと書き込み

PlatformIO Core をインストールし、`firmware/` で実行する。

```bash
pio run
pio run --target upload
pio device monitor --baud 115200
```

初回起動後、シリアルモニタで Wi-Fi 資格情報を NVS に保存する。値をソースコードやリポジトリに書かない。

**全台同じファームを書き込み、台ごとの違い（robot_id・固定IP・Wi-Fi）は NVS に保存する。** ファームを書き直しても NVS は残る
（`pio run -t erase` で全消去した場合を除く）。USB でつないで、`pc/` で次のスクリプトを使うのが簡単:

```bash
python tools/setup_robot.py --id 2 --ip 192.168.11.201 --wifi-ssid <SSID>   # パスワードは対話入力（または環境変数 COCO_WIFI_PASS）
python tools/setup_robot.py --id 3 --dhcp     # DHCP に戻す
python tools/setup_robot.py --show            # 現在の設定を確認
```

ポートは自動検出し、書き込み後に `show` で反映を確認、Wi-Fi 接続まで待つ。シリアルモニタから直接入力してもよい:

```bash
wifi <SSID> <PASSWORD>
```

必要に応じて `ip <IPv4> [gateway] [mask]` / `ip dhcp`（既定 DHCP）、`host <IPv4>`（既定 `255.255.255.255`）、`id <0..29>`、`param <key> <value>`、`show`、`enc`（エンコーダのADC電圧・角度・速度の診断表示）、`reboot` を使う。

Wi-Fi には繋がるのに IP が取れない（シリアルに「DHCPでIPを取得できません」と出る）ときは、ルータの DHCP の空きが無い可能性が高い。
ルータの DHCP 範囲外で未使用のアドレスを `ip 192.168.11.200` のように固定する（台ごとに別の値にする）。
シリアルモニタの行末は LF または CRLF にする。

## 通信遅延を小さくするネットワーク構成

ファーム側では Wi-Fi の省電力を切ってあり、接続時にシリアルへ `Wi-Fi省電力: 無効, RSSI .. dBm, ch ..` と出る。
残りの遅延とばらつきはほとんどが無線区間とルーターで決まるので、次の構成を推奨する。

- **まずアンテナと電波強度を確認する**。XIAO ESP32-C3 は付属の外部アンテナ（U.FL コネクタ）をつないで使う前提で、外れている・
  浮いている・金属やモータ・電池に密着していると RSSI が大きく落ちる。2026-12-02 の実機ログでは RSSI が -83〜-92 dBm しかなく、
  telemetry の約 4 割が失われ、RTT は約 1 s、片道遅延は最大 1.7 s 揺らいでいた。この状態ではソフトの対策より効果が大きい。
  目標は -65 dBm 以上（少なくとも -75 dBm 以上）。アンテナは機体の上面に出し、ルーターから見通せる向きにする
- **専用ルーターを使う**。大学や施設の共用 Wi-Fi は混雑し、端末間通信の遮断（AP アイソレーション）や省電力制御で数十〜数百 ms 揺らぐ
- **2.4 GHz のチャンネルを固定する**（ESP32-C3 は 2.4 GHz のみ）。周囲のアクセスポイントを Wi-Fi スキャナで見て、1 / 6 / 11 のうち空いているものにする。自動選択だと途中でチャンネルが変わり、数秒切れることがある
- **帯域幅は 20 MHz**（40 MHz は混雑時に干渉を受けやすく、ESP32 には利点がない）
- **操作PCとビジョンPCはルーターに有線 LAN でつなぐ**。無線区間がロボット側の 1 回だけになる
- ルーターに「省電力」「エアタイムフェアネス」「バンドステアリング」があれば切る。AP アイソレーション（プライバシーセパレータ）は必ず切る（hello が届かない）
- ロボットとルーターの距離を数 m 以内に。RSSI が -70 dBm より弱いと再送が増えて遅延が跳ねる（telemetry の `rssi`、操作GUIの RTT、`latency_report.py` の RSSI・損失率で確認できる）

確認方法: `coco-operator --record` で記録しながら手動操作で発進・停止をくり返し、`pc/` で
`python tools/latency_report.py logs/<ファイル>.mcap --robot <id>` を実行する。RTT の中央値が 10 ms 以下、p95 が 30 ms 以下が目安。

## この基板の実装範囲

- D0: パッシブブザー
- D1/D2: AS5600 のアナログ OUT（既定レンジは電源の10〜90%として角度換算）
- D4/D5: MPU6050 の I2C SDA/SCL
- D7/D8・D9/D10: 左右Hブリッジの各2入力。正負に応じ片側へPWM、反対側はLOW
- 未配線の超音波・LED・電池電圧入力は実装しない。距離は `null`、未計測の `batt_v` は `0.0` とし、未搭載を `faults` には含めない

モータドライバは2入力Hブリッジを前提とし、別の `STBY` / `EN` 端子は有効状態へ固定する。
ESP32 GPIO に5 Vを入力せず、ドライバとXIAOのGNDを共通にする。
XIAO ESP32-C3 の D8(GPIO8) と D9(GPIO9) は起動ストラップピンで、D9 は BOOT ボタンと共用。
モータドライバがリセット中にこれらを不適切なレベルへ引かないことを確認する。ブートに失敗する場合は配線を変更する。
モータ出力は無負荷で検証してから車輪を接地し、E-STOP とウォッチドッグを確認すること。
