# 制御則の解説

本書は `pc/src/coco_link/control/` と `pc/src/coco_link/modes/` の制御アルゴリズムを数式で説明する。
階層は次のとおり。

```
上位制御 (PC, 20 Hz)                     下位制御 (ESP32, 100 Hz)
┌───────────────────────────────┐        ┌──────────────────────────┐
│ モード: 隊形生成/割当, 軌跡追従 │ (v,ω) │ 逆運動学 → 車輪速度 PI     │ duty
│ 姿勢制御: 極座標FB / Pure Pursuit├──────▶│ + FF + 不感帯/電圧補償    ├──▶ モータ
│ 安全: 超音波減速, 衝突回避       │  UDP   │ (docs/firmware_spec §5)   │
└──────────────▲────────────────┘        └──────────▲───────────────┘
               │ 姿勢 (x,y,θ) 30 Hz                   │ エンコーダ
           ビジョン                                    
```

## 1. ロボットのモデル

差動2輪ロボット（ユニサイクルモデル）:

$$
\dot x = v\cos\theta,\quad \dot y = v\sin\theta,\quad \dot\theta = \omega
$$

車輪角速度との関係（$r$: 車輪半径, $b$: トレッド）:

$$
v = \frac{r(\omega_R+\omega_L)}{2},\quad \omega = \frac{r(\omega_R-\omega_L)}{b}
$$

非ホロノミック拘束（横に動けない）があるため、「目標点へ向かう」制御は単純な比例制御では済まない。
これが以下の制御則を使う理由である。

## 2. 姿勢制御（`control/pose_tracking.py`）

### 2.1 極座標フィードバック（`go_to_pose`）

ロボットから目標姿勢 $(x^*, y^*, \theta^*)$ への誤差を極座標で表す:

$$
\rho = \sqrt{\Delta x^2+\Delta y^2},\quad
\alpha = \operatorname{atan2}(\Delta y, \Delta x) - \theta,\quad
\beta = \theta^* - \theta - \alpha
$$

制御則:

$$
v = k_\rho \rho,\quad \omega = k_\alpha \alpha + k_\beta \beta
$$

$k_\rho>0,\ k_\beta<0,\ k_\alpha-k_\rho>0$ のとき目標姿勢は局所漸近安定（Siegwart et al., *Introduction to Autonomous Mobile Robots*, §3.6）。
実装上の工夫:
- $|\alpha|>\pi/2$ なら後退で近づく（無駄な U ターンをしない）
- $v$ に $\cos^2\alpha$ を掛け、目標方向を向くまで前進を抑える
- $(v,\omega)$ を同じ比率で飽和させ、曲率を保つ（`saturate`）
- 距離 3 cm 以内に入ったらその場旋回で向きだけ合わせる

### 2.2 Kanayama 軌道追従（`kanayama_tracking`）

参照軌道が速度 $(v_r,\omega_r)$ で動くとき、ロボット座標系での誤差 $(e_x,e_y,e_\theta)$ に対し

$$
v = v_r\cos e_\theta + k_x e_x,\quad
\omega = \omega_r + v_r(k_y e_y + k_\theta \sin e_\theta)
$$

Lyapunov 関数で大域的安定性が示される（Kanayama et al., 1990）。将来の「経路計画して走行」モードで使う。

## 3. フォーメーション（`modes/formation.py`, `control/formation.py`）

### 3.1 仮想構造法

隊形全体を 1 つの剛体（仮想構造）とみなし、その中心姿勢 $C=(x_c,y_c,\theta_c)$ と、
隊形座標系での各スロット位置 $o_i$ から目標姿勢を作る:

$$
p_i^* = \begin{bmatrix}x_c\\y_c\end{bmatrix} + R(\theta_c)\, o_i,\quad \theta_i^* = \theta_c
$$

$C$ を動かせば隊形ごと移動・回転する（「回転速度」パラメータで $\theta_c$ を時間変化させると隊形が回るパフォーマンスになる）。
形状は `line / column / circle / v / grid / heart`。ハートは曲線を道のりで等分してスロットを配置している。

### 3.2 スロット割り当て（ハンガリアン法）

$n$ 台のロボットを $n$ 個のスロットにどう割り当てるかは組合せ最適化問題:

$$
\min_{\sigma}\sum_i \lVert p_i - p^*_{\sigma(i)}\rVert^2
$$

ハンガリアン法（`scipy.optimize.linear_sum_assignment`）で $O(n^3)$ で厳密に解ける。
**二乗距離の和を最小化すると直線経路同士が交差しない** という性質があり（交差していれば入れ替えると総和が減る）、衝突が減る。
割り当てはロボット集合や隊形が変わったときだけ計算し直す（毎周期変えると振動するため）。

### 3.3 衝突回避

各ロボットは自分のスロットへ 2.1 の制御で向かいつつ、前方 ±60° 以内・距離 25 cm 以内の他ロボットに対し、
距離に比例して減速し、相手と反対側へ旋回する（`control/safety.py::avoid_robots`、簡易ポテンシャル法）。

## 4. 人追従・隊列（`modes/follow_person.py`, `control/path_follow.py`）

### 4.1 軌跡（breadcrumb）追従

「前を行くもの（人 or 前のロボット）が通った点列」を記録し、それをたどる。
人が障害物を避けて歩けば、ロボットも同じ道を通って避けられる（カルガモの親子・車列）。

- 先頭ロボット: 人の軌跡を、道のり `follow_distance` 後ろで追う
- $i$ 番目: $(i-1)$ 番目のロボットの軌跡を、道のり `spacing` 後ろで追う

### 4.2 速度: 道のり誤差の P 制御

$L$ = 自分から前のものまでの **軌跡に沿った** 道のり、$d$ = 目標間隔として

$$
v = \operatorname{clip}(k_v (L - d),\ 0,\ v_{max})
$$

直線距離ではなく道のりを使うので、カーブで内側を近道しない。

### 4.3 操舵: Pure Pursuit

軌跡上で道のり $L_d$（注視距離）先の点を目標に、その点を通る円弧の曲率で旋回する:

$$
\kappa = \frac{2\sin\alpha}{L_d},\quad \omega = v\,\kappa
$$

$L_d$ が小さいと追従は正確だが振動しやすく、大きいと滑らかだが内側を回る（実験で調整する価値のあるパラメータ）。

### 4.4 人の位置の平滑化（α-β フィルタ, `control/filters.py`）

色の重心として測る人の位置は 1 cm 程度揺れる。揺れた点を軌跡に入れると、止まっている人の前でも道のり $L$ が少しずつ増え、
ロボットがじわじわ近づく。一定速度モデルの α-β フィルタで平滑化してから軌跡に入れる:

$$
\hat p^- = \hat p + \hat v\,\Delta t,\quad r = z - \hat p^-,\quad \hat p = \hat p^- + \alpha r,\quad \hat v = \hat v + \frac{\beta}{\Delta t} r
$$

（$\alpha=0.5,\ \beta=0.1$。観測が 0.5 m 以上飛んだら別人とみなして初期化）。一定速度で歩く人に遅れなく追従し、速度も推定できる。

### 4.5 通過済みの点の削除

自分から半径 $L_d/2$ 以内に来た点までを「通過済み」として捨てる。**先頭から順に見て、最初に半径内に入った一続きの点の最後まで**
とする（軌跡がループして自分の近くに戻ってきても、ループを近道しない）。先頭から道のり 0.5 m より先は探さない。

## 5. 安全機能（`control/safety.py`, `fleet/control_core.py`）

| 層 | 機能 | 実装 |
|---|---|---|
| ESP32 | ウォッチドッグ（300 ms 指令途絶で停止） | firmware_spec §4 |
| ESP32 | E-STOP（ラッチ） | firmware_spec §4 |
| PC | 超音波減速: 進行方向の距離 $d$ に対し $v \leftarrow v\cdot\operatorname{clip}\left(\frac{d-d_{stop}}{d_{slow}-d_{stop}},0,1\right)$（既定 $d_{stop}=0.08,\ d_{slow}=0.30$。モードが `RobotCommand.us_stop_dist / us_slow_dist` で上書きできる） | `ultrasonic_speed_limit`, `limited_speed` |
| PC | ロボット間回避 | `avoid_robots` |
| PC | 人の近くの速度制限: 人の外周から 0.30 m 以内では $\lvert v\rvert \le 0.15$ m/s（全モード共通, ツールバーで切替） | `person_speed_limit` |
| PC | バッテリー管理: 4.4 V を 5 s 下回ったロボットを隊形から外し、ドック（`field.yaml` の `docks`）へ退避。4.7 V 超で復帰 | `fleet/battery_manager.py` |
| PC | 優先度調停: E-STOP > 手動 > 同定 > バッテリー退避 > モード | `ControlCore.tick` |

**密な隊形での超音波**: フォーメーションでは隣との隙間 $g = \text{spacing} - 2r_{body}$ に合わせて
$d_{slow} = \operatorname{clip}(g, 0.06, 0.30)$、$d_{stop} = \min(0.08, d_{slow}/2)$、回避の影響範囲も $\operatorname{clip}(g, 0.05, 0.25)$ に縮める。
既定のままだと、間隔 0.25 m の隊形で隣のロボットに反応して減速し続け、8 台の格子・円が完成しなかった（間隔 0.2 m では 30 s 経っても未完成）。
なお円形で間隔が直径の 2 倍未満だと、内側に入り込んだロボットが外へ出られなくなることがある（幾何的な詰まり）。

**フォーメーションの補足**: スロット群の外接矩形（回転中は外接円）がフィールドに収まるように中心をずらす。
到着判定は 3 cm で到着、到着済みは 5 cm を超えるまで到着のまま（ヒステリシス。判定と LED のチャタリング防止）。

## 6. 経路計画（`control/path_planning.py`, `modes/goto.py`）

1. **占有格子**: フィールドを 2 cm のマスに区切り、障害物（赤）・物資（青）・人（緑）の円を「ロボット半径 + 余裕」だけ太らせて塗る。
   太らせておけばロボットを点として扱える（コンフィギュレーション空間）。壁もロボット半径だけ塗る
2. **A\***: 8 近傍、コスト = 移動距離、ヒューリスティック = オクタイル距離 $h = (\Delta x + \Delta y) + (\sqrt2 - 2)\min(\Delta x, \Delta y)$
   （8 近傍での最短距離なので許容的 → 最短経路が保証される）。斜め移動で角をすり抜けない
3. **平滑化**: 見通しの利く（線分上に塞がったマスがない）点まで飛ばして折れ点を減らす
4. **追従**: 折れ線を Pure Pursuit（4.3）でたどり、目的地の 15 cm 手前から極座標フィードバック（2.1）で止まる。
   1 s ごと・経路から 15 cm 外れたとき・目的地が変わったときに計画し直す（人や障害物が動くため）

「目的地へ移動」モードは、クリックした目的地のまわりに格子状の到着位置を作ってハンガリアン法で割り当て、全台がそれぞれ計画した経路で向かう。
ロボット同士は `avoid_robots` で譲り合う（優先度付き時空間計画は今後の課題）。

## 7. 協調物資運搬（`modes/cargo_transport.py`）

1. 物資 $c$ → 目的地 $g$ の向き $u = (g - c)/\lVert g - c\rVert$。物資の後ろ側、距離 $R = r_{cargo} + r_{body} + d_{standoff}$ の円弧上に
   押す位置（スロット）を扇形に並べる（隣どうしの弦が直径 + 1 cm 以上）。スロットの向きはすべて $u$
2. **寄せ**: 物資も障害物に含めた A\* 経路でスロットへ回り込む（物資の前にいるロボットがまっすぐ向かうと逆向きに押すため）
3. **押す**: 全台がスロットに着いたら（4 cm・15° 以内）、スロットを 2 cm 前にずらした参照姿勢を
   Kanayama の追従則（2.2）で $v_r$ = 押す速さ、$\omega_r = 0$ として追う。スロットは物資と一緒に動き、向き $u$ も毎周期計算し直すので、
   物資が曲がりかけても全体で向きを直しながら押せる。前方超音波は物資に反応するので止めない
4. どれかが 10 cm・40° 以上ずれたら寄せに戻る。物資が目的地から `goal_tol` 以内に入ったら停止してチャイム

## 8. 振付（`modes/choreography.py`, `pc/choreo/*.yaml`）

時刻 $t$（`bpm` を書くと拍）ごとのキーフレームに、隊形・間隔・中心・向き・回転速度・LED・ブザーを書く。
書かなかった項目は前のキーフレームのまま。内部ではフォーメーションモード（3 章）を 1 つ持ち、時刻が来たらそのパラメータを書き換えるだけ
（割り当て・回避・到着判定は 3 章そのもの）。時刻は制御周期の $\Delta t$ の積算（テンポ倍率を掛ける）。

```yaml
bpm: 120          # 省略すると t は秒
loop: true
steps:
  - {t: 0,  shape: circle, spacing: 0.30, center: [1.5, 1.0], led: [0, 120, 255, breath]}
  - {t: 16, shape: heart, buzzer: chime}
  - {t: 32}       # 最後の t が全体の長さ
```

## 9. 姿勢推定（`fleet/world_model.py`）

ビジョンは約 50–100 ms 遅れて届く。遅延 $\tau$ の間にロボットは $v\tau$ 進んでいるので、
**観測時刻から現在までの車輪の累積回転角の差分** $\Delta\theta_L, \Delta\theta_R$ を小区間ごとに円弧積分して補償する
（$\Delta s = r(\Delta\theta_L + \Delta\theta_R)/2,\ \Delta\phi = r(\Delta\theta_R - \Delta\theta_L)/b$）。
最新の速度が一定と仮定した外挿より、加減速・旋回の途中で正確（1 m/s² の加速中の 1 s 外挿で誤差 0.5 m → 1 mm）。
テレメトリの時刻（ロボット時計）は、ping/pong の往復のうち RTT 最小の回から推定した時計のずれ
$\delta = t_{robot} - (t_{send} + t_{recv})/2$ で operator の時刻に直す。
さらに指令がロボットに届いて効くまでの $\mathrm{RTT}/2 + 5$ ms（上限 0.1 s）だけ先を予測する。
ビジョンが 0.5 s 以内途切れた場合も同じ方法で推測航法し、それ以上は「姿勢不明」として制御対象から外す。

発展課題: カルマンフィルタ（EKF）でビジョン・エンコーダ・ジャイロを融合すると、ノイズと遅延に一層強くなる。

## 10. 参考文献

1. R. Siegwart, I. Nourbakhsh, D. Scaramuzza, *Introduction to Autonomous Mobile Robots*, 2nd ed., MIT Press, 2011.
2. Y. Kanayama et al., "A stable tracking control method for an autonomous mobile robot," ICRA, 1990.
3. R. C. Coulter, "Implementation of the Pure Pursuit Path Tracking Algorithm," CMU-RI-TR-92-01, 1992.
4. H. W. Kuhn, "The Hungarian method for the assignment problem," 1955.
5. M. A. Lewis, K.-H. Tan, "High precision formation control of mobile robots using virtual structures," 1997.
6. P. E. Hart, N. J. Nilsson, B. Raphael, "A Formal Basis for the Heuristic Determination of Minimum Cost Paths," 1968.
7. P. R. Kalata, "The Tracking Index: A Generalized Parameter for α-β and α-β-γ Target Trackers," 1984.
