# bevel-gear-differential-scs0009

約10 cmのホビーロボット用、2自由度ベベルギア差動ネック機構です。2個の Feetech SCS0009 シリアルバスサーボで駆動し、必要可動範囲は **ピッチ ±30°、ヨー ±45°** です。設計の元データは CadQuery のスクリプトです。寸法の単位は mm です。

> A 2-DOF bevel-gear differential neck driven by two Feetech SCS0009 servos. Designed parametrically in CadQuery; jointed assembly and motion checks in SolidCraft.

![rev8](renders_rev8/01_assembly_iso.png)

## 仕様（現行: rev8）

- 駆動段：平歯車 m0.8、入力側 24T：サーボ側 24T（**1:1**）、中心距離 **19.2 mm**、転位なし。
- サーボホーン取り付け：付属の片腕ホーン（ハブ実測 Ø6×H4 mm、腕厚 1.6 mm、ハブ突出 サーボ側 2.0 mm / ギア側 0.4 mm）の腕をハブ中心から **6.3 mm** でカットし、厚さ 4.4 mm の 24T サーボギア裏側のポケットにはめ込み、中央の **M2×6 なべねじ 1 本** でサーボ軸へ共締めします。
- サーボ配置：rev7（直接取り付け）に対してサーボを軸方向内側へ 3.5 mm 移動し、24T サーボギア外端面を入力平歯車外端面（`X_SPUR1 = 15.96 mm`）に一致させています。また中心距離 19.2 mm 上でサーボを `MOTOR_Y = 14.3 mm, MOTOR_Z = -12.81 mm`（鉛直から 48.1°）へ振り、全高を rev7 以下に抑えています。
- 外形寸法：**47.2 × 49.4 × 58.3 mm**（rev7 は 47.2 × 41.6 × 58.4 mm。X は不変、高さは 0.1 mm 短縮）。
- 差動部：ベベルギア 3 個、m1、16T、軸角 90°（すぐばかさ歯車）、圧力角 20°。
- ブッシュ：POM フランジ付きブッシュ 7 個。内径 3、外径 4、全長 4（フランジ含む）、フランジ径 6 × 厚さ 1 mm。
- 座標：X = 左右の入力軸、Y = 前方、Z = 上。3 個のベベルギアの頂点は原点。
- 運動学（1:1 外接平歯車、回転方向反転。左サーボは Z 軸まわりに 180° 回転配置）：
  - 入力軸角 `theta_R = pitch + yaw`、`theta_L = pitch - yaw`
  - 必要可動範囲（pitch ±30° × yaw ±45°）での入力軸角・サーボ角はともに **±75°**（サーボ可動 ±150° に対し余裕 75°）
- ヘッド側性能（SCS0009 6V 定格：ストールトルク 2.3 kgf·cm、無負荷速度 0.1 s/60°）：
  - 入力軸あたりストールトルク：**2.30 kgf·cm**（rev7 の 1.2:1 では 2.76 kgf·cm）
  - 入力軸速度：**0.100 s/60°**（rev7 は 0.120 s/60°）
  - 角度分解能：**0.293°/step**（rev7 は 0.244°/step）

![rev8 サーボ駆動部展開図](renders_rev8/05_drive_horn_exploded.png)

## ディレクトリ構成

| パス | 内容 |
|---|---|
| `neck_diff.py` | 現行 **rev8** の設計スクリプト。環境変数 `NECK_DRIVE` で旧リビジョン（rev7〜rev1）も再生成可能 |
| `neck_diff_rev*.py` | 各リビジョンの保存版スクリプト（rev7〜rev1） |
| `render.py`、`render_rev*.py` | moderngl によるオフスクリーン画像の生成 |
| `model_rev8/` | rev8 の組立 STEP、印刷用 STL（全8種・水密確認済）、検証結果 `check_report.json` |
| `renders_rev8/` | rev8 のレンダリング画像（組立・分解・断面・4隅姿勢・サーボ駆動部展開） |
| `renders_rev7/` | rev7 のレンダリング画像（rev7 の STEP/STL は `NECK_DRIVE=rev7 python neck_diff.py` で再生成可能） |
| `ref/SCS0009.stp` | Feetech SCS0009 ベンダー STEP（権利確認済みとして収録） |
| `bushing/` | POM フランジ付きブッシュのスクリプト、STEP、STL、画像 |
| `servo_horn_gear/` | サーボホーン＋ギア単体検討モデル（片腕ホーン 24T / 20T および丸型ホーン版） |
| `bevel_print/` | 左右入力ギアを 2 部品に分けた、サポートなし 3D プリント向けの単体モデル |
| `solidcraft/` | rev7 ベースのジョイント付き SolidCraft ファイル（`.sc`）、部品別 STEP、姿勢画像、アニメーション、URDF 定義 |

## 環境構築

Python 3.13 で確認しています。

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

画像の生成には OpenGL 3.3 以上が必要です（画面のない Linux では Mesa の llvmpipe を使用）。日本語を含む画像には Noto Sans CJK フォントがあると適切な表示になります（Debian/Ubuntu: `fonts-dejavu-core`、`fonts-noto-cjk`）。

## サーボの参照データ

`ref/SCS0009.stp` には Feetech SCS0009 のベンダー配布 STEP（`SCS009-20230110-S.stp`、SHA-256: `cdaa6e070a9742c7aecc7143849469760238aa589e1045fe844a8c161eb45167`）を収録しています（リポジトリオーナーにより権利確認済み）。クローン直後から追加ダウンロードなしでそのままビルドできます。

- 仕様書（Feetech SCS0009、A/0）：[Seeed Studio 上の PDF](https://files.seeedstudio.com/products/Feetech/SCS0009-Specifications.pdf)、[Feetech 製品ページ](https://www.feetech.cn/6v-23kg-serial-bus-steering-gear_65522)

## 再生成

リポジトリのルートから仮想環境を有効にして実行します。

```bash
python neck_diff.py                 # rev8：STEP、STL、干渉・4隅姿勢・組立経路チェック → model_rev8/
python neck_diff.py --nocheck       # 干渉チェックを省略して出力のみ
python render.py                    # → renders_rev8/

mkdir -p /tmp/neck_check
NECK_OUT=/tmp/neck_check python neck_diff.py   # 収録済み出力を上書きせずに検証

NECK_DRIVE=rev7 python neck_diff.py # rev7 / rev6 / rev5 / rev4 / rev3 / rev2 / n20

python bushing/bushing.py
python bushing/render.py

python servo_horn_gear/servo_horn_gear.py --horn single_arm --teeth 24
python servo_horn_gear/render_single_arm_24T.py

python bevel_print/bevel_print.py   # model_rev7/neck_diff_assembly.step を参照（先に NECK_DRIVE=rev7 で生成）
python bevel_print/render_bevel.py
```

## SolidCraft

ジョイントと動作の確認には SolidCraft（作成時 **0.49.1**、最新版でも利用可）を使います。`solidcraft/` には rev7 ベースのジョイント付き `.sc` モデルと姿勢検証を収録しています。操作方法と姿勢の一覧は [solidcraft/README.md](solidcraft/README.md) を参照してください。

```bash
cd solidcraft
solidcraft-cli run neck_rev7_build_full.json --script-relative --save /tmp/neck_diff_rev7_rebuilt.sc
```

## リビジョン履歴

平歯車の歯数は「入力ベベル側：サーボ側」です。

| リビジョン | 平歯車 | 内容 |
|---|---|---|
| rev3 | 26T:26T | SCS0009 を使用。キャリアアーム（厚さ 2.5 mm）を入力ギアの外側へ移し、分割式の軸受けキャップを採用 |
| rev4 | 26T:26T | アームを 3 mm に変更し、POM フランジ付きブッシュ 7 個を追加。47.2 × 35.5 × 65.2 mm |
| rev5 | 36T:18T | 2:1 減速。ブリッジを上げたため高さが増加。47.2 × 33.4 × 70.0 mm |
| rev6 | 26T:18T | 高さを増やさないようにサーボを入力軸まわりに約 43° 移動。47.2 × 40.9 × 58.4 mm |
| rev7 | 24T:20T | 1.2:1 減速（セレーション直付け）。サーボ可動 ±90°。47.2 × 41.6 × 58.4 mm |
| **rev8** | **24T:24T** | **現行版**。片腕ホーン（6.3 mm カット）＋厚さ 4.4 mm の 24T ギア＋M2×6 中央ねじ 1 本固定を統合。1:1（CD 19.2 mm）、サーボ軸方向 −3.5 mm・振り角 48.1° へ再配置。サーボ可動 ±75°。**47.2 × 49.4 × 58.3 mm** |
| 2026-12-29 | 単体検討 | `servo_horn_gear/`（丸型／片腕 20T・24T）、`bevel_print/`（入力ギア 2 分割・サポートなし印刷向け） |

rev3 より前の rev1（N20 ギアモーター）と rev2（SCS0009 初版）のスクリプトも保存しています。

## 既知の注意点

- サーボ制御では **|pitch| + |yaw| <= 75°** をソフトウェアで制限してください（rev8 の 1:1 駆動ではサーボ角も ±75°、±150° 可動に対し余裕 75°）。
- 片腕ホーンのカット位置（ハブ中心から **6.3 mm**）は、写真から見積もった腕の 1 つ目の穴のすぐ手前です。カット前に実物で穴位置を確認してください。
- 24T サーボギアはベース側面から外へ張り出します。また、サーボをフレームに固定した状態から 24T ギアを軸方向にまっすぐ押し込む経路は軸受けタワー下端にわずかに干渉する（1.29 mm³）ため、ホーンとギアを組んでから取り付けるか、わずかに傾けて差し込んでください。
- 分割ベベル（`bevel_print/`）は rev8 全体モデルにはまだ未統合の単体モデルです。ベベル側のねじ下穴は深さ 1.5 mm、平歯車側の皿穴とブッシュ座ぐりの間の肉厚は 0.15 mm です。
