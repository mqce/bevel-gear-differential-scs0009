# bevel-gear-differential-scs0009

約10 cmのホビーロボット用、2自由度ベベルギア差動ネック機構です。2個の Feetech SCS0009 シリアルバスサーボで駆動し、必要可動範囲は **ピッチ ±30°、ヨー ±45°** です。設計の元データは CadQuery のスクリプトです。寸法の単位は mm です。

> A 2-DOF bevel-gear differential neck driven by two Feetech SCS0009 servos. Designed parametrically in CadQuery; jointed assembly and motion checks in SolidCraft.

![rev15](renders_rev15/01_assembly_iso.png)

![rev15 正面](renders_rev15/07_front.png)
![rev15 側面](renders_rev15/08_side.png)

## 仕様（現行: rev15）

- 駆動段：平歯車 m0.8、入力側 24T：サーボ側 24T（**1:1**）、中心距離 **19.2 mm**、転位なし。入力側平歯車の歯幅は **4.6 mm**。厚さ **4.4 mm** のサーボギアと外端面（`X_SPUR1 = 15.96 mm`）を揃えており、噛み合い幅はサーボギア全幅の **4.4 mm** です。
- サーボホーン取り付け：付属の片腕ホーン（ハブ実測 Ø6×H4 mm、腕厚 1.6 mm、ハブ突出 サーボ側 2.0 mm / ギア側 0.4 mm）の腕をハブ中心から **6.3 mm** でカットし、厚さ 4.4 mm の 24T サーボギア裏側のポケットにはめ込み、中央の **M2×6 なべねじ 1 本** でサーボ軸へ共締めします。rev14 ではハブ用円筒ポケットを腕溝から **1.0 mm**（rev13 までは 0.5 mm）の深さにし、ねじ頭側の座ぐりを廃止しました（ねじ頭はギア外面から 1.4 mm 突出、スプラインへのねじ掛かり 2.5 mm）。
- サーボ配置：Feetech SCS0009 2 台を左右対称に配置。軸位置は `MOTOR_Y = 8.5 mm, MOTOR_Z = -17.22 mm`（鉛直から 26.3°）です。2 台の間に厚さ **4.5 mm** の中央リブがあり、サーボ側面とリブの隙間は片側 **0.2 mm** です。サーボ後端と反対側サーボギアの隙間は **0.56 mm** です。
- 外形寸法：**47.2 × 37.8 × 67.2 mm**。ヘッドプレートを 4 mm にしたため、rev14 より 2 mm 高くなっています。
- 差動部：ベベルギア 3 個、すべて m1、**20T**（**1:1** 差動）、軸角 90°（すぐばかさ歯車）、圧力角 20°。歯幅 `FACE_W = 4.0 mm`、外径 **21.41 mm**、コーン頂点から背面までの距離 **10.842 mm**。
- 出力軸：出力ベベルと **Ø14 mm** の軸を一体にした印刷部品です。キャップ内は円柱のまま回転し、軸先端は円柱に内接する四角（一辺 **9.90 mm**）です。ヘッドプレートの四角穴（一辺 **10.10 mm**）にはまり、回転を伝えます。出力側の POM ブッシュは使いません。キャップの軸穴は **Ø14.3 mm** です。
- スラストワッシャー：出力ギアのハブとキャップの間に、厚さ **0.5 mm**、内径 **14.4 mm**、外径 **17.0 mm** のワッシャーを 1 枚挟みます。軸方向の遊びは **0.10 mm** です。
- ブッシュ：入力側の POM フランジ付きブッシュ 6 個。内径 3、外径 4、全長 4（フランジ含む）、フランジ径 6 × 厚さ 1 mm。
- 入力ギア（rev14）：ベベル背面の円（Ø18.16）を平歯車上面まで延長し、45° 面取りで隙間を埋めて、平歯車面を下・ベベルを上にしてサポートなしで印刷できる形状にしました。ブッシュ穴 **Ø4.20**（rev13 までは 4.05）、両端の座ぐり **Ø6.45 × 深さ 1.05 mm**（rev13 までは Ø6.2 × 1.0）。
- 座標：X = 左右の入力軸、Y = 前方、Z = 上。3 個のベベルギアの頂点は原点。
- 運動学（1:1 外接平歯車、回転方向反転。左サーボは Z 軸まわりに 180° 回転配置）：
  - 入力軸角 `theta_R = pitch + yaw`、`theta_L = pitch - yaw`
  - 必要可動範囲（pitch ±30° × yaw ±45°）での入力軸角・サーボ角はともに **±75°**（サーボ可動 ±150° に対し余裕 75°）
- ヘッド側性能（SCS0009 6V 定格：ストールトルク 2.3 kgf·cm、無負荷速度 0.1 s/60°）：
  - 入力軸あたりストールトルク：**2.30 kgf·cm**（rev7 の 1.2:1 では 2.76 kgf·cm）
  - 入力軸速度：**0.100 s/60°**（rev7 は 0.120 s/60°）
  - 角度分解能：**0.293°/step**（rev7 は 0.244°/step）

### 分割ベースと締結部品

ベースは独立した 4 部品で、位置決めピン 2 本とねじで組み立てます。

| 部品 | 数量 | 内容 |
|---|---|---|
| 底板（`bottom_plate`） | 1 | 47.2 × 33.9 × 厚さ 3 mm の単純な平板。ねじ穴・座ぐり、支柱用の切り欠き、位置決めピン穴、ケーブル用スロット、本体取り付け穴のみ |
| サーボブラケット（`servo_bracket`） | 1 | 2 台分のサーボ保持枠と中央リブを一体化した部品 |
| 支柱（`tower_x2`） | 2 | 左右同一形状。軸キャップを一体化し、上部に Ø3 mm の貫通穴があります。タブを底板の切り欠きに差し込み、裏面から締結 |
| 位置決めピン（`locating_pin_x2`） | 2 | Ø3 × 6 mm。印刷品または Ø3 mm シャフトの端材を使用 |

ねじはすべて **M2 なべねじ** で、合計 **M2×6 が 12 本、M2×8 が 4 本** です。印刷部品へは Ø1.6 mm の下穴に直接ねじ込みます（サーボホーン中央のねじはサーボ軸に固定）。底板裏側のねじは座ぐりに収まり、下面から突き出しません。

| 使用箇所 | ねじ | 本数 |
|---|---|---|
| サーボブラケット → 底板（裏面から） | M2×6 | 4 |
| サーボ取り付け耳 → サーボブラケット | M2×6 | 4 |
| ブリッジキャップ | M2×6 | 2 |
| サーボホーン中央 | M2×6 | 2 |
| 支柱 → 底板（裏面から、各 2 本） | M2×8 | 4 |

### 組み立て順

1. 入力側の POM ブッシュを取り付け、Ø3 mm の入力軸を通さない状態で差動モジュールを組み立てます。出力ギアは軸と一体なので、窓から降ろしたあと、ハブの上にスラストワッシャーを置き、軸にブリッジキャップを通してねじ止めし、四角い軸端にヘッドプレートをはめます。
2. サーボブラケットにサーボ 2 台を取り付け、片腕ホーンとサーボギアをサーボ軸に固定します。
3. 底板に左右の支柱を立て、裏面からねじで固定します。
4. 位置決めピンで位置を合わせ、サーボを取り付けたブラケットを上から底板に降ろして、裏面からねじで固定します。
5. 差動モジュールを上から左右の支柱の間へ降ろします。
6. 入力ギアの位置を手で合わせながら、外側から Ø3 mm の入力軸を支柱と差動モジュールに通します。

![rev15 ベース分解図](renders_rev15/03_base_split_exploded.png)
![rev15 サーボと中央リブ](renders_rev15/06_servos_and_rib.png)
![rev15 入力ギア断面](renders_rev15/09_section_input_gear_bushings.png)

### 検証結果

[model_rev15/check_report.json](model_rev15/check_report.json) に記録しています。

- 中立姿勢と 4 隅（ピッチ ±30° × ヨー ±45°、サーボ ±75°）で、予期しない干渉はゼロです。
- ピッチ −60°〜+60° の確認姿勢で干渉はありません。
- 組み立て経路 17 通りすべてで干渉はありません。
- 書き出した STEP を再読み込みし、有効な形状（34 ソリッド）であることを確認しています。
- 印刷用 STL は 11 種すべて水密（閉じた形状）です。

## ディレクトリ構成

| パス | 内容 |
|---|---|
| `neck_diff.py` | 現行 **rev15** の設計スクリプト。環境変数 `NECK_DRIVE` で旧リビジョン（rev14〜rev1）も再生成可能 |
| `neck_diff_rev*.py` | 各リビジョンの保存版スクリプト（rev14〜rev1） |
| `render.py`、`render_rev*.py` | moderngl によるオフスクリーン画像の生成 |
| `model_rev15/` | rev15 の組立 STEP、印刷用 STL（全11種・水密確認済）、検証結果 `check_report.json` |
| `renders_rev15/` | rev15 のレンダリング画像（rev14 と同じ構成＋入力ギアとブッシュの断面） |
| `model_rev14/` | rev14 の組立 STEP、印刷用 STL（全10種・水密確認済）、検証結果 `check_report.json` |
| `renders_rev14/` | rev14 のレンダリング画像（rev13 と同じ構成＋入力ギアとブッシュの断面） |
| `print_gears/` | 試し印刷で確認した入力ギア v3（印刷向き：平歯車面が下）とサーボ側ギア v3 の単体 STEP/STL、断面画像 |
| `model_rev13/` | rev13 の組立 STEP、印刷用 STL（全10種・水密確認済）、検証結果 `check_report.json` |
| `renders_rev13/` | rev13 のレンダリング画像（組立・分解・ベース分解・断面・姿勢・サーボと中央リブ・正面・側面） |
| `model_rev12/` | rev12 の組立 STEP、印刷用 STL（全11種・水密確認済）、検証結果 `check_report.json` |
| `renders_rev12/` | rev12 のレンダリング画像（組立・分解・ベース分解・断面・姿勢・サーボと中央リブ・正面・側面） |
| `renders_rev9/`、`renders_rev10/`、`renders_rev11/` | rev9〜rev11 のレンダリング画像（各リビジョンの STEP/STL は `NECK_DRIVE` を指定して再生成可能） |
| `model_rev8/` | rev8 の組立 STEP、印刷用 STL（全8種・水密確認済）、検証結果 `check_report.json` |
| `renders_rev8/` | rev8 のレンダリング画像（組立・分解・断面・4隅姿勢・サーボ駆動部展開） |
| `renders_rev7/` | rev7 のレンダリング画像（rev7 の STEP/STL は `NECK_DRIVE=rev7 python neck_diff.py` で再生成可能） |
| `ref/SCS0009.stp` | Feetech SCS0009 ベンダー STEP（権利確認済みとして収録） |
| `bushing/` | POM フランジ付きブッシュのスクリプト、STEP、STL、画像 |
| `servo_horn_gear/` | サーボホーン＋ギア単体検討モデル（片腕ホーン 24T / 20T および丸型ホーン版） |
| `bevel_print/` | rev7 の左右入力ギアを 2 部品に分けた、サポートなし 3D プリント向けの単体モデル |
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
python neck_diff.py                 # rev15（既定）：STEP、STL、干渉・4隅姿勢・組立経路チェック → model_rev15/
python neck_diff.py --nocheck       # 干渉チェックを省略して出力のみ
python render.py                    # → renders_rev15/

mkdir -p /tmp/neck_check
NECK_OUT=/tmp/neck_check python neck_diff.py   # 収録済み出力を上書きせずに検証

# NECK_DRIVE に指定できる値：rev15 / rev14 / rev13 / rev12 / rev11 / rev10 / rev9 / rev8 / rev7 / rev6 / rev5 / rev4 / rev3 / rev2 / n20
# n20 は rev1（rev2 は scs0009 でも指定可能）。既定の出力先は各リビジョンの model_rev* です。
NECK_DRIVE=rev15 python neck_diff.py  # neck_diff.py（現行版）
NECK_DRIVE=rev14 python neck_diff.py  # neck_diff_rev14.py → model_rev14/
NECK_DRIVE=rev13 python neck_diff.py  # neck_diff_rev13.py → model_rev13/
NECK_DRIVE=rev12 python neck_diff.py  # neck_diff_rev12.py → model_rev12/
NECK_DRIVE=rev11 python neck_diff.py  # neck_diff_rev11.py → model_rev11/
NECK_DRIVE=rev10 python neck_diff.py  # neck_diff_rev10.py → model_rev10/
NECK_DRIVE=rev9  python neck_diff.py  # neck_diff_rev9.py  → model_rev9/
NECK_DRIVE=rev8  python neck_diff.py  # neck_diff_rev8.py  → model_rev8/
NECK_DRIVE=rev7  python neck_diff.py  # rev6 / rev5 / rev4 / rev3 / rev2 / n20 も同様

python render_rev14.py              # 旧リビジョンの画像生成（render_rev8.py 〜 render_rev14.py なども同様）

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
| rev8 | 24T:24T | 片腕ホーン（6.3 mm カット）＋厚さ 4.4 mm の 24T ギア＋M2×6 中央ねじ 1 本固定を統合。1:1（CD 19.2 mm）、サーボ軸方向 −3.5 mm・振り角 48.1° へ再配置。サーボ可動 ±75°。47.2 × 49.4 × 58.3 mm |
| 2026-12-29 | 単体検討 | `servo_horn_gear/`（丸型／片腕 20T・24T）、`bevel_print/`（入力ギア 2 分割・サポートなし印刷向け） |
| rev9 | 24T:24T | 2 台のサーボを 2.5 mm 厚の中央リブを挟んで接近配置。ベースを底板・サーボブラケット・支柱 2 本の 4 部品に分割。47.2 × 35.7 × 63.7 mm |
| rev10 | 24T:24T | 入力側の従来の円筒ハブ部分も平歯車にして歯幅を 7.13 mm に拡大。サーボを軸方向に 2 mm 内側へ移動し、噛み合い幅 3.9 mm。サーボ軸は中心から 8.5 mm、中央リブ厚さ 4.5 mm。47.2 × 37.8 × 63.2 mm |
| rev11 | 24T:24T | サーボをさらに 0.5 mm 内側へ移動し、サーボギア外端面を入力平歯車と一致させて噛み合い幅 4.4 mm。ブラケット固定ねじの位置を修正。47.2 × 37.8 × 63.2 mm |
| rev12 | 24T:24T | ベベルギア 3 個を 16T から 20T（m1）に拡大。入力平歯車の歯幅を 4.6 mm に縮小（噛み合い幅 4.4 mm を維持）。47.2 × 37.8 × 65.2 mm |
| rev13 | 24T:24T | 軸キャップを支柱と一体化し、キャップ固定用のねじ穴を廃止。入力軸は外側から Ø3 mm の貫通穴に通す。47.2 × 37.8 × 65.2 mm |
| rev14 | 24T:24T | 試し印刷の結果を反映。入力ギアのベベル・平歯車間を埋めてサポートなし印刷に対応、ブッシュ穴 Ø4.20・座ぐり Ø6.45×1.05。サーボギアのハブポケットを深くし、ねじ頭座ぐりを廃止。47.2 × 37.8 × 65.2 mm |
| **rev15** | **24T:24T** | **現行版**。rev14 の入力ギア形状を残し、出力ベベルと Ø14 mm 軸を一体化。軸先端は円柱に内接する四角で、厚さ 4 mm のヘッドプレートに接続。出力ブッシュをやめ、0.5 mm のスラストワッシャーを追加。**47.2 × 37.8 × 67.2 mm** |

rev3 より前の rev1（N20 ギアモーター）と rev2（SCS0009 初版）のスクリプトも保存しています。

## 既知の注意点

- 支柱の軸穴は Ø3 mm の貫通穴で、抜け止めはありません。穴と軸の実際の寸法によっては、入力軸が左右にずれることがあります。
- 入力軸を通すまでは左右の入力ギアを支えるものがないため、手で位置を合わせながら軸を通してください。
- 各入力ギア内の長さ 4 mm の POM ブッシュ 2 個は、軸方向の隙間が **0.08 mm**（rev14）しかありません。2 個とも奥まで完全に圧入してください。
- 出力ギアが通る窓の側壁は厚さ **約 1.5 mm** と薄めです（ブリッジキャップとねじで補強しています）。
- サーボ制御では **|pitch| + |yaw| <= 75°** をソフトウェアで制限してください（rev15 の 1:1 駆動では入力軸・サーボとも ±75°、サーボの ±150° 可動に対し余裕 75°）。ピッチ ±60° までの干渉確認は機械的な干渉のみを確認したもので、この制御制限は引き続き適用されます。
- 入力ギアはベベルと平歯車を一体化した一体部品です。rev14 の形状は、平歯車面を下・ベベルを上にしてサポートなしで印刷できることを試し印刷で確認済みです。rev15 でも同じ入力ギアです。
- 出力軸の四角は回転を止めますが、ヘッドプレートが上へ抜けることは止めません。載せるヘッド側でプレートを押さえてください。
- 出力軸は印刷した樹脂同士で回転します。キャップの Ø14.3 mm 穴は、印刷後に軸が回るまで仕上げてください。
- サーボギアの中央ねじは M2×6 のままだとスプラインへの掛かりが 2.5 mm です。締結が弱い場合は M2×8 を検討してください。
- 片腕ホーンのカット位置（ハブ中心から **6.3 mm**）は、写真から見積もった腕の 1 つ目の穴のすぐ手前です。カット前に実物で穴位置を確認してください。
- 分割ベベル（`bevel_print/`）は rev7 ベースの単体モデルで、rev15 全体モデルには未統合です。ベベル側のねじ下穴は深さ 1.5 mm、平歯車側の皿穴とブッシュ座ぐりの間の肉厚は 0.15 mm です。
