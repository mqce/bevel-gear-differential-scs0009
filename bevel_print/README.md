# rev7 左右入力ギア（ベベル＋24T平歯車）の印刷向け分割設計

- `bevel_print.py` … 設計スクリプト（パラメータは先頭）。`../venv_cq/bin/python bevel_print.py`
- `render_bevel.py` … レンダリング
- `bevel_part_print.step/.stl` … ベベル部品。背面（大端）を下にして配置済み
- `spur_part_print.step/.stl` … 平歯車＋ハブ部品。平歯車の外側端面を下にして配置済み
- `assembled_rev7_coords.step` … rev7 の組立座標に分割ギアを入れた全体（rev7 の入力ギアは置換）。容量のためリポジトリには未収録で、bevel_print.py の実行で再生成されます。
- `input_gears_assembled_rev7_coords.step` … 分割ギア＋ねじ（簡易形状）のみ
- `check_report.json` … 検証結果
- `renders/` … 画像

左右とも同じ2部品を使います（各2個印刷）。
締結：2本のキー（トルク伝達・位相決め）＋ M2 皿タッピングねじ2本（軸方向の固定）。
ねじは平歯車の外側端面から入れます。かみ合い長さが短いので、M2×8 程度を使い、必要ならねじロック剤を併用してください。
