# 実験4　タイル路面の一定速直進

目標速度0.5 m/sの走行記録 `tail_05.zip` を使い、10 cm格子の路面高低差と点数の距離依存性、1〜2 mのしきい値超過率を調べます。速度0.45〜0.55 m/s、ヨー角速度の絶対値0.10 rad/s以下の最長連続区間（最初の点群から0〜42.500678秒）の426枚から100枚を等間隔に抽出します。

## 単独実行

リポジトリのルートから実行します。ROSの起動は不要です。

~~~bash
python3 -m pip install -r requirements.txt scipy
python3 script_ex4/analyze_experiment4.py --tile ~/elelvation_34/tail_05.zip --output comparison_results/ex4
~~~

出力先に高低差（height）、格子内点数（points）、超過率（exceedance）のPNGとCSV、全フレームの採否を記録した frames.csv を保存します。ZIP内のフォルダ名や .db3 の名前は変更不要です。

## 実験3・4の比較

両方のZIPを指定すると、比較図を含むPNG 4枚とCSV 5件を出力します。

~~~bash
python3 script_ex4/analyze_experiment4.py \
  --flat ~/elelvation_34/flat_05.zip \
  --tile ~/elelvation_34/tail_05.zip \
  --output comparison_results/ex3_ex4
~~~

[共通の解析条件・計算式・グラフの読み方・当時の結果との照合](../common/README.md)も参照してください。
