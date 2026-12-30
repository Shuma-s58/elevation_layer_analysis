# 実験3　平坦路面の加減速走行

目標速度0.5 m/sの走行記録 `flat_05.zip` を使い、10 cm格子の路面高低差と点数の距離依存性、1〜2 mのしきい値超過率を調べます。前進速度が0.05 m/s以上の148枚から100枚を等間隔に抽出します。加減速別の比較には148枚すべてを使います。

## 単独実行

リポジトリのルートから実行します。ROSの起動は不要です。

~~~bash
python3 -m pip install -r requirements.txt scipy
python3 script_ex3/analyze_experiment3.py --flat ~/elelvation_34/flat_05.zip --output comparison_results/ex3
~~~

出力先に高低差（height）、格子内点数（points）、超過率（exceedance）のPNGとCSV、全フレームの採否を記録した frames.csv を保存します。加速・定速・減速別の比較（acceleration）もPNGとCSVに保存します。

## 実験3・4の比較

両方のZIPを指定すると、比較図を含むPNG 4枚とCSV 5件を出力します。

~~~bash
python3 script_ex3/analyze_experiment3.py \
  --flat ~/elelvation_34/flat_05.zip \
  --tile ~/elelvation_34/tail_05.zip \
  --output comparison_results/ex3_ex4
~~~

[共通の解析条件・計算式・グラフの読み方・当時の結果との照合](../common/README.md)も参照してください。
