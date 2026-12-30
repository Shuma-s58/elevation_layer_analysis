# 平地・障害物の比較箱ひげ図

[実験3　平坦路面の加減速走行](script_ex3/README.md)（`flat_05.zip`）と[実験4　タイル路面の一定速直進](script_ex4/README.md)（`tail_05.zip`）は個別に実行できます。[両実験の比較と解析条件](common/README.md)も参照してください。

実験1・2では、ROS 2 Humbleのrosbag2（SQLite .db3）を3本入力して、平地と50 mm・100 mm障害物の格子内高低差を比較します。ROS 2のPython環境は不要です。

平地データの収録条件と解析設定は[Analysis_conditions.md](Analysis_conditions.md)、格子化や集計に使う数式は[how_to_analysis.md](how_to_analysis.md)、実験1の実行手順は[script_ex1/README.md](script_ex1/README.md)を参照してください。

実験1の追加解析では、[MID-360のデータシートに基づく理論モデルと平地の実測点数を比較](script_ex1/README.md#mid360-model)します。

## 準備

準備と実行のコマンドは、`README.md` があるプロジェクトのルートで実行してください。

    python3 -m pip install -r requirements.txt

## 実行

### 実験1

    python3 script_ex1/analyze_and_plot.py \
      --road /path/to/normal.zip \
      --obstacle50 /path/to/height_50mm.zip \
      --obstacle100 /path/to/height_100mm.zip \
      --output ./comparison_results/ex1

### 実験2

    python3 script_ex2/analyze_and_plot.py \
      --road /path/to/normal.zip \
      --obstacle50 /path/to/height_50mm.zip \
      --obstacle100 /path/to/height_100mm.zip \
      --output ./comparison_results/ex2

### 実験1・2の共通の入出力

各入力はrosbagのZIP、単一の.db3、またはrosbagディレクトリを指定できます。

`analyze_and_plot.py` は出力先（`--output`）に次の3枚だけを保存します。

- `experiment1_experiment2_comparison.png` — 平地と障害物の比較
- `experiment1_height_saturating.png` — 平地の高低差と点数の近似曲線
- `experiment1_points_saturating.png` — 平地の点数の近似曲線

中間CSVやその他の図は一時ディレクトリに作成し、処理終了時に削除します。出力先にある同名の画像は上書きし、それ以外の既存ファイルは保持します。

平地の点群を100フレーム、障害物の各距離を100フレーム抽出します（`--samples`で変更可能）。平地の20個の距離帯（0.30–2.20 m）に観測点のない帯があると近似処理がエラーになります。

障害物bagはそれぞれ、LiDARから障害物前面までの距離が **0.1 → 0.3 → 0.5 → 1.0 → 1.5 → 2.0 m** の順に記録され、区間間のLiDAR受信時刻が5秒超空いている前提です（--pause-gapで変更可能）。この条件に合わない場合は時刻区間をCSVで明示します。時刻は各bagの最初の /livox/lidar メッセージからの秒数です。

    height_mm,distance_mm,start_s,end_s
    50,100,0,60
    50,300,65,125
    ...
    100,2000,325,385

--manifest /path/to/sections.csv を追加してください。区間の両端2秒は除外されます。

## 計算条件

- /livox/lidar のPointCloud2、/tf_static の base_link → livox_frame、/tf の odom → base_link（または /odom）が必要です。
- 格子はodom座標系の一辺0.10 m。各フレームで2点以上入った格子の最大Z−最小Zを使い、箱は25–75パーセンタイル、ひげは5–95パーセンタイルです。
- 平地はLiDAR前方の0.25–2.25 mを抽出し、各距離について格子中心のLiDARからの水平距離±0.10 mで集計します。
- 障害物は前面距離別のROIから、地面と障害物の両方が観測された格子を選びます。平地と障害物の横軸の距離定義・ROIは異なります。
- 点群フレーム名、TFフレーム名、点群XYZのfloat32表現は既存の実験用bagに合わせています。
