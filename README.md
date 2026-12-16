# 平地・障害物の比較箱ひげ図

ROS 2 Humbleのrosbag2（SQLite .db3）を3本入力して、平地と50 mm・100 mm障害物の格子内高低差を比較します。ROS 2のPython環境は不要です。

## 準備

準備と実行のコマンドは、`README.md` があるプロジェクトのルートで実行してください。

    python3 -m pip install -r requirements.txt

## 実行

    python3 script/analyze_and_plot.py \
      --road /path/to/flat_road.zip \
      --obstacle50 /path/to/obstacle_50mm.zip \
      --obstacle100 /path/to/obstacle_100mm.zip \
      --output ./comparison_results

各入力はrosbagのZIP、単一の.db3、またはrosbagディレクトリを指定できます。

主な出力は comparison_results/experiment1_experiment2_comparison.png。再集計用の road/cells.csv、obstacles/cells.csv、集計値 summary_aligned.csv も保存します。平地の点群を100フレーム、障害物の各距離を100フレーム抽出します（--samplesで変更可能）。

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
