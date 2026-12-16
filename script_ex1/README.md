# 平地・障害物の比較箱ひげ図

ROS 2 Humbleのrosbag2（SQLite .db3）を3本入力して、平地と50 mm・100 mm障害物の格子内高低差を比較します。ROS 2のPython環境は不要です。

## 準備

    python3 -m pip install -r requirements.txt

## 実行

    python3 analyze_and_plot.py \
      --road /path/to/flat_road.zip \
      --obstacle50 /path/to/obstacle_50mm.zip \
      --obstacle100 /path/to/obstacle_100mm.zip \
      --output ./comparison_results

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

<a id="mid360-model"></a>
## 追加解析 — MID-360のデータシートに基づく理論モデルとの比較

[比較スクリプト](mid360_datasheet_model/compare_mid360_pitch_models_no_change.py)は平地のrosbagだけを使い、各距離でLiDAR正面の10 cm格子を1つ選びます。点数が0のフレームも含め、同じ格子で実測点数と理論上の期待点数を比較します。

理論モデルはデータシートの垂直視野（−7°〜52°）と測定点数（毎秒20万点）をもとに、10 Hzで1フレームあたり2万本の光線が角度方向に均一に分布すると仮定します。実機の走査パターンを簡略化した近似です。

`script_ex1` ディレクトリから次のコマンドを実行すると、基準姿勢と前後に2°ずつ傾けた場合の比較図（PNG）と集計結果（CSV）を保存します。

    python3 mid360_datasheet_model/compare_mid360_pitch_models_no_change.py \
      /path/to/flat_road.zip --pitch-deg 2 \
      --output ./comparison_results/mid360_datasheet_model
