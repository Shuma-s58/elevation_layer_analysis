# elevation_layer_analysis の解析方法

この文書は、[elevation_layer_analysis](https://github.com/Shuma-s58/elevation_layer_analysis) の実験1（平地）と実験2（50 mm・100 mm障害物）の解析コードに基づき、入力、格子化、集計、グラフ化に使用する数式と実装上の仮定を整理したものです。説明対象はリポジトリの main ブランチにある script_ex1 のコードです。script_ex2 内の対応する4つのPythonファイルは、確認時点では script_ex1 と同じblob SHAでした。

## 1. 入力と前提

- 入力は平地・50 mm障害物・100 mm障害物の3つのROS 2 rosbag2です。ZIP、単一のSQLite .db3ファイル、bagディレクトリを受け付けます。
- 必要なデータは、/livox/lidar の PointCloud2、/tf_static の base_link → livox_frame、および /tf の odom → base_link（条件によっては /odometry/filtered または /odom）です。
- PointCloud2 の XYZ はfloat32、フレーム名は livox_frame として処理します。各点群のヘッダ時刻に最も近い姿勢を使用し、その時刻差が0.2秒を超えるとエラーにします。点群中の各点の取得時刻による補正は行いません。
- 平地では既定でbag全体から等間隔に最大100フレーム、障害物では距離条件ごとに最大100フレームを抽出します。障害物条件では区間の前後2秒を除きます。

障害物bagはそれぞれ前面距離 **0.1 → 0.3 → 0.5 → 1.0 → 1.5 → 2.0 m** の順に収録し、隣接区間のLiDAR受信時刻が既定で5秒超空いていることを仮定します。区間を検出できない場合は、各bagの最初のLiDAR受信時刻からの秒数で条件を指定するCSV（height_mm,distance_mm,start_s,end_s）を渡します。

参照：[README](https://github.com/Shuma-s58/elevation_layer_analysis/blob/main/README.md)、[実行入口](https://github.com/Shuma-s58/elevation_layer_analysis/blob/main/script_ex1/analyze_and_plot.py)、[bagの読み込み](https://github.com/Shuma-s58/elevation_layer_analysis/blob/main/script_ex1/analyze_experiment2.py)

## 2. 座標変換と格子内高低差

LiDAR座標系の点 p_s を、静的TFと最近傍のロボット姿勢で base_link、odom 座標系へ変換します。

~~~text
p_b = R_bs p_s + t_bs
p_o = R_ob p_b + t_ob
~~~

R は回転行列、t は並進ベクトルです。odom 座標系のXYを一辺 g = 0.10 m の格子へ割り当てます。

~~~text
i = floor(x_o / g),  j = floor(y_o / g)
~~~

同一フレーム・同一格子 C_ij に2点以上あるときだけ有効格子とし、次を計算します。

~~~text
D_ij = max_{k∈C_ij}(z_k) − min_{k∈C_ij}(z_k)   [m]
N_ij = |C_ij|                                     [点]
~~~

D は格子内高低差、N は格子内観測点数です。最大値・最小値は変換後の odom 座標系のZから得ます。各フレームで計算しており、異なるフレームの点を同一格子に蓄積してから高低差を出す処理ではありません。

参照：[格子内の最大最小差と点数](https://github.com/Shuma-s58/elevation_layer_analysis/blob/main/script_ex1/analyze_experiment2.py#L151-L163)

## 3. 実験1：平地の抽出

点群をLiDARからbase_linkへ変換した後、非有限値とLiDAR原点から0.1 m以内の点を除きます。base_linkで x∈[−0.3,0.6] m、|y|≤0.3 m のロボット占有領域も除外します。

LiDAR位置を (x_s,y_s) として、各点の前方成分 dx = x_b − x_s、横方向成分 side = y_b − y_s、水平距離 r = √(dx² + side²) を定義します。対象点は次の条件を満たすものです。

~~~text
dx > 0,  |side| ≤ dx,  0.25 ≤ r < 2.25 m
−0.20 ≤ z_b ≤ 0.06 m
~~~

有効格子の中心をodomからbase_linkへ戻し、その中心とLiDAR位置とのXY水平距離を「格子中心距離」として記録します。この処理では、**距離帯を選ぶ前の点群ROI**は上記の r で判定し、**距離帯の割当て**は格子中心距離で判定します。

参照：[平地点群の抽出と格子中心距離](https://github.com/Shuma-s58/elevation_layer_analysis/blob/main/script_ex1/analyze_experiment1.py#L17-L69)

## 4. 実験1：距離帯ごとの統計と近似

平地の近似グラフでは、格子中心距離を20個の幅0.10 mの区間に分類します。区間は [0.25,0.35), [0.35,0.45), …, [2.15,2.25) m、描画する横座標 d は各区間の中点 0.30, 0.40, …, 2.20 m です。

各区間に含まれる格子の D（mmへ換算）と N（点）について、それぞれ中央値および95パーセンタイルを求めます。したがって95パーセンタイルは、その距離帯の**有効格子を集めた分布**に対する値です。20区間のいずれかに有効格子がない場合は、近似曲線を生成せずエラーにします。

4つの系列（Dの中央値、Dの95パーセンタイル、Nの中央値、Nの95パーセンタイル）を独立に次の経験式へ近似します。

~~~text
ŷ(d) = c + a exp[−λ(d − 0.30)]
~~~

c は水平漸近値、a は距離とともに減る成分、λ は減衰率（1/m）です。コードは λ を0.02～20の範囲に対数間隔で12000候補試し、各候補に対して a と c を最小二乗で求めます。負の a や c は境界値の0に補正し、20区間に対する残差平方和が最小の候補を選びます。**各距離帯は等重み**であり、帯ごとの格子数による重み付けはしません。

~~~text
SSE = Σ_i (y_i − ŷ(d_i))²
R² = 1 − SSE / Σ_i (y_i − ȳ)²
RMSE = √(SSE / 20)
~~~

グラフに記載される係数とR²は入力bagごとに再推定されます。この指数式は観測結果の記述用であり、LiDARの走査方式、距離依存の点密度、測距誤差から導出した物理式ではありません。曲線を解釈する範囲は観測した d=0.30～2.20 m です。

参照：[距離帯と統計量](https://github.com/Shuma-s58/elevation_layer_analysis/blob/main/script_ex1/plot_experiment1.py#L193-L219)、[最小二乗の探索と適合度](https://github.com/Shuma-s58/elevation_layer_analysis/blob/main/script_ex1/plot_experiment1.py#L288-L327)

## 5. 実験2：障害物のROIと混合格子

横軸の距離 d はLiDARから**障害物前面**までの距離です。障害物の設定高さを H とし、障害物の幅0.30 m、奥行0.20 m、境界余白0.05 mを既定のROI設定として使用します。近傍の路面ROIは、障害物幅から横へ離れた点を使います。ロボット占有領域、前方セクタ、高さ制限なども適用します。

同一フレームの路面ROI内の高さの中央値を z_g とします。障害物ROIの格子に対し、次の両条件を満たす場合を「路面と障害物の両方が含まれる格子」（mixed cell）とします。H はメートル単位で扱います。

~~~text
障害物側の点がある：∃k, z_b,k > z_g + max(0.015 m, 0.35 H)
路面側の点がある：  ∃l, z_b,l < z_g + 0.015 m
~~~

この2つの判定はbase_link座標系のZで行い、mixed cellの高低差 D はodom座標系へ変換した後のZで計算します。路面ROIに有効格子がないフレームは、この判定から除外されます。これらの閾値はコード上の分類規則であり、センサ誤差の確率分布から推定した閾値ではありません。

参照：[路面・障害物ROI](https://github.com/Shuma-s58/elevation_layer_analysis/blob/main/script_ex1/analyze_experiment2.py#L193-L204)、[混合格子判定](https://github.com/Shuma-s58/elevation_layer_analysis/blob/main/script_ex1/analyze_experiment2.py#L208-L223)

## 6. 比較箱ひげ図

比較図の平地系列は、表示距離 d∈{0.1,0.3,0.5,1.0,1.5,2.0} m のそれぞれについて、格子中心距離が [d−0.10,d+0.10) m に入る平地格子の D を集めます。障害物系列は、各障害物前面距離 d に対応するmixed cellの D を集めます。

~~~text
箱：第25～75パーセンタイル
中央線：中央値
ひげ：第5～95パーセンタイル
~~~

0.1 mの平地側など、条件に該当する格子がない位置には箱を描きません。横位置をそろえて表示していますが、**平地は格子中心距離、障害物は前面距離**であり、抽出ROIも異なります。両系列を同一地点での対応測定として扱わないでください。

参照：[比較箱ひげ図](https://github.com/Shuma-s58/elevation_layer_analysis/blob/main/script_ex1/plot_experiment1.py#L20-L85)、[平地の再集計](https://github.com/Shuma-s58/elevation_layer_analysis/blob/main/script_ex1/plot_experiment1.py#L89-L135)

## 7. 結果を解釈する際の注意

1. D の増加にはセンサの測距ばらつきのほか、路面勾配、格子境界、姿勢推定誤差、混合格子などが寄与し得ます。D をそのままセンサ単体の誤差とみなすことはできません。
2. 格子の集計値は、複数のフレームで観測された格子を含みます。時間的に相関した観測を独立な試行とみなす推論や信頼区間の計算は、このコードでは行っていません。
3. N の距離依存の指数近似は経験式です。センサ仕様から期待点数を理論的に予測した値との比較ではありません。
4. 点群は各フレームで単一の最近傍姿勢を使って変換します。走行中の点ごとの動き補正を行う場合には別の処理が必要です。
5. 設定値やフレーム名は既定の実験環境向けです。別のLiDAR・取り付け姿勢・bagではROI、TF、時刻差、格子寸法を確認してください。

## 8. 実行例と出力

リポジトリのルートから、次のように実行します。

~~~bash
python3 -m pip install -r requirements.txt
python3 script_ex1/analyze_and_plot.py \
  --road /path/to/normal.zip \
  --obstacle50 /path/to/height_50mm.zip \
  --obstacle100 /path/to/height_100mm.zip \
  --output ./comparison_results/ex1
~~~

現在の実行入口は、最終的に比較箱ひげ図（experiment1_experiment2_comparison.png）、平地の高低差と点数の2段近似図（experiment1_height_saturating.png）、平地の観測点数近似図（experiment1_points_saturating.png）の**3枚**を出力先へコピーします。途中で作るCSVとその他の図は一時ディレクトリで作成され、終了時に削除されます。実測から係数・統計量を後で再検討する場合は、中間CSVを残すよう実行コードを変更する必要があります。

参照：[ルートREADME](https://github.com/Shuma-s58/elevation_layer_analysis/blob/main/README.md)、[出力ファイルの選択](https://github.com/Shuma-s58/elevation_layer_analysis/blob/main/script_ex1/analyze_and_plot.py#L51-L76)
