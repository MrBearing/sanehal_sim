# フェーズ2　仮想車体でのFAST-LIO評価

2026-12-24、[Issue #1](https://github.com/MrBearing/sanehal_sim/issues/1)。
ROS 2 Jazzy、Gazebo Harmonic、amd64、ソフトウェア描画。車体は
[本体の8426d11](https://github.com/MrBearing/sanehal/tree/8426d11556df2f80f88321d1b41140bd8749865c/sanehal_vehicle_description)。
実機への接続は行っていない。

## 再現手順

開発PCでこのリポジトリのルートから実行する。評価用イメージにXvfbを追加し、
各試行で新しいコンテナ、仮想画面、RVizを起動する。Gazeboと乱数生成器のシードは42。
ROSドメイン101、LOCALHOST、Dockerのネットワークなし。出力先は新規ディレクトリとする。

```bash
set -e
evaluation/build.sh
out=$(mktemp -d)
echo "$out"
for mode in legacy baseline hz5 imu range loss ramp; do
  evaluation/run.sh "$mode" "$out/$mode"
done
evaluation/run.sh legacy "$out/legacy_static" 120
evaluation/run.sh baseline "$out/static" 300
evaluation/analyze.sh "$out" legacy baseline hz5 imu range loss ramp legacy_static static > "$out/summary.csv"
cat "$out/summary.csv"
```

各試行の `launch.log`、`run.json`、`world.sdf`、姿勢の `truth.csv` と `lio.csv`、
負荷の `resources.csv`、最終受信地図の `map.pcd` を保存する。
試行はシミュレーション時刻5秒以降、全入力・推定出力・地図と速度指令の購読先が揃ってから開始。
第3引数が正ならその秒数だけ静止する。周回時は[初回試験](slam3d_sim_validation.md)と同じく
2秒静止、0.15 m/sで0.8 m分前進、0.5秒静止、0.4 rad/sで90度分旋回、0.5秒静止。
直進からの4動作を4回行い、最後に2秒静止する。シミュレーション時刻で約45秒。
正解姿勢は評価専用で指令にも推定にも使用しない。

## 比較の条件

- `baseline` は10 Hz、仮想16層、全点同時刻、IMU 200 Hz、無雑音。
  毎秒最新の登録済み点群を5 cmセルにまとめて最大6万点のXYZ地図を配信する。
  `legacy` は上限なしの従来の地図配信。両方式で推定器の内部フィルターは共通。
- `hz5` はスキャンと前処理を5 Hzに変更。`imu` は3軸それぞれに標準偏差
  0.002 rad/s、0.02 m/s²のガウス雑音、`range` は視線方向に標準偏差1 cmのガウス雑音。
  `loss` は5フレームに1回、点群全体を欠落させる。`ramp` は最初の直進区間に
  長さ1.15 m、幅1.8 m、勾配角0.06 radの板を置く。各条件は基準から一つだけ変更した。
- 推定時刻に最も近い正解姿勢を30 ms以内で対応付ける。車体から仮想IMUへの
  取付位置 (−0.080, 0, 0.250) mを車体姿勢で回転して加算する。最初の2秒の
  相対回転の平均と平行移動の平均から `camera_init` → world を一度だけ推定する。
  同じ変換で全推定位置と地図を比較。誤差は3次元。直進・旋回は指令時間で区切る。
- 地図は各点と最も近い有限な直方体表面との距離を測る。壁は四隅と床を除き、
  内面から±40 cm、壁に沿って中心から±4.4 m、高さ0.1–1.9 mの範囲で評価。
  法線方向2 cm刻みで最大頻度の5%以上のプロミネンスを持つピークが8 cm以上離れて
  複数ある壁を重複候補とする。局所的なずれや小さな二重像は見逃しうる。
- 地図が2.5秒、他の必須データが0.5秒を超えて古い場合や、平均受信周期から求めた
  周波数が期待値の±30%を外れた場合は失敗とする。失敗試行は解析対象から除き、原因を別記する。
