# SANEHAL Simulator

SANEHAL-2の車体をGazebo Harmonic上で動かし、仮想16層LiDARとIMUでFAST-LIOの3D地図と軌跡を評価します。ROS 2 Jazzyを使います。

[本体リポジトリ](https://github.com/MrBearing/sanehal)から独立したシミュレーション用のワークスペースです。Raspberry Piへの導入は不要です。

## Dockerでの起動

Linuxの開発PCにDocker EngineとCompose v2以降を用意します。実機用ワークスペースの外で実行してください。

```bash
git clone --branch jazzy https://github.com/MrBearing/sanehal_sim.git
cd sanehal_sim
scripts/sim/run.sh --headless
```

初回は外部依存の取得とビルドに時間がかかります。別の端末から同じディレクトリで次のコマンドを実行すると、仮想車体が約0.3 m直進します。

```bash
docker compose -f compose.sim.yaml exec sim sanehal-sim-entrypoint \
  ros2 run sanehal_sim check_sim.py --drive --require-lio
```

`errors: []` が正常終了の目安です。起動した端末でCtrl-Cを押して停止します。GUIを使う場合はX11またはXWaylandとxauthを用意し、`scripts/sim/run.sh --gui` で起動します。別の端末で `scripts/sim/teleop.sh` を実行してください。

実機と同名の速度指令・センサートピックを使うため、Composeでは実行時の外部ネットワークを無効化し、ROSの探索範囲をコンテナ内に限定しています。シミュレーション専用のROSドメインは既定で101です。

## 構成

- [sanehal_sim](sanehal_sim/README.md) に起動手順、操作方法、仮想センサーと検証用トピックの仕様があります。
- [sanehal_slam3d](sanehal_slam3d/) にFAST-LIOの起動設定とRVizの表示設定があります。
- [vehicle.repos](vehicle.repos) で本体のコミットを固定し、車体モデルのパッケージだけをビルドに取り込みます。別途本体をクローンする必要はありません。
- [slam3d_depends.repos](slam3d_depends.repos) にFAST-LIO、Livox ROSドライバー、ikd-Treeのバージョンを記録しています。Livox SDK2は[Dockerfile](docker/sim/Dockerfile)で固定しています。
- [走行試験の記録](docs/slam3d_sim_validation.md) と[今後の評価項目](https://github.com/MrBearing/sanehal/issues/58)を参照してください。

GitHub Actionsではパッケージのビルド、Xacroの展開、単体テストを実行します。GazeboとFAST-LIOの結合試験は上記のDocker手順で実行できます。

[本体のPR #61](https://github.com/MrBearing/sanehal/pull/61) で追加したシミュレーション環境を移行しました。ライセンスは[Apache-2.0](LICENSE)です。
