# SANEHAL Simulator

SANEHAL-2の車体をGazebo Harmonic上で動かし、仮想16層LiDARとIMUでFAST-LIOの3D地図と軌跡を評価します。ROS 2 Jazzyを使います。

開発PCでは[本体リポジトリ](https://github.com/MrBearing/sanehal)と同じワークスペースの
`src` に配置します。Gitの履歴とCIはリポジトリごとに管理します。Raspberry Piには本体だけを配置してください。

## 開発PCでの配置と起動

Linuxの開発PCにDocker Engine、BuildKit、`additional_contexts` に対応したDocker Composeを用意します。

[sim_workspace.repos](sim_workspace.repos) を使うと、`vcstool` で本体とシミュレーターの
`jazzy` ブランチをまとめて取得できます。既存のワークスペースでも同じコマンドを使えます。
`--skip-existing` は取得済みのリポジトリのブランチや作業ファイルを変更しません。

```bash
mkdir -p ~/ws_sanehal/src
cd ~/ws_sanehal
vcs import --skip-existing src \
  --input https://raw.githubusercontent.com/MrBearing/sanehal_sim/jazzy/sim_workspace.repos
cd src/sanehal_sim
scripts/sim/run.sh --headless
```

シミュレーターだけをDockerで使う場合は、`vcstool` なしで起動できます。

```bash
mkdir -p ~/ws_sanehal/src
cd ~/ws_sanehal/src
git clone --branch jazzy https://github.com/MrBearing/sanehal_sim.git
cd sanehal_sim
scripts/sim/run.sh --headless
```

`run.sh` は隣の `../sanehal/sanehal_vehicle_description` を検出し、そのパッケージだけを追加のビルドコンテキストとして渡します。ローカルでURDFを変更した後は、再度 `run.sh` を実行してください。
本体がない場合は [vehicle.repos](vehicle.repos) の固定コミットから車体モデルを取得できます。
本体の旧版に `sanehal_sim` や `sanehal_slam3d` が残っている場合は、先に本体を更新してください。
同名の車体モデルを `src/sanehal_vehicle_description` に重複配置しないでください。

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
- [compose.sim.workspace.yaml](compose.sim.workspace.yaml) で隣の車体モデルを指定します。固定版を使う場合は `docker compose -f compose.sim.yaml up --build` で起動します。
- [slam3d_depends.repos](slam3d_depends.repos) にFAST-LIO、Livox ROSドライバー、ikd-Treeのバージョンを記録しています。Livox SDK2は[Dockerfile](docker/sim/Dockerfile)で固定しています。
- [走行試験の記録](docs/slam3d_sim_validation.md) と[フェーズ2の比較結果と再現手順](docs/phase2.md)を参照してください。

GitHub Actionsではパッケージのビルド、Xacroの展開、単体テストを実行します。GazeboとFAST-LIOの結合試験は上記のDocker手順で実行できます。

[本体のPR #61](https://github.com/MrBearing/sanehal/pull/61) で追加したシミュレーション環境を移行しました。ライセンスは[Apache-2.0](LICENSE)です。
