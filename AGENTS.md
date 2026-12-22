# cobotta-ros2-driver 開発ルール

> この文書が引用する `docs/development/*.md` は、このリポジトリには無い。ワークスペース共有の
> ルールディレクトリで、一つ上の `../docs/development/` にある。

## 0. このリポジトリの位置づけ（2026-12-20 ユーザー決定）

- DENSO COBOTTA の ROS 2 ドライバ（ros2_control のハードウェアインタフェース）。**Robot Studio が持つ**
  （ロボットの所有は Inou Robot Studio。2026-08-30、`inou-labs/inou-xrd-flattening#7`）。
- Web アプリの機能を ROS 2 から動かす計画（`inou-robot-studio-ros2` の `docs/ros2-backend-plan.md`）で、COBOTTA を
  ROS 経由の経路に載せるために作った（2026-12-20 ユーザー依頼「A で進めて」、ドライバは自前で作る「1」）。
- DENSO の `denso_robot_ros2` を使わない理由：起動のたびに（頼まれなくても）エラーを消し（ClearError）、STO の状態を解除し
  （ResetStoState）、モータを入れる（@SERVO_ON）。「モータとエラーは人が頼んだときだけ」の立場と食い違い、
  手（`HandMoveA` など）と IO の読みの口も無い。b-CAP のクライアントは自前で書く（設計書 §3）。

## 1. 安全

- **実機を動かすコマンドは、ユーザーの明示の指示なしに実行しない。** 確かめは偽の COBOTTA か mock で行う。
  偽物で通ることは実機の確認ではない。
- `docs/development/hardware-safety-rules.md` と `docs/development/human-approval-gates.md` に従う。
- **STO の状態を解除しない（`ResetStoState`）・`ManualReset` と `ExtSpeed` を送らない。** どの経路からも。
- **モータとエラーの解除は、監督ノードから頼まれたときだけ**（2026-12-22 ユーザー決定。それまでは送らなかった）：
  `Motor`・`MotionPreparation`・`ManualResetPreparation`・`ClearError` は、IO のコンポーネントの電源の依頼としてだけ送り、
  接続・起動・指令・停止・回復・終了の道からは送らない。腕のハードウェアが腕の権限を持っている間は送らない（設計書 §2）。
- 受理は到着でも停止でもない。停止と到着は、指令より新しい読みで言う。
- 指令できるのは監督ノード（`inou-robot-studio-ros2` の `inou_arm_supervisor`）を通したものだけにする。
  サービスを足したら、SROS2 の権限（同リポジトリの `security/`）で監督ノードにだけ開く。任意の b-CAP を送る口は作らない。

## 2. 書き方

- `ament_cmake`。C++17。ベンダの語彙（b-CAP の関数・変数名・deg・mm・エラー番号）はこのパッケージに閉じ込め、
  外へは ROS のインタフェースと単位付きの値で出す。
- 物理量は名前か型に単位を持たせる。

## 3. Git・レビュー・検証

- git flow：トピックブランチは `develop` から切り、PR は `develop` へ。`main`・`develop` に直接コミットしない。
- 重要な変更は、実装したエージェントと別のエージェントがレビューする（`skills/hardware-module-review`）。
- CI はハードウェアも認証情報も要らない。何を確かめ、何を確かめていないか、実機で未確認のことは何かを報告する。
- 返答と文書は日本語。
