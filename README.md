# cobotta-ros2-driver

DENSO COBOTTA の ROS 2（Jazzy）ドライバ。Inou Robot Studio が持つ。

- 腕の軌道（b-CAP の slave mode）・手（電動ハンド）・IO・状態を、監督ノード（`inou-robot-studio-ros2` の
  `inou_arm_supervisor`）からだけ受ける。
- **モータは入れない・エラーは消さない・STO の状態は解除しない**（ペンダントで人が行う）。
- [`cobotta_driver`](cobotta_driver/README.md)：ros2_control のハードウェアインタフェース。腕（`cobotta_driver/CobottaSystem`）と
  手（`cobotta_driver/CobottaHand`）と IO・状態（`cobotta_driver/CobottaIo`）。
- [`cobotta_controllers`](cobotta_controllers/README.md)：手のサービスと腕の保持・再開のサービス（`CobottaController`）、IO のサービスと
  状態のトピック（`CobottaIoController`）を GPIO へ中継するコントローラ。
- `cobotta_msgs`：そのサービスとメッセージ。
- [`cobotta_bringup`](cobotta_bringup/README.md)：設定ファイルから ros2_control の記述を作り、ドライバとコントローラを起動する launch。
- 設計：[`docs/cobotta-driver-design.md`](docs/cobotta-driver-design.md)
- 規約：[AGENTS.md](AGENTS.md)

> **作り始めたところ。実機ではまだ一度も動かしていない。**
