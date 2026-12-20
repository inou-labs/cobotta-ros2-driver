# cobotta-ros2-driver

DENSO COBOTTA の ROS 2（Jazzy）ドライバ。Inou Robot Studio が持つ。

- 腕の軌道（b-CAP の slave mode）・手（電動ハンド）・IO・状態を、監督ノード（`inou-robot-studio-ros2` の
  `inou_arm_supervisor`）からだけ受ける。
- **モータは入れない・エラーは消さない・STO の状態は解除しない**（ペンダントで人が行う）。
- [`cobotta_driver`](cobotta_driver/README.md)：ros2_control のハードウェアインタフェース（`cobotta_driver/CobottaSystem`）。今は腕だけ（段階 2）。
- 設計：[`docs/cobotta-driver-design.md`](docs/cobotta-driver-design.md)
- 規約：[AGENTS.md](AGENTS.md)

> **作り始めたところ。実機ではまだ一度も動かしていない。**
