# cobotta_bringup

COBOTTA を cobotta_driver で起動する：ros2_control（腕 `CobottaSystem`・手 `CobottaHand`・IO `CobottaIo`）、
コントローラ（`joint_state_broadcaster`・`arm_controller`（JTC）・`cobotta_controller`・`cobotta_io_controller`）、
`robot_state_publisher`。

```bash
ros2 launch cobotta_bringup cobotta.launch.py hardware_file:=<設定.yaml>
```

> **実機ではまだ一度も動かしていない。** 起動すると本物のコントローラに繋ぐ。モータは入れない・エラーは消さない
> （ペンダントで人が）。腕が動くのは、監督ノード（`inou-robot-studio-ros2` の `inou_arm_supervisor`）が
> `~/arm/resume` を呼んで、その始点からの軌道が `arm_controller` に来たときだけ。

- 設定（`hardware_file`）は `cobotta_driver/config/cobotta_hardware_template.yaml` を写して埋める。節は `arm`・`joints`・
  `hand`・`io`。接続（`robot_ip`〜`robot_name`）は `arm` に一度だけ書き、手と IO に写す。値の確かめはドライバがする
  （ここは形だけ：節が欠けた・手か IO を外した・接続を二度書いた設定は断る）。この起動は手と IO をいつも起動する
  （`cobotta_controller` が手の GPIO を使うので）。
- 腕の形（リンクとメッシュ）は `description_file`（既定は粉砕の `grinding_robot_description` の
  `urdf/cobotta/cobotta_with_pestle.urdf`。ros2_control を持たない URDF）。それに `description.py` が作る
  3つの `<ros2_control>` を足す。粉砕の DENSO のドライバの起動（`cobotta_with_pestle_bringup`）はそのまま。
- コントローラの設定は `config/cobotta_controllers.yaml`。JTC は測った位置から軌道を始める
  （`open_loop_control`・`interpolate_from_desired_state` がどちらも false。保持の後、腕は止まった所にいる）。
- `test/test_description.py`：作る `<ros2_control>` の形（プラグイン・接続の写し・関節の順と範囲・コントローラが
  使う GPIO の名前）と、断る設定。ROS は要らない。
