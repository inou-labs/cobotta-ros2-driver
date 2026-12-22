# cobotta_controllers

`cobotta_controllers/CobottaController`：cobotta_driver の GPIO `hand`（`CobottaHand`）と `arm`（`CobottaSystem`）を
サービスにする。中継だけで、上限や腕が保持されているかの判断はドライバがする。

> **実機ではまだ一度も動かしていない。** 確かめたのは偽の COBOTTA 相手だけ。

| 名前 | 型 | 何をするか |
| --- | --- | --- |
| `~/hand/move` | `cobotta_msgs/srv/HandMove` | 幅 mm・速さ mm/s へ。腕が保持されていて手が READY のときだけ。**開く向きだけ**：送る直前に読んだ幅より狭ければ送らずに `WOULD_CLOSE`、許容の内なら送らずに `DONE`（`HandMoveA` は力の上限を取らない。閉じるのは `~/hand/grip`） |
| `~/hand/grip` | `cobotta_msgs/srv/HandGrip` | 力 N で閉じる。`GRIPPED`（手前で止まった）か `EMPTY`（閉じ切った） |
| `~/hand/stop` | `cobotta_msgs/srv/HandStop` | いつでも受ける。動いている依頼は `STOPPED` で終わる |
| `~/arm/hold` | `cobotta_msgs/srv/ArmHold` | `arm/hold_request` を進め、`arm/held` が 1 になるまで待つ |
| `~/arm/resume` | `cobotta_msgs/srv/ArmResume` | 始点と `arm/resume_request` を書く。入ったことは言わない |
| `~/hand/state` | `cobotta_msgs/msg/HandState` | 幅・動いているか・READY/BLOCKED・故障・腕が保持されているか |

- 名前は `_controller` で終わること（SROS2 で監督ノードにだけ開く名前。段階 4 で権限を足す）。
- パラメータ（既定値なし）：`answer_timeout_s`（手の `hand_motion_timeout_ms` より長く）・`hold_timeout_s`・`state_rate_hz`。
  GPIO の名前 `arm`・`hand` は既定のまま。
## `cobotta_controllers/CobottaIoController`

cobotta_driver の GPIO `io`（`CobottaIo`）をサービスにする。中継だけで、書いてよい出力・腕の保持・読み返しの判断はドライバがする。

| 名前 | 型 | 何をするか |
| --- | --- | --- |
| `~/io/read` | `cobotta_msgs/srv/IoRead` | IO を一つ読む（制限しない） |
| `~/io/write` | `cobotta_msgs/srv/IoWrite` | `io_writable_outputs` の出力を、腕が保持されているときだけ書いて読み返す |
| `~/power/enable`・`~/power/disable`・`~/power/clear_error` | `cobotta_msgs/srv/Power` | モータを入れる（動作準備を含む）・切る・エラーを解除する（2026-12-22）。腕のハードウェアが inactive のときだけ。後で読んだ状態で答える。`power_answer_timeout_s` を書いたときだけ出す |
| `~/state` | `cobotta_msgs/msg/CobottaState` | モータ・エラーの数・一つ目のエラーの番号・故障（モードと非常停止はまだ） |

- 名前は `_controller` で終わること。パラメータ（既定値なし）：`answer_timeout_s`・`state_rate_hz`。GPIO の名前 `io` は既定のまま。

- `test/test_controller_with_fake.py`：本物の controller_manager に腕・手・JTC・このコントローラを載せ、偽の COBOTTA
  （cobotta_driver のビルドの中の `fake_cobotta_server`）を相手に、保持・手の移動と把持・再開と軌道の間の手の拒否・
  軌道の後の手の移動と停止、IO の読み書きと `~/state` を見る。
