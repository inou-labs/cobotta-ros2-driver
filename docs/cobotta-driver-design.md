# COBOTTA の ROS 2 ドライバの設計

2026-12-20 作成。ユーザー依頼：「A で進めて」（COBOTTA を Web アプリの ROS 経由の経路に載せ、その上で直線と手先ジョグ）、
「1」（DENSO の `denso_robot_ros2` を使わず、自前のドライバを作る）。手本は `nova2s-ros2-driver` の
`docs/nova2s-driver-design.md`。

> **実機ではまだ何も動かしていない。** この文書の「分かっていること」は、DENSO の公開の参照実装（`orin_bcap`、MIT）・
> `denso_robot_ros2` のソース・取扱説明書（`COBOTTAUserManuals_2240_jp`、RC8 プロバイダガイド・b-CAP 通信仕様書。
> Web アプリのセル `cells/examples/real/cobotta.yaml` が出どころを書いている）・2026-11-02 に Web アプリから読み取りだけで
> 訊いた値から来ている。「実機で確かめる」と書いた所は、決めたのではなく仮に置いた所。

## 1. 何を作るか

| パッケージ | 中身 |
|---|---|
| `cobotta_driver` | ros2_control のハードウェアインタフェース `cobotta_driver/CobottaSystem`（腕）と、手・IO・状態のコンポーネント。b-CAP の自前のクライアント。偽の COBOTTA（テスト用の b-CAP サーバ） |
| `cobotta_controllers` | 手・IO・状態を、監督ノードだけが呼べるサービスとトピックにするコントローラ |
| `cobotta_msgs` | そのメッセージとサービス |

- `ament_cmake`、C++17、Jazzy（Humble は CI で見るだけ。粉砕の Humble の起動に合わせる必要が出たら決める）。
- 腕の軌道は、JTC（`joint_trajectory_controller`）が `position` の指令を周期ごとに出し、`CobottaSystem` がそれを
  b-CAP の **slave mode** の `slvMove` で送る。Nova 2s の `ServoJ` と同じ位置づけ。
- 監督ノード（`inou-robot-studio-ros2` の `inou_arm_supervisor`）だけが、JTC と手・IO のサービスを呼べるようにする
  （SROS2 の権限は Robot Studio 側の `security/`）。

### DENSO の `denso_robot_ros2` を使わない理由

`denso_robot_control` の `on_activate`（相当の初期化）は、接続のたびに次を送る（ソースの 210〜258 行、2026-12-20 に読んだ）：

1. `ClearError`（エラーを消す）
2. `ResetStoState`（STO の状態を解除する）
3. `@SERVO_ON` に TRUE を書く（モータを入れる）

Web アプリの COBOTTA の立場は「モータはペンダントか WINCAPS で人が入れる。このサーバからは入れない」
（`cells/examples/real/cobotta.yaml`、AGENTS.md §8）。UR を ROS に載せたときも、電源とブレーキはペンダントで人が行う形にした。
また、slave mode の手の口は IO のビット（`HandIO`）だけで、手の幅を指定して動かす `HandMoveA`・`HandMoveH` と、幅を読む
`HandCurPos` が無い。任意の b-CAP を送れる `bcap_service` は、監督ノードを通らない指令の抜け道になるので使わない。

## 2. 送らないもの（どの経路からも）

- モータ：`Motor`・`@SERVO_ON` への書き込み。**読むだけ**。
- エラー：`ClearError`・`ManualReset`。
- STO：`ResetStoState`。
- 速度の割合：`ExtSpeed`（slave mode では効かず、Web アプリの旧アダプタも送らない）。
- 任意の b-CAP の文を外から受ける口。

接続・起動・指令・停止・回復・終了のどの経路にも、これらを書かない。偽の COBOTTA は、これらを受けたら記録し、
テストは「一度も受けなかった」を確かめる。

## 3. b-CAP のクライアント

- **自前で書く**（`bcap_core` は使わない）。理由：フレーム（SOH・長さ・通し番号・関数番号・引数の VARIANT・EOT）と
  VARIANT の符号は公開されていて小さく、Web アプリの `arm-server/bcap.ts` がテスト付きで同じものを持っている。
  偽の COBOTTA と同じ符号器を分け合える。`bcap_core` は DENSO の取り込み（粉砕の `env/jazzy/setup_third_party.sh` が
  固定コミットとパッチで取る）に縛られる。
- 使う関数は、使うものだけを書く（`Service_Start`・`Controller_Connect`・`Controller_GetRobot`・`Controller_GetVariable`・
  `Variable_GetValue`・`Controller_Execute`・`Robot_Execute`・`Robot_Release`・`Controller_Disconnect`・`Service_Stop`）。
- 答えの HRESULT が失敗なら、その値をそのまま状態に出す（意味の解釈はしない。エラー番号の文は状態の読みで取る）。
- 期限：呼び出しごとに期限を持つ。期限を過ぎた答えは「失った答え」とし、その接続は捨てる（遅れて届いた答えを
  次の呼び出しの答えと取り違えないため。通し番号も照らす）。

## 4. 腕（`CobottaSystem`）

### 接続と起動（`on_configure`・`on_activate`）

1. 接続を開き、`Controller_Connect`・`Controller_GetRobot`。名乗り（`GetRobotTypeName`）が設定の機種名
   （この部屋の個体は `CVR038A1-NV6-NN`）と違えば起動しない。
2. `@SERVO_ON` を**読む**。FALSE なら起動しない（`the motors are off: turn them on at the pendant`）。入れない。
3. エラーの有無（`@ERROR_CODE` か `GetCurErrorInfo`）を読む。エラーがあれば起動しない（消さない）。
4. `TakeArm` で腕の権限を取る。断られたら起動しない（ペンダントやほかのクライアントが持っている）。
5. 今の関節角（`CurJnt`、deg）を読み、指令の初めの値にする。
6. `slvChangeMode` を `0x202`（同期・待ちあり、関節の指令）で slave mode に入る。

### 周期（`read`・`write`）

- `write` は、JTC の指令（rad）を deg に変えて `slvMove` を送る。同期の slave mode では、`slvMove` はコントローラの周期
  （COBOTTA は 8 ms。実機で確かめる）まで待って答え、答えに今の関節角が入る。`read` はその答えを状態にする。
- ros2_control の `update_rate` は 125 Hz（8 ms）にする。遅れの扱いは Nova 2s と同じ考え方：
  - 指令が、渡した読みと同じ値のまま続くときは止まってほしい意味に取る（`nova2s-driver-design.md` §4 と同じ）。
  - 1周期の跳びの上限（設定 `max_step_rad`）を超える指令は送らずに ERROR にする。
- `CurJnt`・`slvMove` が返す値の数は 8（2026-11-02 の実測、6 関節の後に 2 つ）。7・8 番目は読んだ値をそのまま返す
  （何を表すかは実機で確かめる）。
- `slvMove` が失敗したら（コントローラのエラー・非常停止・保護停止・モータが落ちた）、ERROR にして位置を NaN にし、
  それ以後の指令は送らない。**エラーは消さない**。戻すのは人（ペンダントでエラーを消し、モータを入れ、ドライバを
  起動し直す）。

### 止める・終わる（`on_deactivate`）

- `slvChangeMode` を 0 にして slave mode を抜け、`GiveArm`。slave mode を抜けたときに腕が減速して止まるか、その場で
  止まるかは**実機で確かめる**（DENSO の取扱説明書の記述を確かめてから、§7 の問いに書く）。
- 静止は指令より新しい読みで言う（監督ノードが `/joint_states` で見る）。

## 5. 手・IO・状態（コンポーネントとコントローラ）

**未決（段階 3 で決める）**：slave mode の間に、同じコントローラへ `Controller_Execute("HandMoveA", …)` のような手の文を
送れるか、送ると slave mode の周期が乱れるか。決めるまでの仮の形：

- 手・IO・状態は、腕と**別の b-CAP 接続**で話す（Nova 2s が 29999 と 30004 を分けたのと同じ。RC8 が同時に受ける接続の数は
  実機で確かめる）。
- 手（`HandMoveA`・`HandMoveH`・`HandCurPos`・`HandBusyState`・`HandStop`）：サービス `~/hand/move`（幅 mm・速さ %）と
  `~/hand/grip`（力の %）、`~/hand/stop`、状態 `~/hand/state`（幅 mm・動いているか）。単位は Web アプリの旧アダプタ
  （`arm-server/cobotta.ts`）と同じ。
- IO：COBOTTA の IO（取扱説明書の番号）の読みと出力。出力は読み返しで確かめる。
- 状態：`@SERVO_ON`・エラー番号と文・モード・非常停止の状態を周期的に読み、`~/state` に出す。読むだけ。
- 手と IO の文が slave mode の周期を乱すなら、Nova 2s の IO の読みと同じく「腕が止まっていて軌道が残っていないときだけ」
  に限る。

## 6. 偽の COBOTTA（テスト）

- `cobotta_driver/test/fake_cobotta.cpp`：b-CAP の TCP サーバ。§3 の関数を受け、関節を持ち、`slvMove` に周期で答える。
- 起こせること：モータが切れている・エラーがある・`TakeArm` を断る・`slvMove` が失敗する・答えが遅れる・接続が切れる。
- 受けた文をすべて記録し、テストは §2 の文を一度も受けていないことを見る。
- Robot Studio 側の通しの確かめ（`check-studio-cobotta-fake.sh`、段階 4）は、偽の Nova 2s と同じくネットワークの無い
  コンテナでこれを相手にする。

## 7. 実機で確かめること（最初の実機の確認は、人の承認と非常停止のそばの人が要る）

1. slave mode の周期（8 ms か）と、`slvMove` の同期の待ち方。
2. `CurJnt`・`slvMove` の 7・8 番目の値の意味。
3. slave mode を抜けたときの止まり方。非常停止・保護停止の後の答え。
4. slave mode の間の手と IO の文の可否と、周期への影響。同時に開ける接続の数。
5. 名乗り・エラーの読みの答えの形。

## 8. 段取り

1. この設計書（この PR）。
2. b-CAP のクライアントと偽の COBOTTA、腕の `CobottaSystem`。偽の COBOTTA で JTC が回ること。
3. 手・IO・状態。
4. Robot Studio 側（監督ノードの中継・起動・ゲートウェイ・本番の経路の `ARM_KIND=cobotta`・鍵束・Web アプリのセル）。
5. 直線と手先ジョグ（COBOTTA の運動学）。
