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

- モータ：`@SERVO_ON` への書き込み。
- エラー：`ManualReset`。
- STO：`ResetStoState`。
- 速度の割合：`ExtSpeed`（slave mode では効かず、Web アプリの旧アダプタも送らない）。
- 任意の b-CAP の文を外から受ける口。

接続・起動・指令・停止・回復・終了のどの経路にも、これらを書かない。偽の COBOTTA は、これらを受けたら記録し、
テストは「一度も受けなかった」を確かめる。

### 頼まれたときだけ送るもの（電源、2026-12-22 ユーザー決定）

ユーザー依頼「EnableRobot()・DisableRobot()・ClearError() … UR と cobotta で追加」「MotionPreparation は EnableRobot() とかで
一緒にいれるようにして」。命令の並びは `quantumbeam/cobotta-by-python`（`cobotta_controller.py` の `connect`・`disconnect`・
`clear_error`・`motion_preparation`・`auto_calibration`）にならう。IO のコンポーネント（`CobottaIo`、自分の b-CAP の接続）が、
GPIO `io` の依頼の種類 3〜5 として、監督ノードの `~/power` から（`cobotta_io_controller` の `~/power/*` を通して）頼まれた
ときだけ送る：

| 依頼 | 送るもの |
|---|---|
| 有効化（3） | `ManualResetPreparation`・`MotionPreparation`（`Robot_Execute`）、`TakeArm [0, 1]`・`Motor [1, 0]`・`GiveArm` |
| 無効化（4） | `TakeArm [0, 1]`・`Motor [0, 0]`・`GiveArm` |
| エラーの解除（5） | `ManualResetPreparation`・`ClearError`（`Controller_Execute`） |

- 腕のコンポーネントが腕の権限を持っている（`TakeArm` してから `GiveArm` が答えるまで）間は、何も送らずに断る
  （`ARM_TAKEN`）。監督ノードは、腕のハードウェアを inactive にしてから頼む（Nova 2s のダッシュボードと同じ）。
  腕は電源の依頼の間は `TakeArm` しない（Board の `arm_taken`・`power_busy`。互いに先に言ってから相手を見る）。
- `MotionPreparation` は参考の `auto_calibration` と同じく `TakeArm` の前。**実機で腕が少し動くかもしれない**
  （確かめていない）：最初は人が非常停止のそばにいる。
- 成功（`DONE`）は、送った後に読んだ `SysState`（モータ）と `GetCurErrorCount` がそうなっていたときだけ。答えだけでは言わない
  （そうでなければ `NOT_CONFIRMED`）。答えを失えば、ほかの依頼と同じく IO と腕は止まる（`NO_ANSWER`）。
- 呼び出しごとの期限は `io.power_timeout_ms`（5000 まで。最大 5 呼び出しがコントローラの `power_answer_timeout_s` 30 s に
  収まる）。0（書かない・雛形の値）なら全部断る（`NOT_ALLOWED`）。書くのは、鍵束（SROS2、Enforce）が `~/power/*` を監督ノード
  だけに開く起動のときだけ（ドライバは鍵束を確かめない。既知の穴）。
- 手のコンポーネントがある COBOTTA では、手が落ち着いていて（`hand_unsettled` が false）、読みが新しく、故障していない
  ときだけ送る（そうでなければ `BUSY`）。`MotionPreparation`・`Motor` が腕を動かしうるため（Codex、PR #7 1回目）。
- `Motor` の後の `GiveArm` が断られたら、IO の接続が腕の権限を持ったままなので、IO を故障にしてラッチする（腕も止まる）。
- 腕のコンポーネントは、起動のとき `arm_taken` を言って `power_busy` を見るのを、モータとエラーを読む**前**に行い、
  IO か手が故障していれば起動しない（Codex、PR #7 1回目）。
- 既知の穴（Codex、PR #7 1・2回目）：
  - 頼んでいる間の停止（監督ノードの `~/stop`）は並びを止めない（`MotionPreparation` の後の `Motor` も送る）。監督ノードは
    止めたとは言わず、servo を入れ直さない。止めるのは非常停止。
  - 鍵束を使わない起動では、監督ノード以外も `~/power/*` を呼べる（雛形の `power_timeout_ms` 0 が守り）。
  - コントローラのサービスが時間切れになった後に、待ち行列に残った依頼をハードウェアが始めうる（期限をハードウェアへ
    渡していない）。監督ノードは答えの無い依頼を警報で閉じる。
  - 待ちの長さの連鎖は電源の呼び出し（最大 5 回）だけで数え、前後の状態の読みの時間は含めていない。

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
- **符号器のテストは、往復だけにしない**：偽の COBOTTA と同じ符号器を使う往復のテストは、両方に共通する誤りを見逃す。
  公開の参照実装（`orin_bcap` の C・Python）が作るバイト列と、Web アプリの `arm-server/bcap.test.ts` の固定のバイト列を
  期待値に写し、符号と復号をそれと照らす。壊れた長さ・知らない型・要素の数の食い違い・通し番号の食い違い・途中で切れた
  パケットは、どれも断る（テストで見る）。

## 4. 腕（`CobottaSystem`）

### 接続と起動（`on_configure`・`on_activate`）

1. 接続を開き、`Controller_Connect`・`Controller_GetRobot`。名乗り（`GetRobotTypeName`）が設定の機種名
   （この部屋の個体は `CVR038A1-NV6-NN`）と違えば起動しない。**照らすのは機種名だけ**で、個体（製造番号）とファームウェアの
   版は照らさない（既知の穴。Nova 2s の名札と同じ立場。ROS 2 への移行は「まず最小限、締め出しは増やさない」という
   ユーザーの方針で進めていて、Nova 2s・UR も機種名だけで起動する）。代わりに、**実機で使う前に人が構成を確かめる**：
   最初の実機の確認（承認ゲート）で、人がペンダントで機種・製造番号・コントローラの版を見て承認の記録に書き、別の個体や
   版を変えた個体につなぐときは、その確認をやり直す（ソフトは照らさないので、手順で守る）。
   製造番号や版を読む文があるかは実機で確かめ（§7）、あれば記録には出す。
2. `@SERVO_ON` を**読む**。FALSE なら起動しない（`the motors are off: turn them on at the pendant`）。入れない。
3. エラーの有無（`@ERROR_CODE` か `GetCurErrorInfo`）を読む。エラーがあれば起動しない（消さない）。
4. `TakeArm` で腕の権限を取る。断られたら起動しない（ペンダントやほかのクライアントが持っている）。
5. 今の関節角（`CurJnt`、deg）を読み、指令の初めの値にする。
6. `slvChangeMode` を `0x202`（同期・待ちあり、関節の指令）で slave mode に入る。

### 周期（`read`・`write`）

- `write` は、JTC の指令（rad）を deg に変えて `slvMove` を送る。同期の slave mode では、`slvMove` はコントローラの周期
  （COBOTTA は 8 ms。実機で確かめる）まで待って答え、答えに今の関節角が入る。`read` はその答えを状態にする。
- ros2_control の `update_rate` は 125 Hz（8 ms）にする。遅れの扱いは Nova 2s と同じ考え方：
  - 指令が、渡した読みと同じ値のまま2周期以上続き、腕が動いているときは、止まってほしい意味に取る（JTC がゴールを
    取り消されて今の読みを保持している。`nova2s-driver-design.md` §4 と同じ）。そのときは下の「止めてほしいとき」。
- 送る前に、指令の全関節が有限の数で、数が関節の数と合うことを確かめる。合わなければ送らずに ERROR。設定の上限
  も、起動の時に確かめ、合わなければ起動しない：範囲は全関節が有限で下限 < 上限（下限は負でよい）、`max_step_rad` は
  有限で正（NaN は大小の比較を
  すり抜けるので、比べる前に見る）。読み（`slvMove`・`CurJnt` の答え）も同じく確かめ、合わなければ ERROR。

### 止めてほしいとき（JTC のゴールの取り消し・監督ノードの停止）

止めるのは2つの経路のどちらでも：監督ノードがドライバのサービス `~/arm/hold` を呼んだとき（止めた・取り消した・中断・
ジョグの終わりのたびに、JTC のゴールを取り消すのと一緒に呼ぶ。段階 4 で監督ノードに足す）と、下の推し量り（指令が
読みと同じ値のまま2周期以上で腕が動いている。`~/arm/hold` が届かなかったときの備え）。どちらでも同じ手順：

1. その周期から `slvMove` を送らず、`slvChangeMode` を 0 にして slave mode を抜ける（コントローラが腕を止める。
   止まり方は §7 で確かめる）。
2. 関節角は「slave mode の外での関節角の読み」に切り替わり、監督ノードが新しい読みで静止を確かめる。
3. 止めた時の JTC の指令（取り消した時の保持の値）を覚え、**止めた状態を保つ**。保持の値と今の読みがずれていても
   （抜けた後に腕が減速して別の所で止まった）、それでは入らない。
4. もう一度 slave mode に入るのは、**監督ノードが `~/arm/resume` を呼んだ後**（監督ノードが新しい軌道を確かめて JTC へ
   渡す直前に呼ぶ）に、JTC の指令が覚えた保持の値から変わったときだけ。
   - `~/arm/resume` は**その軌道の始点**（監督ノードが確かめた軌道の最初の点、rad）を持つ。入るのは、JTC の最初の指令が
     その始点から `max_step_rad` の内のときだけ（取り消し処理で古い指令が少し変わっただけでは、始点と合わないので入らない）。
   - 許可は1回限りで、期限（`resume_timeout_s`、既定 1 s）を過ぎるか、`~/arm/hold` が来るか、入ったら捨てる。
   - さらに、その指令が今の読みから `max_step_rad` の内、読みが静止していて（監督ノードと同じ形：`still_window_s` の幅の
     読みの全部が、その幅の始めの読みから `still_tolerance_rad` の内で、読みの間が `still_max_gap_s` 以下で、どれも新しい）、
     エラーが無く、モータが入っていることを確かめてから。
   `~/arm/resume` の無いまま指令が変わっても入らない（JTC だけが動いても、監督ノードが許していない軌道では腕は動かない）。
   `~/arm/hold`・`~/arm/resume` も監督ノードにだけ開く。

止めた時に、それまでの `slvMove` の読みは捨てる（次の周期の位置は、slave mode の外の新しい `CurJnt` の読みが来るまで NaN）。

偽の COBOTTA で、動いている間の取り消しで slave mode を抜けること、抜けた後に `slvMove` を一度も受けないこと、
抜けた後に腕が保持の値から離れた所で止まっても入り直さないこと、新しい軌道で入り直すことを確かめる。

### 上限と、それぞれを誰が守るか

| 上限 | 守る所 | ドライバでの扱い |
|---|---|---|
| 関節の範囲 | 監督ノード（軌道の検査）・JTC | 設定 `min_positions_rad`・`max_positions_rad` の外への指令は送らずに ERROR。設定が無ければ起動しない |
| 関節の速さ | 監督ノード（軌道の検査） | 1周期の跳びの上限 `max_step_rad`（速さの上限 × 周期に余裕を掛けた値）を超える指令は送らずに ERROR。設定が無ければ起動しない |
| 関節の加速度 | 計画する側（Web アプリのゲートの関節の移動・ゲートウェイの直線の計画）・コントローラ自身 | 見ない（周期ごとの指令の差から推すと、正しい軌道の始めと終わりで誤って止めうる。コントローラが超えればエラーで止まる）。**監督ノードは、関節の移動の軌道の加速度を今は検査しない**（Nova 2s・UR と同じ既知の穴。Robot Studio の README の既知の穴）。COBOTTA の分は、監督ノードの軌道の検査に加速度を足すか、段階 4 で決める |
| 作業範囲（手先の箱・部屋の物） | Web アプリのゲート（場面の判定） | 見ない（ドライバは場面を知らない） |

ドライバの範囲と跳びの検査は、監督ノードを通った軌道に対する二重の守りで、監督ノードの代わりではない。
- `CurJnt`・`slvMove` が返す値の数は 8（2026-11-02 の実測、6 関節の後に 2 つ）。7・8 番目は読んだ値をそのまま返す
  （何を表すかは実機で確かめる）。
- `slvMove` が失敗したら（コントローラのエラー・非常停止・保護停止・モータが落ちた）、ERROR にして位置を NaN にし、
  それ以後の指令は送らない。**エラーは消さない**。戻すのは人（ペンダントでエラーを消し、モータを入れ、ドライバを
  起動し直す）。

### つながりが切れたとき・答えを失ったとき

- `slvMove` の答えが期限までに無い、または接続が切れたら、**最後の指令が腕に届いたかは分からない**として扱う。
  ERROR にし、位置を NaN にし、その接続も、同じ起動の中での繋ぎ直しもしない（自分で繋ぎ直して指令を続けない）。
- ドライバのプロセスは終わり、launch 全体を止める（Robot Studio の見張りと同じ形）。本番の経路は `Restart=no`。
  起動し直すのは、腕と周りを見た人だけ。起動し直しても、腕を known にするのは Web アプリの「今の姿勢で再開」
  （人が腕を見て押す）で、ドライバの起動ではない。
- 通信が切れた後に腕が止まるかは、コントローラの slave mode の見張り（指令が途切れたら止まる）に頼る。その振る舞いと
  止まるまでの時間は**実機で確かめる**（§7）。ソフトは非常停止の代わりにならない。

### 止める・終わる（`on_deactivate`）

- `slvChangeMode` を 0 にして slave mode を抜け、`GiveArm`。slave mode を抜けたときに腕が減速して止まるか、その場で
  止まるかは**実機で確かめる**（DENSO の取扱説明書の記述を確かめてから、§7 の問いに書く）。
- 静止は指令より新しい読みで言う（監督ノードが `/joint_states` で見る）。

### slave mode の外での関節角の読み

slave mode の外（起動の前・抜けた後・止めた後）では `slvMove` の答えが無いので、`read` が周期ごとに腕の接続で
`CurJnt` を読む（slave mode の間も同じ規則：1周期の `slvMove` の答えは1回だけ状態にし、答えが無ければ NaN。
2026-11-02 の実測で `CurJnt` の往復は最大 5.84 ms。8 ms の周期に収まらなければ周期を延ばす。§7）。
**期限は2つ**：周期の期限（その周期の `read` の終わり）と、通信の期限（`call_timeout_s`、§3）。周期の期限までに答えが
無ければ、その周期の位置は NaN にし、同じ接続で答えを待ち続ける（飛んでいる問いは1つだけで、答えが来るまで次の問いは
送らない。遅れて来た答えは状態にしない）。通信の期限を過ぎたら接続を捨て、「つながりが切れたとき」と同じく ERROR にして
launch を止める（繋ぎ直さない）。
**同じ測定を2度出さない**：その周期の `CurJnt` の答えが周期の中に無ければ、その周期の位置は NaN にする（前の値を
出し直さない）。`joint_state_broadcaster` は周期の時刻を `header.stamp` に付けるので、`/joint_states` の1つの数は
必ずその周期の1つの測定で、監督ノードの静止の確かめ（新しい読みを幅で集める）は、古い値の出し直しを静止と数えない。
NaN の読みは、監督ノードが静止と数えない（今の監督ノードの振る舞い。段階 4 でテストに足す）。

## 5. 手・IO・状態（コンポーネントとコントローラ）

**未決（段階 3 で決める）**：slave mode の間に、同じコントローラへ `Controller_Execute("HandMoveA", …)` のような手の文を
送れるか、送ると slave mode の周期が乱れるか。決めるまでの仮の形：

- 手・IO・状態は、腕と**別の b-CAP 接続**で話す（Nova 2s が 29999 と 30004 を分けたのと同じ。RC8 が同時に受ける接続の数は
  実機で確かめる）。
- 手（`HandMoveA`・`HandMoveH`・`HandCurPos`・`HandBusyState`・`HandStop`）：サービス `~/hand/move`（幅 mm・速さ mm/s）と
  `~/hand/grip`（力 N）、`~/hand/stop`、状態 `~/hand/state`（幅 mm・動いているか）。単位と送り方は Web アプリの旧アダプタ
  （`arm-server/denso-bcap.ts`・`cobotta.ts`）を継ぐ：`HandMoveA` の速さは最大の速さに対する整数の %（`handSpeedPercentFor`
  と同じ換算）、`HandMoveH` の力は**整数の N**（切り捨て）。旧アダプタの通信のテストの期待値を、この符号のテストに写す。
  換算と切り捨ての後に、速さが 1 % 未満、力が 1 N 未満になる指令は断る（旧アダプタと同じ。0 を送らない）。
  - **上限**（設定。無ければ手のサービスは断る）：幅の範囲（`hand_min_width_mm`・`hand_max_width_mm`、Web アプリのセルの
    開閉の幅）・速さの上限（`hand_max_speed_mm_s`）・力の上限（`hand_max_force_n`）。範囲の外、有限でない値は断る。
  - **つかむ速さはペンダントの設定で、文では決められない**（`HandMoveH` は速さを取らない）。旧アダプタの
    `closing_speed_set_on_pendant_mm_s` と同じく、ペンダントに設定した値を設定 `hand_grip_speed_on_pendant_mm_s` に書き、
    それが `hand_max_speed_mm_s` を超えるか、書いていなければ `~/hand/grip` を断る（ペンダントの値を読む文は無いので、
    書いた値が本当かは人が確かめる）。
  - **`~/hand/move` は開く向きだけ**（2026-12-21、`inou-robot-studio-ros2` の PR #36 の Codex 6回目）：`HandMoveA` は
    力の上限を取らないので、閉じる向きでは掴んだ物を押しつぶしうる。送る直前に（`send_mutex_` を取る前に。取った後に停止・稼働・腕・読みの新しさを見直す）
    `HandCurPos`・`HandBusyState` を、移動の終わりと同じ静止の決まり（`hand_still_min_ms` 以上離れた2回の読み）で読み直し、
    静止を読めなければ `not_ready`。腕の保持・停止の依頼・読みの新しさは、その読みの**後**、送る直前に見る（Codex、ドライバの PR #6）。頼んだ幅が読んだ幅の `hand_width_tolerance_mm`
    の内なら送らずに `done`（もうそこにいる。読みが最大幅より広く出たときに、最大幅への移動が閉じないように）、
    読んだ幅より狭ければ送らずに `would_close`。閉じるのは `~/hand/grip`（力の上限を取る `HandMoveH`）だけ。
    読んでから送るまでの間にペンダントなどで指が**開かれる**と、送った幅は閉じる向きになりうる。その分は、移動の間の読みが
    送ってから読んだいちばん広い幅（送る前の幅から始める）より `hand_still_width_mm` を超えて狭くなったら、その場で `blocked`
    にし（deactivate を挟んでも残る）、`HandStop` をコントローラが受けるまで読みごとに送る。閉じ続ける時間は保証しない：
    読みの間合い `hand_poll_ms`、b-CAP の各呼び出し（`HandCurPos`・`HandBusyState`・`HandStop`）の応答の遅れ、停止の
    拒否と送り直しの分だけ閉じうる（いちばん広い所を読みの間に越えて戻る分は見えない）。移動の期限までに `HandStop` を
    一度も受けなければ、手（と腕）を故障にする（戻すのは人）。運用では、ドライバが動いている間にペンダントで手を動かさない。
  - **終わりの判定**：`~/hand/move` は、`HandBusyState` が動いていないと言い、`HandCurPos` が頼んだ幅から
    `hand_width_tolerance_mm` の内なら着いた。内でなく止まっていれば `blocked`（途中で何かに当たった）で、手は
    「分からない」にし、人が見るまで次の手の動きと腕の軌道を断る。`~/hand/grip` は、閉じきる幅より手前で止まれば
    `gripped`、閉じきる幅まで閉じれば `empty`（何もつかんでいない）。どちらも止まったことを2回の読みで確かめる。
- IO：COBOTTA の IO（取扱説明書の番号）の読みと出力。出力は読み返しで確かめる。
  - 出力してよい番号は設定の許可リスト（`io_writable_outputs`）だけ。無い番号・空の設定では出力を断る。読みは制限しない。
- 状態：`@SERVO_ON`・エラー番号と文・モード・非常停止の状態を周期的に読み、`~/state` に出す。読むだけ。
- **確かめるまでの排他**：手の動き・IO の出力は、腕が止まっていて（監督ノードが静止を確かめ）軌道が無いときだけ受ける。
  受けている間（手の動きが終わる・IO の読み返しが合うまで）は、新しい軌道を断る。状態の読み（`@SERVO_ON`・エラー・
  `CurJnt`）だけは、slave mode の間も読む（読むだけでも周期が乱れるなら、その頻度を下げる。§7 で測る）。
  実機で slave mode の間の手と IO の文が周期を乱さないと確かめたら、この排他を見直す。
- **手・IO の答えを失ったとき**（期限を過ぎた・接続が切れた）：コントローラの中に、まだ実行されていない手や IO の
  文が残っているかもしれず、読みではそれが無いことを言えない。そこで、腕の答えを失ったときと同じく、**ドライバは
  ERROR にして launch 全体を止める**（腕も止まる）。自分で繋ぎ直さず、送り直さない。
  - 戻すのは人だけ：人が腕と手と IO の先の機器を見て（手が止まっているか、つかんでいる物、出力の先の状態）、
    **コントローラの電源を入れ直してから**ドライバを起動し直す。コントローラの中に残った文を消したと言える手段は、
    今は電源の入れ直ししか知らない（ペンダントでの止め方で消えるかは §7 で確かめ、消えると分かったら手順を軽くする）。
    手順は Robot Studio の README に書く。
  - 起動し直したドライバは、手と IO を「分からない」から始める：手は `HandBusyState` と `HandCurPos` を幅をおいて2回
    読んで止まっていると確かめるまで、IO は出力を読み返すまで、手・IO の指令と腕の軌道を断る。
- **手を止める（`~/hand/stop`）は、排他の間もいつも受ける**（新しい動きではないので）。答えを失った後（launch を止める途中）
  でも、手の接続がまだ生きていれば送る。止めた後の静止は、上と同じく `HandBusyState` と `HandCurPos` の2回の読みで言う。

### 段階 3 で作った形（2026-12-21、手。IO と状態は下の節）

- 手は `cobotta_driver/CobottaHand`。腕と別の `<ros2_control>` で、別の b-CAP 接続。b-CAP の呼び出しはこの部品のスレッドで
  行い、`read`・`write` は GPIO `hand` の値を受け渡すだけ。依頼は `request_seq`（増える整数）で受け、`request_done` と
  `request_result` で答える。止める依頼は別の `stop_seq` で、動いている依頼の途中でも受ける。
- `HandMoveA`・`HandMoveH` には第3引数 `Next` を付ける（付けないと止まるまで返らない。旧アダプタの 2026-11-02 の実測）。
  終わりは上の判定で、ほかに `hand_motion_timeout_ms` のうちに止まらなければ `TIMED_OUT` で `blocked` にする。
- **排他は「腕がスレーブモードに入らない」で行う**：同じ `robot_ip:port` の腕と手は、プロセスの中の掲示板（`Board`）を
  分け合う。手は腕が held のときだけ動き始め、腕は手が「止まっていると分かっている（READY）・依頼が無い」ときだけ
  スレーブモードへ入りに行く（resume を受けて入る直前と、最初の activate の両方で見る）。どちらも先に自分の状態を書いてから
  相手を見るので、同時に始めても両方は進まない。JTC は軌道を受けるが、腕は held のまま動かない（軌道を断るのではない）。
  手が `blocked` か「分からない」の間は、腕も入らない。
- 止める依頼は、`HandStop` の後に止まったと読めてから `DONE` で答える（止まらなければ `TIMED_OUT` で `blocked`）。まだ始めて
  いない依頼と、同じ周期に来た依頼は、始めずに `CANCELLED` で終える。deactivate のときに始めていない依頼も `CANCELLED`。
- 手は configure の最初に「分からない」を掲示板に書く（部品の起動の順に関係なく、腕はそれまで入らない）。READY の手が
  依頼なしに動けば（ペンダントなど）「分からない」に戻す。
- 腕が掲示板に held と書くのは、active で、held で、故障しておらず、新しい読みで静止しているときだけ。腕の必須の
  パラメータ `hand`（`true`/`false`）が `true` なら、手が configure して静止と読まれるまで腕は入らない。
- 手の静止は、動いていない読みが `hand_still_min_ms`（既定 100 ms。`HandBusyState` は指が止まる約 40 ms 前に false に
  なる）続き、その間に幅が `hand_still_width_mm` より動かないこと。手の範囲の外の幅を読めば故障にする。
- `~/arm/hold` は、腕の `arm/hold_done`（held の間の新しい読みで答えた hold_request の番号）がその番号になったときだけ成功。
- コントローラの保持と再開は別の受け口で、保持はまだ書いていない再開を取り消す（`CANCELLED`）。
- 腕・手の部品が消える・`on_error` のときは、相手が使う掲示板の値を取り消す。手は答えを失ったら、待っている依頼に
  `NO_ANSWER` を返してスレッドを終え、その後の依頼も送らない。
- `GRIPPED` は「閉じ切る前に止まった」という観測だけで、正しくつかんだかは言わない（§7 の 2）。
- 腕は、登録された手の新しい読みが続いている間（`2 x hand_poll_ms + call_timeout_ms` の内）だけ入る。読みの間がそれより
  開けば、手の静止も数え直す。
- コントローラのサービスは応答を後で返す（deferred response）。待つ間に executor のスレッドを取らないので、手が動いて
  いる間も `~/hand/stop` をいつも受ける。
- **SROS2（段階 4）**：新しいサービス（`~/hand/*`・`~/arm/*`）は監督ノードからだけ呼べ、`~/hand/state` はドライバの
  enclave からだけ出せるように、Robot Studio の `security/` に権限を足す。足して確かめるまで実機では使わない。
- `~/hand/state` の `stamp` は出した時刻。新しい読みかは `reading_seq`（読みの番号）で見る。
- 手が答えを失うと、手の部品は ERROR を返し、掲示板を通して腕も次の `read` で故障になる。答えを失った接続はもう使わない
  ので、その後の `~/hand/stop` は送られない（上の「接続がまだ生きていれば送る」は、b-CAP の答えの順番が崩れた接続では
  送れないので、しない）。
- サービスは `cobotta_controllers/CobottaController`（名前は `_controller` で終わること）：`~/hand/move`・`~/hand/grip`・
  `~/hand/stop`・`~/arm/hold`（`arm/hold_request` を進め、`arm/held` が 1 になるまで待つ）・`~/arm/resume`
  （`arm/resume_start_1..6` と `arm/resume_request` を書く。入ったことは言わない）と、トピック `~/hand/state`。

### 段階 3 で作った形（2026-12-21、IO と状態）

- 語彙は `quantumbeam/cobotta-by-python`（COBOTTA を b-CAP で動かした例）で確かめた：IO はコントローラの変数
  `IO<番号>`（`Controller_GetVariable` → `Variable_GetValue`・`Variable_PutValue`（BOOL）→ `Variable_Release`）、エラーは
  `GetCurErrorCount`・`GetCurErrorInfo`（答えの先頭がエラーの番号）・`GetErrorDescription`。**モードと非常停止は、読み方を
  確かめられなかったので出さない**（RC8 プロバイダガイドで確かめたら足す）。
- 部品は `cobotta_driver/CobottaIo`。腕・手と別の `<ros2_control>` で、別の b-CAP 接続（腕・手・IO で3本。RC8 が同時に
  受ける本数は §7 の 4 で確かめる）。依頼は GPIO `io` の `request_seq`（増える整数）・`request_kind`（1 読む、2 書く）・
  `request_number`・`request_value` で受け、`request_done`・`request_result`・`request_value` で答える。
- 書いてよい出力は必須のパラメータ `io_writable_outputs`（カンマ区切りの番号。空なら書かない）。変数の名前は確かめた
  整数から作るので、ほかの名前は送らない。読みは制限しない（番号は 0〜2047）。
- 書き込みは、腕が held（掲示板。期限付き）のときだけ。先に掲示板に `io_busy` を書いてから腕を見る（手と同じ交差）。
  腕は `io_busy` の間と、IO が答えを失った後は、スレーブモードに入らない。書いた後に読み返し、違えば `MISMATCH`。
- 出力が「分からない」間（掲示板の `io_unsettled`）も腕は入らない：activate の後に許可リストの出力をすべて一度読むまでと、
  `MISMATCH` の出力を書き直して合うまで（deactivate・activate をまたいで残る）。読み終えるまでの書き込みは `NOT_READY`。
  腕の必須のパラメータ `io`（`"true"` なら IO の部品が来るまで入らない。IO の周期の読みが `3 × state_period_ms + 500 ms`
  来なければ入らない）。IO を deactivate すれば、出力も状態も「分からない」に戻る。
- 故障（答えを失った）と `MISMATCH` の記録は、同じプロセスの部品が掲示板を持っている間だけ残る（手と同じ）。
  controller_manager はハードウェアの部品をプロセスの中で作り直さないので、記録が消えるのはプロセスを起動し直すとき
  だけで、そのときは電源の入れ直しの手順（§5）が前に来る。読み返せなかった書き込みは `UNCONFIRMED` で故障。
- 手と IO は、送る直前に相手の故障も見る（腕の read() を待たない）。
- 状態は `state_period_ms`（既定 200 ms）ごとに読む：`SysState` の bit 2（モータ）、`GetCurErrorCount`、エラーがあれば
  `GetCurErrorInfo(0)` の番号。GPIO に `motor_on`・`error_count`・`error_code`・`reading_seq` で出す。新しいエラーの文
  （`GetErrorDescription`）はドライバのログに出す（GPIO は数しか運べない）。読むだけで、エラーは消さない。
- IO が答えを失えば、IO の部品は ERROR、掲示板を通して腕も故障になる。その後は何も送らない。
- サービスは `cobotta_controllers/CobottaIoController`（名前は `_controller` で終わること）：`~/io/read`・`~/io/write` と
  トピック `~/state`（`cobotta_msgs/msg/CobottaState`）。応答は後で返す（executor のスレッドを取らない）。一度に一つ。
- **SROS2（段階 4）**：`~/io/*` も監督ノードにだけ開き、`~/state` はドライバの enclave からだけ出せるようにする。

## 6. 偽の COBOTTA（テスト）

- `cobotta_driver/test/fake_cobotta.cpp`：b-CAP の TCP サーバ。§3 の関数を受け、関節を持ち、`slvMove` に周期で答える。
- 起こせること：モータが切れている・エラーがある・`TakeArm` を断る・`slvMove` が失敗する・答えが遅れる・接続が切れる・
  `CurJnt` が周期の中に答えない・NaN を返す・手と IO の答えを失う。
- 受けた文をすべて記録し、テストは §2 の文を一度も受けていないことを見る。
- Robot Studio 側の通しの確かめ（`check-studio-cobotta-fake.sh`、段階 4）は、偽の Nova 2s と同じくネットワークの無い
  コンテナでこれを相手にする。

## 7. 実機で確かめること（最初の実機の確認は、人の承認と非常停止のそばの人が要る）

### 実機で運用する前の条件（既知の穴。2026-12-20 ユーザー決定で、設計書の段階ではここで区切った）

設計書の Codex のレビュー（5回目）で残った次の3つは、実機の情報が無いと決めきれないので、既知の穴として残し、
**実機で運用する前の条件**にする（承認ゲートで人が確かめる）。満たすまで、実機では低速の確認だけを人の立ち会いで行い、
運用（無人・粉砕・試料を持つ動き）はしない。

1. **関節の加速度**：監督ノードの軌道の検査に関節の加速度の上限を足し、確かめる（段階 4 で足すかを決める。今は Nova 2s・UR も
   同じ穴）。
2. **つかんだことの判定**：「閉じきる手前で止まった」は、正しくつかんだのか、物や引っかかりで途中で止まったのかを
   区別しない。区別する裏付け（つかむ前後の幅と、試料の幅の照らし合わせなど）を決めるまで、`gripped` を「つかんだ」と
   言い切らず、試料を持つ動きの前に人が見る。
3. **答えを失った後の戻し方**：コントローラの電源の入れ直しで、残った手・IO の文が消えるか、出力が電源を入れ直す前の値に
   戻るかを、実機で確かめる。確かめるまで、手・IO の答えを失った後は運用に戻さない（下の 8）。

1. slave mode の周期（8 ms か）と、`slvMove` の同期の待ち方。
2. `CurJnt`・`slvMove` の 7・8 番目の値の意味。
3. slave mode を抜けたときの止まり方。非常停止・保護停止の後の答え。
4. slave mode の間の手と IO の文の可否と、周期への影響。同時に開ける接続の数。
5. 名乗り・エラーの読みの答えの形。製造番号とファームウェアの版を読む文があるか。
6. 通信が切れたとき（指令が途切れたとき）に、slave mode の腕が止まるか・止まるまでの時間。
7. slave mode の外での `CurJnt` の読みの速さ。
8. 手・IO の文の答えを失ったとき、コントローラの中に文が残るか。ペンダントの操作で消えるか。

## 8. 段取り

1. この設計書（この PR）。
2. b-CAP のクライアントと偽の COBOTTA、腕の `CobottaSystem`。偽の COBOTTA で JTC が回ること。
3. 手・IO・状態。
4. Robot Studio 側（監督ノードの中継・起動・ゲートウェイ・本番の経路の `ARM_KIND=cobotta`・鍵束・Web アプリのセル）。
5. 直線と手先ジョグ（COBOTTA の運動学）。
