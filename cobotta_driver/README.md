# cobotta_driver

DENSO COBOTTA の ros2_control のハードウェアインタフェース（`cobotta_driver/CobottaSystem`）。設計は
[`docs/cobotta-driver-design.md`](../docs/cobotta-driver-design.md)。

> **実機ではまだ一度も動かしていない。** 確かめたのは、偽の COBOTTA（`test/fake_cobotta.cpp`）相手の振る舞いだけ。

## 何をするか（段階 2：腕だけ）

- b-CAP（自前のクライアント、`bcap.cpp`・`bcap_link.cpp`）で、同期の slave mode の `slvMove` を周期ごとに送り、その答えの
  関節角を状態にする（1つの測定は1回だけ。周期の中に答えが無ければ NaN）。slave mode の外では `CurJnt` を周期ごとに読む。
- 起動（`on_activate`）は、モータが入っていて（`SysState` の bit 2 を**読む**）、エラーが無い（`GetCurErrorCount` を**読む**）
  ときだけ。`TakeArm` → `CurJnt` → `slvChangeMode`（0x202）。
- **送らないもの**：`ManualReset`、`ResetStoState`、`ExtSpeed`、`@SERVO_ON` への書き込み。テストは偽物がこれらを一度も
  受けないことを毎回見る。`Motor`・`MotionPreparation`・`ManualResetPreparation`・`ClearError` は、腕からは送らず、IO の
  コンポーネントが電源の依頼（2026-12-22。設計書 §2「頼まれたときだけ送るもの」）として頼まれたときだけ送る。
- 止める（設計書 §4）：GPIO `arm/hold_request` が変わるか、指令が読みと同じ値のまま2周期続き、それが始まった時に腕が動いて
  いたら、slave mode を抜ける。止めた時の指令を覚え、それでは入り直さない。入り直すのは、`arm/resume_request` が変わり
  （`arm/resume_start_1..6` がその軌道の始点）、指令が保持の値から変わり、その始点と今の読みから `max_step_rad` の内、
  腕が静止していて、モータとエラーを読み直して良いときだけ。
- 故障（答えが `call_timeout_ms` の内に無い、遅れて届いた・接続が切れた・`slvMove` が失敗した・指令が範囲の外や
  `max_step_rad` を超える・NaN・止める時の `slvChangeMode` や `GiveArm` の失敗）：位置を NaN にし、`read`・`write`・
  `on_deactivate` は ERROR を返し、接続を捨てる。**繋ぎ直さない**（同じインスタンスはもう構成も起動もしない）。起動し直すのは
  腕を見た人。
- resume は、届いた後に指令が変わって初めて効く（JTC に残った古い指令では入らない）。held に戻るたび（拒否・hold・停止）に
  許可は使い切りになる。同じインスタンスを deactivate してもう一度 activate すると、held から始まり resume を待つ。
- 読みも関節の範囲を確かめ、外なら故障にする。
- 読むもの（`SysState`・`GetCurErrorCount`）は固定で、パラメータでは変えられない（`Controller_Execute` に任意の文を渡す口を
  作らない）。関節は記述の順に `axis` 1〜6 を持たせ、順が違えば読み込まない。

## 手（`cobotta_driver/CobottaHand`、段階 3）

- 腕と別の `<ros2_control>`（`<gpio name="hand">`）で、別の b-CAP 接続。設定は `config/cobotta_hardware_template.yaml` の `hand` の節。
  上限（幅・速さ・力・許容差）が無ければ読み込まない。ペンダントの把持速度が無いか速さの上限を超えれば、把持だけ断る。
- `HandMoveA`（幅 mm、速さは `hand_speed_at_full_mm_s` に対する整数の %、切り捨て、`Next`）・`HandMoveH`（整数の N、
  切り捨て、閉じる向き `true`、`Next`）・`HandStop`。1 % 未満・1 N 未満は送らずに断る。
- 止まったことは、`HandBusyState` が動いていないと言う読みが `hand_still_min_ms`（既定 100 ms）以上続き、その間の幅が
  続きの始まりから `hand_still_width_mm`（既定 0.05 mm）より動かないことで言う。読みの間が `2 x hand_poll_ms +
  call_timeout_ms` より開けば数え直す（`HandBusyState` は指が止まる約 40 ms 前に false になる）。読みがそれより古いとき、
  手は READY と言わず、動き始めず、腕もスレーブモードに入らない。
- 止める依頼は、動きを送る直前の確かめより前に来れば、その動きを送らない（CANCELLED）。確かめの後に来れば、送った直後に
  `HandStop` を送る（指はわずかに動きうる）。移動がその幅の手前で止まれば `BLOCKED` で、起動し直すまで手は動かず、腕も
  スレーブモードに入らない。
- **`HandMoveA` は開く向きだけ**（2026-12-21）：力の上限を取らないので、送るのと同じ一続きの手順で幅を2回の読み
  （`hand_still_min_ms` 以上離れた静止）で読み直し、腕の保持・停止の依頼・読みの新しさはその後に見る。頼んだ幅が読んだ幅の
  `hand_width_tolerance_mm` の内なら送らずに `DONE`、読んだ幅より狭ければ送らずに `WOULD_CLOSE`、静止を読めなければ
  `NOT_READY`。閉じるのは `HandMoveH`（`~/hand/grip`）だけ。読んでから送るまでの間にペンダントなどで指が**開かれる**と、送った幅は
  閉じる向きになりうる：移動の間の読みが送ってから読んだいちばん広い幅より `hand_still_width_mm` を超えて狭ければ、
  その場で `BLOCKED` にし（deactivate を挟んでも残る）、受けられるまで `HandStop` を送る。移動の期限までに一度も
  受けなければ故障にする。閉じ続ける時間は保証しない（読みの間合い・b-CAP の応答の遅れ・停止の拒否の分だけ閉じうる）。運用ではドライバが動いている間にペンダントで手を動かさない。
- 腕との排他：手は腕が held のときだけ動き始め、腕は手が止まっていると分かっているときだけスレーブモードに入る（設計書 §5）。
- 答えを失えば、手も腕も故障になる（繋ぎ直さない。戻すのはコントローラの電源を入れ直した人）。

## IO と状態（`cobotta_driver/CobottaIo`、段階 3）

- 腕・手と別の `<ros2_control>`（`<gpio name="io">`）で、別の b-CAP 接続。IO はコントローラの変数 `IO<番号>`。
- 読みは制限しない。書けるのは `io_writable_outputs` の出力だけで、腕が held のときだけ。書いた後に読み返す。
  書いて読み返すまで、腕はスレーブモードに入らない。
- 状態：`SysState` の bit 2（モータ）、`GetCurErrorCount`、一つ目のエラーの番号（`GetCurErrorInfo`）。エラーの文はログに出す。
  モードと非常停止は、読み方を確かめていないので出さない。読むだけで、エラーは消さない。
- 答えを失えば、IO も腕も故障になる。

## 段階 3 の後

Robot Studio 側の起動（段階 4）。

## テスト（機械なし）

```bash
colcon build --cmake-args -DBUILD_TESTING=ON
colcon test && colcon test-result --verbose
```

`test_cobotta_hand` は手の送る形（Web アプリの `arm-server/cobotta-wire.test.ts` の期待値を写した）・終わりの判定・腕との
排他・答えを失ったときを偽の COBOTTA で見る。`test_bcap` は符号器を DENSO の Python の符号器が作る固定のバイト列と照らす（往復だけにしない）。`test_cobotta_system` は
127.0.0.1 の偽の COBOTTA を相手にする。`test_jtc_with_fake.py` は本物の controller_manager と JTC を偽の COBOTTA に
つなぎ、軌道を回す・取り消すと止まる・resume の無い軌道では動かない・resume（GPIO、段階 3 までは
`gpio_controllers/GpioCommandController` が代わり）の後は動く、を見る。偽物で通ることは実機の確かめではない。
