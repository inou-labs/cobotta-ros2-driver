# cobotta_driver

DENSO COBOTTA の ros2_control のハードウェアインタフェース（`cobotta_driver/CobottaSystem`）。設計は
[`docs/cobotta-driver-design.md`](../docs/cobotta-driver-design.md)。

> **実機ではまだ一度も動かしていない。** 確かめたのは、偽の COBOTTA（`test/fake_cobotta.cpp`）相手の振る舞いだけ。

## 何をするか（段階 2：腕だけ）

- b-CAP（自前のクライアント、`bcap.cpp`・`bcap_link.cpp`）で、同期の slave mode の `slvMove` を周期ごとに送り、その答えの
  関節角を状態にする（1つの測定は1回だけ。周期の中に答えが無ければ NaN）。slave mode の外では `CurJnt` を周期ごとに読む。
- 起動（`on_activate`）は、モータが入っていて（`SysState` の bit 2 を**読む**）、エラーが無い（`GetCurErrorCount` を**読む**）
  ときだけ。`TakeArm` → `CurJnt` → `slvChangeMode`（0x202）。
- **送らないもの**：`Motor`、`ClearError`、`ManualReset`、`ResetStoState`、`MotionPreparation`、`ExtSpeed`。テストは偽物が
  これらを一度も受けないことを毎回見る。
- 止める（設計書 §4）：GPIO `arm/hold_request` が変わるか、指令が読みと同じ値のまま2周期続き、それが始まった時に腕が動いて
  いたら、slave mode を抜ける。止めた時の指令を覚え、それでは入り直さない。入り直すのは、`arm/resume_request` が変わり
  （`arm/resume_start_1..6` がその軌道の始点）、指令が保持の値から変わり、その始点と今の読みから `max_step_rad` の内、
  腕が静止していて、モータとエラーを読み直して良いときだけ。
- 故障（答えが `call_timeout_ms` の内に無い・接続が切れた・`slvMove` が失敗した・指令が範囲の外や `max_step_rad` を超える・
  NaN）：位置を NaN にし、`read`・`write` は ERROR を返し、接続を捨てる。**繋ぎ直さない**（同じインスタンスはもう起動しない）。
  起動し直すのは腕を見た人。

## 段階 3 以降

手・IO・状態（設計書 §5）、監督ノードの `~/arm/hold`・`~/arm/resume` をこの GPIO へ渡すコントローラ、Robot Studio 側の起動。

## テスト（機械なし）

```bash
colcon build --cmake-args -DBUILD_TESTING=ON
colcon test && colcon test-result --verbose
```

`test_bcap` は符号器を DENSO の Python の符号器が作る固定のバイト列と照らす（往復だけにしない）。`test_cobotta_system` は
127.0.0.1 の偽の COBOTTA を相手にする。
