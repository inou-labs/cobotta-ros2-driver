# ハンドの依頼一つの結果。code は cobotta_driver::HandResult と同じ値。
uint8 NONE = 0
uint8 DONE = 1                # 移動がその幅に着いた。止める依頼では、止まったこと
uint8 BUSY = 2                # 別の依頼が動いていた。これは始めていない
uint8 INVALID = 3             # 知らない種類、有限でない値、上限の外、1 % 未満・1 N 未満
uint8 ARM_NOT_HELD = 4        # 腕がスレーブモードにいる（保持されていない）
uint8 NOT_READY = 5           # ハンドが止まっていると分かっていない、または blocked
uint8 GRIP_NOT_ALLOWED = 6    # ペンダントの把持速度が設定に無い、または上限より速い
uint8 REFUSED = 7             # コントローラがエラーで返した
uint8 BLOCKED = 8             # 移動がその幅の手前で止まった（status は BLOCKED になる）
uint8 GRIPPED = 9             # 把持が閉じ切る前に止まった（観測だけ。正しくつかんだか、引っかかったかは言わない。試料を持つ前に人が見る）
uint8 EMPTY = 10              # 把持が閉じ切った：何も挟んでいない
uint8 NO_ANSWER = 11          # 返事が無くなった。ドライバは止まった（人が電源を入れ直す）
uint8 TIMED_OUT = 12          # hand_motion_timeout_ms のうちに止まらなかった（BLOCKED になる）
uint8 STOPPED = 13            # 動いている途中で止める依頼が来て、止まったと読めた。止まった所にいる
uint8 CANCELLED = 14          # 終わらなかった：deactivate された、始める前に止める依頼が来た（始めていない）、保持が再開を取り消した
uint8 WOULD_CLOSE = 15         # 移動が、送る直前に読んだ幅より狭い（閉じる向き）。HandMoveA は力の上限を取らないので送らない（始めていない）
uint8 NOT_ANSWERED_BY_HARDWARE = 100  # ハードウェアが時間内に答えなかった（このコントローラが動いていない場合も）。走ったかは分からない

uint8 code
string meaning
float64 width_mm              # 終わったときの幅。分からなければ NaN
