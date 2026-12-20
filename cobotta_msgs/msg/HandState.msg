# ハンドの今（~/hand/state）。
uint8 UNKNOWN = 0             # 止まっていると分かっていない（起動直後、止める依頼の後など）
uint8 READY = 1
uint8 BLOCKED = 2             # 移動が手前で止まった。人が見てドライバを起動し直すまで動かさない

builtin_interfaces/Time stamp # 出した時刻（読んだ時刻ではない。新しい読みかは reading_seq で見る）
uint64 reading_seq            # 読みの番号。変わらなければ、同じ読みを出し直している
float64 width_mm              # 最も新しく読んだ指の間の幅。まだ読んでいなければ NaN
bool moving                   # HandBusyState が動作中と言う（指が止まる約 40 ms 前に false になる）
uint8 status
bool faulted                  # 返事を失った。ドライバ全体が止まっている
bool arm_held                 # 腕が active で、スレーブモードの外にいて、静止と読まれている（ハンドが動ける条件）
