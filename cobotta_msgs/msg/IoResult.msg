# IO の依頼一つの結果。code は cobotta_driver::IoResult と同じ値。
uint8 NONE = 0
uint8 DONE = 1                # 読めた。書き込みでは、書いて読み返した値が同じだった
uint8 BUSY = 2                # 別の依頼が動いていた。これは始めていない
uint8 INVALID = 3             # 知らない種類、番号が整数でない・範囲の外、値が 0 か 1 でない
uint8 ARM_NOT_HELD = 4        # 書き込みのとき、腕がスレーブモードにいる（保持されていない）
uint8 NOT_READY = 5            # 書き込みのとき、activate の後に書いてよい出力をまだ読み終えていない
uint8 NOT_ALLOWED = 6         # 書き込みのとき、その出力が io_writable_outputs に無い
uint8 REFUSED = 7             # コントローラがエラーで返した、または答えの形が違った
uint8 MISMATCH = 8            # 書いたが、読み返した値が違った
uint8 UNCONFIRMED = 9         # 書いたが、読み返せなかった。ドライバは止まった（出力の今は分からない。人が見る）
uint8 NO_ANSWER = 11          # 返事が無くなった。ドライバは止まった（人が電源を入れ直す）
uint8 CANCELLED = 14          # deactivate されて、始めていない
uint8 ARM_TAKEN = 15          # 電源の依頼のとき、腕のハードウェアが腕の権限を持っている（active）。何も送っていない
uint8 NOT_CONFIRMED = 16      # 電源の依頼を送って答えを得たが、後で読んだ状態がそうなっていない
uint8 NOT_ANSWERED_BY_HARDWARE = 100  # ハードウェアが時間内に答えなかった（このコントローラが動いていない場合も）。走ったかは分からない

uint8 code
string meaning
