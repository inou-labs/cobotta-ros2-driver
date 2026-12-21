# COBOTTA のコントローラの今（~/state）。読むだけ。モードと非常停止は、読み方を確かめるまで出さない。
builtin_interfaces/Time stamp # 出した時刻（新しい読みかは reading_seq で見る）
uint64 reading_seq            # 読みの番号。変わらなければ、同じ読みを出し直している
bool motor_known              # motor_on を読めたか
bool motor_on                 # SysState がモータが入っていると言う
bool errors_known             # error_count を読めたか
uint32 error_count            # GetCurErrorCount
bool error_code_known         # error_code を読めたか（エラーが無ければ 0 で known）
int64 error_code              # 一つ目の今のエラーの番号（GetCurErrorInfo）。無ければ 0。文はドライバのログに出る
bool faulted                  # IO の返事を失った。ドライバは指令を送るのをやめた（腕と手が物理的に止まったかは、このフラグでは言えない）
