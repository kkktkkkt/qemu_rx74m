# RX74M Protect Zone エミュレーション 設計書

対象: `qemu-system-rx -M rx74m`(RXv3E コア、Protect Zone、ICUM、タイマ、クロック)

仕様の出典は次の2冊です。以下では「SW」「HW」と略します。

- SW: RXv3E 命令セットアーキテクチャのソフトウェアマニュアル
- HW: RX74M グループ ユーザーズマニュアル ハードウェア編(R01UH1055JJ0110)

## 1. 目的と範囲

RX FSP でビルドした Protect Zone の Hypervisor(Root)、Secure、Non-secure の各ソフトウェアを、
実機用バイナリのまま QEMU で動かして開発・試験できるようにします。

| 区分 | 実装したもの | 実装していないもの |
|---|---|---|
| CPU | 3ワールド、バンク化制御レジスタ、割り込み・例外・トラップ、TRCALL/TRRTE/TRMVTC/TRMVFC、SAVE/RSTR、RXv3 DSP/ビットフィールド命令、倍精度FPU | キャッシュ、パイプライン、命令ごとのサイクル数 |
| セキュリティ | SAU、メモリの Secure/Non-secure 境界、モデル化した周辺の PSAR 判定、バスエラー記録 | MPU、マスタセキュリティ属性(MSAU)、未モデル周辺の PSAR 判定 |
| 割り込み | ICUM(IR/IER/IPR、高速割り込み、選択型、グループ、NMI、属性による宛先決定) | DTC/DMAC 起動、IRQ/NMI 端子 |
| タイマ | CMT0-3、CMTW0/1、GPT0-15(カウントとオーバフロー/アンダフロー)、WDT、IWDT | GPT の PWM・キャプチャ・コンペアマッチ、CMTW のインプットキャプチャ、OFS によるオートスタート |
| クロック | SCKDIVCR/SCKSCR/PLL からの PCLKB・PCLKD、SCICLK、GPTCLK の計算、発振安定フラグ | スリープ中の停止 |
| その他 | RSCI(調歩同期 UART。送信はビットレートどおりの時間がかかる)、リセット要因 | 上記以外の周辺(レジスタは読み書きできる記憶域) |

## 2. 構成

| ファイル | 役割 |
|---|---|
| `target/rx/cpu.[ch]` | CPU 型 `rx74m`、リセット値、SAU 判定(`tlb_fill`)、割り込み入力 |
| `target/rx/helper.c` | 割り込み・例外の受付、ワールドの切り替え |
| `target/rx/op_helper.c`, `translate.c`, `insns.decode` | 命令 |
| `hw/intc/rx_icum.c` | 割り込みコントローラ |
| `hw/timer/rx74m_timer.c` | CMT、CMTW、GPT、WDT、IWDT |
| `hw/char/renesas_sci_b.c` | RSCI |
| `hw/rx/rx74m.c` | メモリマップ、属性判定、クロック、バスエラー、リセット、マシン `rx74m` |
| `tests/rx74m/` | 単体テスト用ファームウェアと実行スクリプト |

既存の RX62N(`gdbsim-*` マシン)は `RXCPUClass.v3e` が偽のまま動きます。v3e が偽のとき、
新しい命令は未定義命令例外になり、SAU 判定も行いません。

## 3. CPU

### 3.1 ワールドとレジスタ

`env->wid` が現在のワールドです。ISP、INTB、EXTB、BPSW、BPC は「現在のワールドの値」を従来のフィールドに置き、
他のワールドの値を `world_regs[]` に置きます。切り替えは `rx_cpu_switch_world()` だけが行います。
TCG のグローバル変数をワールドごとに分ける必要がなく、既存の翻訳コードをそのまま使えるためです。

汎用レジスタ、ACC、FPU、USP、FPSW は全ワールドで共有です。

### 3.2 割り込み・例外の受付

受付のたびに次の順で処理します(`rx_cpu_do_interrupt()`)。

| 事象 | 行き先 | スタック | ベクタ | IPL | WID ほか |
|---|---|---|---|---|---|
| 割り込み(宛先=現ワールド) | 現ワールド | 現 ISP に PSW、PC | INTB+4n | 割り込みの優先度 | 変化なし |
| 割り込み(宛先≠現ワールド) | Root | ISP_TR に PSW、PC | WINTB+4×宛先 | 割り込みの優先度 | BWID=元、BITW=宛先、BWINM=n(Root と宛先の IVC) |
| 高速割り込み(PRTZC=0) | Root | BPSW、BPC | FINTV | 31 | 変化なし |
| NMI(宛先=現ワールド) | 現ワールド | 現 ISP | EXTB+78h | 31(NS は 15) | 変化なし |
| NMI(宛先≠現ワールド) | Root | ISP_TR | EXTB_TR+18h | 31 | BWID、BITW |
| INT/BRK | 現ワールド | 現 ISP | INTB+4n | 変化なし | 変化なし |
| 例外 | 現ワールド | 現 ISP | EXTB+オフセット | 変化なし | 変化なし |
| TRCALL #n | Root | ISP_TR | TRCTB+4n | 変化なし | BWI=PSW.I、BWID=元 |
| セキュア例外 | Root | ISP_TR | EXTB_TR+08h | 変化なし | BWID=元 |

どの場合も受付時に PSW の PM、U、I が 0 になり、スーパバイザモードと ISP に切り替わります。

**レジスタのクリアについて。** ハードウェアが受付時に変えるのは PSW の PM/U/I/IPL と WID、IVC だけです。
R1-R15、ACC、FPSW、DR は前のワールドの値が残ります(SW の受付手順)。
情報漏えいを防ぐ退避とゼロクリアは Root のソフトウェアの責任なので、QEMU も消しません。
消し忘れが QEMU でも実機と同じように見えることを優先しています。

受付条件は次のとおりです(`rx_cpu_irq_acceptable()`)。

- `PSW.I = 1` かつ `PSW.IPL < 優先度` かつ `WPRI.WIPL < 優先度`
- Non-secure 実行中で `IVC_TR.NSIC = 1`、優先度が16以上なら、PSW.I と IPL に関係なく受付(WIPL は有効)
- Root 実行中は、宛先が Secure/Non-secure の割り込みを受け付けない

前処理のスタックやベクタが現ワールドから使えない番地なら、その事象の受付を中止してセキュア例外にし、
`IVC_TR.EXCSE` を 1 にします。割り込み要求(IR)は残ります。

### 3.3 SAU

RX74M では番地の bit31 が 1 なら Secure、0 なら Non-secure です。

| 実行中 | アクセス | 結果 |
|---|---|---|
| Non-secure | Secure 番地のデータ | セキュア例外。DSER=1、SEA=番地 |
| Non-secure | Secure 番地の命令フェッチ | セキュア例外。ISER=1 |
| Root/Secure | Non-secure 番地のデータ | 許可 |
| Root/Secure | Non-secure 番地の命令フェッチ | AAS.NS=1 ならセキュア例外(ISER=1) |

判定は TLB ミス時だけ行います。そのため、ワールドとユーザ/スーパバイザの組で MMU index を4つに分け、
AAS.NS の変更時に TLB を消します。

### 3.4 既存コードの不具合修正

同じコードを使う RX62N にも影響します。

| 箇所 | 不具合 |
|---|---|
| 割り込み受付 | 例外の処理中に別の割り込みが保留されていると、例外ではなく割り込みとして処理していた |
| WAIT | 受け付けられない割り込みでも WAIT を抜けていた |
| RMPA | 残り回数を減らさず終わらない。オペランドを符号拡張していない |
| RACW | シフト量を二重に加えていた |
| SCCnd(メモリ) | アドレス計算の引数が逆 |
| SUNTIL/SWHILE | C、S、O フラグが比較結果と合わない |
| FPU 例外 | アクセス例外のベクタへ分岐していた。前の演算の例外要因が次の演算に残っていた |
| MVTC FPSW | 予約ビットと FS フラグの扱い |
| FTOI/ROUND | Z フラグを更新していなかった |

## 4. 割り込みコントローラ(ICUM)

- 宛先は `PRTZCR.PRTZC` と `ICU0SARn` で決めます。PRTZC=0 は Root 固定、1 なら属性ビットが 0 で Secure、1 で Non-secure です。
- 許可された要求のうち IPR が最大のもの(同じならベクタ番号が最小のもの)を CPU に渡します。
- エッジ割り込みの IR は CPU の受付で 0 になります。レベル割り込み(16-20、102-119)は要求元に従います。
- 選択型は SLIXR/SLIR の要因番号が一致する全ベクタの IR を 1 にし、PIR も 1 にします。
- IR、IER、IPR、SLIR、SWINTR は属性が一致する側だけが扱えます。不一致は無視で、エラーになりません。
- `_S`/`_NS` に分かれたグループレジスタなどを反対側のエイリアスで触ると、無視したうえでバスエラーに記録します。

## 5. タイマとクロック

全チャネルが1つのカウンタモデルを共有します。現在値は「開始時刻からの経過時間」から毎回計算するので、
周期に誤差がたまりません。ダウンカウントと三角波は、内部の位相を表示値へ変換する違いだけです。

クロックは SCKSCR、SCKDIVCR、PLLCCR、PLLCCR2 から計算し、書き込みのたびにタイマへ反映します。

| クロック源 | 周波数 | 根拠 |
|---|---|---|
| メインクロック(XTAL) | 24 MHz | EK-RX74M v1 回路図 |
| サブクロック | 32.768 kHz | EK-RX74M v1 回路図 |
| HOCO | 48 MHz | OFS1.HOCOFRQ0 が未書き込み(111b)のときの値。FSP の設定も同じ |
| MOCO | 8 MHz | HW 9章 |

EK-RX74M 用の FSP 設定では、CPUCLK 600 MHz、PCLKB 75 MHz、PCLKD 150 MHz、SCICLK 120 MHz になります。
GPT は GTCLKCR.BPEN が 1 なら PCLKD、0 なら GPTCLK(初期値は MOCO)で数えます。
BPEN を設定し忘れたときの遅さも再現します。

RSCI の送信は、SCICLK と SCR2 から求めた1文字分の時間だけ TDRE と TEND を 0 にします。
`-serial` の1本目は RSCI12 で、ボードでは USB シリアル変換(FT234XD)につながる P114/P115 です。

WDT/IWDT はウィンドウ、アンダフロー、リフレッシュエラーを判定し、RCR に従って NMI/割り込みかリセットを出します。
リセット要因は RSTSR1 に残ります。

## 6. メモリとバス

- SRAM/LRAM は SRAMSABARn/LRMSABARn の境界で分け、Secure 部分は bit31=1、Non-secure 部分は bit31=0 の番地だけに置きます。書き込みで即時に組み替えます。
- コード MRAM とデータ MRAM の境界は、マシンのプロパティ `cms` と `dms` で与えます(既定は 10h と 0Ch)。
- 反対側の番地や未割り当ての番地へのデータアクセスは、読み出し 0、書き込み無視です。`BUSERR` の CPU0OA に SLERRSTAT か ILERRSTAT を記録し、許可されていれば BUSERR 割り込み、NMI、リセットを出します。CPU の例外にはなりません。
- 命令フェッチが失敗した場合は、実行時にセキュア例外になります。

## 7. 判断と制限

| 項目 | 判断 | 理由・影響 |
|---|---|---|
| 未モデルの周辺 | 読み書きできる記憶域にする | FSP の初期化が読み戻しで待つため。割り込みや動作は出ない。`-d unimp` で書き込みを確認できる。端子の PMSAR も検査しない |
| MPU | レジスタだけ | 試験対象の FW が使わない。MPU 違反は検出されない |
| MSTPCR | モジュールストップを強制しない | 停止解除を忘れても QEMU では動くので、実機での確認が必要 |
| 命令時間 | `-icount shift=1`(1命令 2 ns)を推奨 | 実機のサイクル数とは一致しない。時間の試験は「上限を超えない」確認に限る |
| CPU のバスエラー | 命令フェッチも CPU0OA に記録 | 実機は CPU0IF |
| WDT/IWDT | スリープ中も数える | SLCSTP=1 の停止は再現しない |
| GPT の周期変更 | 直ちに反映 | カウント中に GTPR を直接書き換えた場合だけ実機と異なる |
| 要因の属性 | 選択型割り込みでは、要因元周辺の属性とベクタの属性の組を検査しない | 実機で拒否される設定が QEMU で動く可能性がある |
| バスエラーリセット | BUSERRSTAT を保持しない | 実機は保持する。要因は RSTSR1.BUSRF で判別できる |
| スナップショット | 非対応 | 新しいデバイスは移行(savevm)を拒否する |
