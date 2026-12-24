# RX74M Protect Zone を QEMU で動かす

`qemu-system-rx -M rx74m` は、RX74M(RXv3E、Protect Zone)向けのファームウェアを実機用バイナリのまま実行します。
設計と制限は [design.md](design.md)、試験結果は [test-record.md](test-record.md) を参照してください。

## 1. ビルド(Windows ネイティブ)

1. [MSYS2](https://www.msys2.org/) を入れます(例: `D:\msys64`)。
2. MSYS2 の UCRT64 シェルでパッケージを入れます。

   ```sh
   pacman -S --needed base-devel git bison flex make diffutils \
     mingw-w64-ucrt-x86_64-{gcc,glib2,pixman,python,python-setuptools,python-wheel,ninja,meson,pkgconf,dtc}
   ```

3. リポジトリの直下で、PowerShell からビルドします。

   ```powershell
   powershell -ExecutionPolicy Bypass -File scripts\rx74m\build-windows.ps1 -Msys2 D:\msys64
   ```

`build\qemu-system-rx.exe` ができます。必要な DLL も同じフォルダに入るので、MSYS2 を PATH に入れる必要はありません。
2回目からは変更したファイルだけをビルドします。

Linux では通常の QEMU と同じです: `./configure --target-list=rx-softmmu && make`(このフォークでは未確認)。

## 2. 実行

Secure(Root を含む)と Non-secure の ELF を別々に渡します。

```powershell
build\qemu-system-rx.exe -M rx74m -icount shift=1 -display none -serial stdio -kernel secure.elf -device loader,file=nonsecure.elf
```

| オプション | 意味 |
|---|---|
| `-kernel secure.elf` | Secure 側の ELF。リセットベクタ(FFFFFFFCh)を含むもの |
| `-device loader,file=nonsecure.elf` | Non-secure 側の ELF |
| `-icount shift=1` | 1命令を 2 ns として仮想時間を進める。タイマの結果が毎回同じになる。**付けないと、割り込み遅延の試験はホスト PC の速度に左右されて失敗する** |
| `-serial stdio` | 1つ目の `-serial` は RSCI12。2つ目からは RSCI0、RSCI1、… の順 |
| `-M rx74m,cms=16,dms=12` | Secure 領域のサイズ。コード MRAM は 32 KB 単位、データ MRAM は 2 KB 単位 |

### `-icount` の使い分け

`tick=` のような仮想時間の値は、どちらの設定でも実機のタイマ周期どおりに進みます。違うのは CPU の速さです。

| 設定 | 用途 | 注意 |
|---|---|---|
| `-icount shift=1` | 値を実機に近づける(標準) | FreeRTOS のアイドルループのように CPU が休まないプログラムは、実時間の約 1/6 の速さで画面に出る |
| `-icount shift=4,align=on` | 画面の流れる速さを実機に合わせる | CPU が 1/8 の速さになる。`R_BSP_SoftwareDelay()` の待ち時間や処理時間は実機より長くなる |

SCI の出力を Tera Term などの端末ソフトで見るときは、`-serial stdio` の代わりに
`-serial tcp:127.0.0.1:5555,server=on,wait=on` を指定し、TCP/IP で `127.0.0.1` のポート 5555 に接続します(Telnet ではなく「その他」)。
接続するまでファームウェアは始まりません。

`cms` と `dms` は、実機に書き込む境界設定に合わせてください。既定値は Secure がコード 512 KB、データ 24 KB です。

終了は Ctrl+C です。`-serial mon:stdio` にすると Ctrl+A → X で終了でき、Ctrl+A → C でモニタに切り替わります。

## 3. デバッグ

### GDB

QEMU に `-s -S` を付けるとリセット直後で止まり、TCP 1234 で GDB を待ちます。

```powershell
rx-elf-gdb secure.elf -ex "add-symbol-file nonsecure.elf" -ex "target remote :1234"
```

GDB で見えるのは従来の RX のレジスタだけです。ワールドごとの ISP、INTB、WID などは、次のように QEMU のモニタで見ます。

```
(gdb) monitor info registers
```

### ログ

| オプション | 内容 |
|---|---|
| `-d int` | 割り込み・例外の受付。ワールド遷移と PC/PSW も出る |
| `-d guest_errors` | 属性違反、保護されたレジスタへの書き込み、無視されたアクセス |
| `-d unimp` | 動作を持たない周辺レジスタへの書き込み |
| `-d in_asm` | 実行した命令の逆アセンブル |
| `-D qemu.log` | ログをファイルへ出す |

`-d int,guest_errors -D qemu.log` から始めると、Hypervisor の問題を追いやすくなります。

## 4. 単体テスト

GNURX の `rx-elf-gcc` が必要です。

```powershell
python tests\rx74m\run.py --gcc "<GNURXのbin>\rx-elf-gcc.exe"
```

ワールド遷移、割り込み受付、SAU、タイマ、WDT リセットなどを調べ、合格数と失敗数を表示します。

## 5. 実機との違い(特に注意するもの)

- **時間は実機と一致しません。** 割り込み遅延などの実測値は実機で取ってください。
- **MPU は動きません。** 設定は読み書きできますが、違反を検出しません。
- **モジュールストップ(MSTPCR)を強制しません。** 解除を忘れても QEMU では動きます。
- **DTC/DMAC、ELC、端子入力は動きません。**
- 動作を持たない周辺は、書いた値が読めるだけです。

全体の一覧は [design.md](design.md) の「範囲」と「判断と制限」にあります。
