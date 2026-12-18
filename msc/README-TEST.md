# MSC v3.20（24MHz 連續讀不穩：4KB burst CRC 才鎖速）

實機背景（v3.19，Macronix 64MB `C2 20 1A`，杜邦線 / SOIC clip）：

- `i`：`[SPI] ID OK at 24MHz, 8/8 synced`，
  `JEDEC ID: C2 20 1A  Status: 00  @24MHz`，`RDSCUR: 00 WPSEL=0`。
  3-byte RDID 在 24MHz 可以 8/8，不代表 MISO 時序夠跑長讀。
- `T`（sector `0x3FFF000`）：`status before SE4B 02`（WEL=1），
  `status after SE4B+10ms 03`（WEL=1、WIP=1，erase 有跑完），
  接著 `mismatch @+0x0086 got F8 want FF`（另一次 24MHz 是
  `mismatch @+0x00C8 got 00 want FF`）。擦除是真的，
  4096-byte 連續讀把 `FF` 讀成 `F8` 或 `00`。

## v3.20 修正

1. **`spi_probe()`**：先在 1.5MHz、`READ4B (0x13)` 對位址 0
   做 4096-byte streaming CRC32（不另配 RAM buffer）。
   候選速度從快到慢（24→12→6→3→1.5；CONFIG 若指定 48 才含 48）。
   JEDEC 8/8 通過後，再用目前的讀指令（Macronix 為
   `FASTREAD4B`）連續讀兩次。兩次都要沒有 `spi_timeout`、
   彼此相同、且等於 1.5MHz 參考 CRC，才鎖這個速度。
   失敗印 `[SPI] 24MHz burst read unstable, stepping down`
   再降一檔。開機與 `i` 都走這條。`s` 手動選過的速度是
   上限：`i` 不會再爬回 24MHz；`T` 用當下速度，不重新協商。
2. **`s` / `S`**：在 24→12→6→3→1.5→24 循環（48MHz 仍只給
   CONFIG.INI），切速後印 JEDEC ID、status，以及
   `[SPI] 4KB burst read OK/FAIL`。FAIL 也停在這一檔，
   方便接著按 `T` 看是線路毛刺還是內容真的不對。
3. **`verify_region()`**：mismatch 時暫切 1.5MHz `READ4B`
   重讀 4 bytes，再還原速度與 `flash_fast_read`。
   1.5MHz 第一個 byte 等於 want 會標
   `high-speed read glitch`；仍然不同則標 `flash content`。

`Link.ld` 沒改（64KB RAM）。`riscv64-unknown-elf-size`：
text 45692、data 132、bss 64680（含 2KB `.stack`；
`.bss` 本體 62632）。`_ebss` = `0x2000F52C`，stack 從
`0x2000F800` 起，中間 724 bytes。bin 45824 bytes。
與同一條 toolchain 編的 v3.19 比，`.bss` / `_ebss` 沒有增加。
`make -C msc` 0 error、0 warning。host_test、ring_test
`ALL PASS`。sim64 A/B/C/D/E/F/G/H/J/K `failures=0`
（情境 I 在 v3.19 同樣是 `interval table full`，這次沒動）。

測試：燒 `build/ch32v307-msc-v320.hex`，只插高速口。
開機 log 若 24MHz 連續讀不穩，應看到
`[SPI] 24MHz burst read unstable, stepping down`，
最後停在 burst OK 的速度，而不是只因為 JEDEC 8/8 就留在 24MHz。
按 `i` 不應把已經降下去的速度無條件拉回 24MHz。
`s` 可逐檔看 `4KB burst read OK/FAIL`。再 `t`/`T`：
若仍 mismatch，同一行要有 `@1.5MHz` 重讀；
1.5MHz 為 `FF` 就是高速讀毛刺，1.5MHz 也不是 `FF` 才是內容没擦掉。

---

# MSC v3.19（64MB 寫入保護解鎖 + recovery 不再把 status 00 當 WIP + CRC 雙向合併）

實機背景（PR #1 之後，Macronix `C2 20 1A`，CH32V307）：

- `i` 在 24MHz 成功：`[SPI] ID OK at 24MHz, 8/8 synced`，
  `JEDEC ID: C2 20 1A Status: 00 @24MHz`。Status `00` 表示
  SR 的 BP 位是 0，但 Macronix 若 `RDSCUR` 的 `WPSEL`（bit 7）
  為 1，上電後每個 block 仍被 Dynamic Protection 鎖住，erase
  會被忽略。
- `t`/`T` 在 `0x3FFF000`、24MHz：印了 erase done，接著
  `mismatch @+0x00C8 got 00 want FF`、`FAIL: sector not erased`。
  前 0xC8 bytes 已是 FF，所以是「指令沒真正擦到」或等待太早
  結束，不是整段讀成 00。
- 1.5MHz 拖 64MB，`offset=3072`：attempt 1 在 20ms 內
  `status 00 WIP clear` 並 recovered；attempt 2 起
  `status 00` 但 RDID 不是合法 ID，`flash_status_means_idle`
  回 0，`if (!wip_clear) continue` 跳過 reset，3 段各等
  5000ms（共 15s）印 `WIP STUCK`，最後
  `page program timeout (recovery failed)`。

## v3.19 修正

1. **解鎖與 WEL**：`prog_flash_prepare()` 與 `cmd_test_run()`
   在擦除/燒錄前看 Status Register bit 2..5。有 BP 就
   `WREN + WRSR` 清掉並等 WIP，前後都印 status。
   Macronix（`id[0]==0xC2`）再讀 `RDSCUR (0x2B)`；`WPSEL`
   為 1 且不是 `0xFF` 時送 `WREN + GBULK (0x98)`。`i` 與
   測試路徑都會印 `RDSCUR` / `WPSEL`。`flash_wren()` 送
   `0x06` 後確認 WEL（bit 1），最多 3 次，失敗就回 0，
   erase/program 不會默默送出。`cmd_test_run()` 的 SE4B
   後加與 `prog_flash_erase4k()` 相同的 `Delay_Ms(10)`。
2. **Recovery**：`status` bit0 為 1 且不是 `0xFF` 才算真的
   busy，這段最多合計等 3 秒，且不 reset。`status 00`
   配上 RDID `00 00 00` / `FF FF FF` 或 `spi_timeout`
   會印 RDID 與原因，立刻 `spi_recover()` +
   `flash_chip_reset()`，不再 15 秒空等。速度每次只降
   一級（24→12、12→6），已在 6MHz 或更慢（含這次的
   1.5MHz）就停在原速度。真的 WIP=1 仍不 reset。
3. **CRC tree**：`prog_crc_insert()` 在 sector 補上兩個
   node 中間的缺口時，兩邊都合併並釋放 slot。
   `host_test` 覆蓋右併、左併，以及 96 個孤立 sector
   補一個缺口後還能再插入。
4. **RAM**：`Link.ld` 維持 64KB RAM / 252KB FLASH。
   沒有把 RAM 改成 128KB（那要先燒 User Option Bytes，
   否則預設 64KB 的板子會 HardFault）。reorder window
   仍是 32 sector。

驗證：`make -C msc` 零 warning（text 64404、data 2168、
bss 62628）；`_ebss` 在 `0x2000F51C`，stack 從
`0x2000F800` 起，中間 740 bytes，沒有疊到 2KB stack；
bin 64528 bytes，低於 252KB。host_test `ALL PASS`
（含 gap-bridge）；ring_test `ALL PASS`；sim64
A/B/D/E/F/G/H/J/K `failures=0`。未上實體板。

測試：燒 v3.19、只插高速口。先 `i`，應看到
`JEDEC ID: C2 20 1A` 與 `RDSCUR: .. WPSEL=0/1`。
再 `t`/`T`。若 WPSEL=1，log 應有 `WREN+GBULK`，erase
後不應再 `sector not erased`。然後拖 64MB。若再失敗，
recovery 應在數百毫秒內印 `bus stuck` 與 RDID bytes，
而不是三段 `WIP STUCK after 5000ms`。

---

# MSC v3.17（recovery 不再 reset busy 晶片 + WIP 防 glitch + persist 修復，未上實體板驗證）

實機背景（2026-12-18 v3.16）：24MHz 在 offset 2560
data verify error，降 12MHz recovery 成功；12MHz 在
offset 1048576 再 error，降 6MHz 後 recovery 三次 ID
sample 都是 00 00 00、FAILED page program timeout，
之後 ID 持續 00 00 00；learned cap persist FAILED。

## 假說

1. **Status glitch 誤判 WIP 已清**：邊緣訊號下 status
   偶爾讀成 00（WIP=0），韌體以為 erase/program 已完成，
   對還在 busy 的晶片下 program/RDID/chip reset。Busy
   晶片忽略這些指令、MISO 可讀回 00；reset 中斷進行中
   的 erase/program 後晶片可能持續不回應（ID 00 00 00）。
   v3.16 recovery 在未證明 WIP 已清前就送 reset 序列，
   正是這個情境。
2. **Persist 從未實機驗證過**：cfg_persist 用
   0x0003F000 shadow 位址做 FPEC erase/program，該位址
   讀回正常但不一定觸發 FPEC；且未清 STATR 錯誤旗標、
   失敗無原因碼。

## v3.17 修正

1. **WIP 防 glitch**：所有 WIP 等待改為連續 3 次
   status WIP=0 才算完成；erase4k/erase64k/program 加
   最小 busy 等待（10ms/100ms/100us），早於此的 WIP
   clear 一律不信。
2. **Recovery 重設計**：直接降 6MHz floor，先以 status
   sample log 輪詢 WIP 最長 5 秒（不送 chip reset）；
   WIP 證明已清後才查 JEDEC 8/8，ID 仍壞才 reset 一次
   重查（第二次 reset + 較長 settle 為最後手段）。
   WIP 不清就繼續等（最多 3 輪 5 秒），永不 reset
   busy 晶片。每階段印 status byte + ID sample。
   flash_chip_reset 本身也加 busy 保護（busy 就跳過並
   log），boot/i/m 路徑同受保護。
3. **Data verify 投票**：readback mismatch 先重讀 3 次
   投票。>=2 次正確 = read glitch，接受且不降速、不學
   cap；1 次正確 = 邊緣，接受但降速；0 次 = 真 program
   錯誤，走原 RMW/recovery。RMW block verify 同步。
4. **Persist 修復**：FPEC 改用 0x0803F000 flash alias，
   清 EOP/WRPRTERR 旗標、檢查 LOCK 與 WRPRTERR，失敗
   回負原因碼並 log（rc=1 unlock、2 erase timeout、
   3 erase WRPRTERR、4 program timeout、5 program
   WRPRTERR、6 readback mismatch）。

預期行為：訊號邊緣時韌體逐步降到 6MHz 並燒完，而不是
recovery 死掉。6MHz 燒 64MB 會慢（erase 主導，總時間
以 STATUS.TXT 為準），但應能完成。

## 測試步驟

1. 先拔線斷電 10 秒（清 v3.16 留下的晶片狀態），燒
   v3.17、只插高速口，`i` 確認 C2 20 1A、`c` 看
   config（learned_cap 若在表示 persist 已修復）。
2. 670B 小檔 PASS。
3. `spi_speed=auto` 直接拖 64MB。預期：24MHz PASS，或
   data verify error 後降速、recovery stage log 顯示
   status/WIP clear、recovered @6MHz 或 12MHz、燒完
   CRC PASS；read glitch 會印 `3/3 re-reads OK` 且不
   降速。learned cap 應印 persisted（不再 FAILED）。
4. 拔線重插按 `c` 確認 learned_cap 還在。
5. 若仍 FAIL：貼 data verify error 後完整 log
   （recovery stage 的 status/ID sample 是關鍵）。

驗證：編譯零 warning（text 56636、data 2160、
bss 62588）；host_test ALL PASS（含新增 read glitch
投票、persist 原因碼故障注入）；sim64
A/B/D/E/F/G/H/J/K failures=0；ring_test ALL PASS。
未推 GitHub。

---
# MSC v3.16（訊號完整性：低驅動 + recovery 升級 + 速度學習，未上實體板驗證）

實機背景（2026-12-18）：ID 恢復 C2 20 1A、670B 在
24MHz PASS，但 64MB 燒到 offset 2034688 出現 data
verify error，降到 12MHz 後 recovery FAILED（ID still
unstable）、page program timeout，整輪死掉。使用者決定
先改韌體、硬體（去耦/串聯電阻/短線）之後再改。

## v3.16 修正

1. **GPIO 低驅動（預設）**：CS/SCK/MOSI 從
   GPIO_Speed_50MHz 改為 GPIO_Speed_10MHz slew，邊緣變
   軟、振鈴減少。CONFIG.INI 新增 `drive=low/high`
   （預設 low；high 回到 50MHz slew），存檔立即套用並
   持久化，`c`/`m`/STATUS.TXT 都會顯示。注意：10MHz
   slew 下 24MHz SCK 邊緣較圓，若 8/8 JEDEC 因此不過，
   協商會自動降到 12MHz——那是預期行為，12MHz 乾淨
   燒完勝過 24MHz 邊緣錯誤。
2. **Recovery 升級**：舊版只在降速後的同一速度重試
   SPI reinit，晶片若被失敗的 op 留在 busy/模式混亂
   狀態、或 12MHz 仍邊緣，每次嘗試都同樣失敗。現在
   attempt 1 再降一級 + 晶片 reset 序列，attempt 2 直
   接 6MHz floor + 晶片 reset + 較長 settle，每次印 ID
   sample。晶片 reset 可能中斷進行中的 erase/program，
   在 recovery 情境安全（該 sector 之後以 block RMW
   重寫）。Status 讀 FF 時 WIP 等待縮短，不再先燒掉
   3 秒才開始升級。
3. **速度上限學習**：data verify error 降速後，新速度
   記錄為 learned_cap 並持久化（延遲到 idle 才寫 MCU
   flash，不卡 BOT），之後每輪/每次開機協商都以此為
   上限，不再重踩邊緣速度。`c` 顯示 learned_cap；
   明確設定 CONFIG.INI `spi_speed` 或 CDC `C` 重置可
   清除（硬體改善後用這個恢復 auto）。

舊版 CONFIG 記錄（reserved=0xFFFF）相容讀取，不會因
升級清掉既有 verify/spi_speed/offset。

## 測試步驟

1. 燒 v3.16、只插高速口，`i` 確認 C2 20 1A、`m` 看
   SPI 速度（24 或 12MHz 都正常）、`c` 應印
   `drive=low`。先拖 670B PASS。
2. CONFIG.INI 保持 `spi_speed=auto` 直接拖 64MB。
   預期二選一：
   - 24MHz 全程無 data verify error、CRC PASS；或
   - 出現 data verify error 後降速、recovery 成功
     （log 出現 `recovered, ID C2 20 1A @12MHz` 或
     6MHz）、繼續燒完 CRC PASS，並印
     `learned SPI speed cap 12MHz`。
3. 燒完拔線重插，按 `c` 確認 learned_cap 還在（若有
   學到）、`m` 協商不超過該上限。再拖一次 64MB 應直
   接在上限速度 PASS、不再出現 data verify error。
4. 若仍 FAIL：把 data verify error 之後到 FAIL 的完整
   log 貼回（recovery attempt 的 ID sample 是關鍵）。

驗證：編譯零 warning（text 55372、data 2160、
bss 62588）；host_test ALL PASS（含 drive 解析/套用/
持久化、learned cap 生效/延遲持久化/清除）；sim64
A/B/D/E/F/G/H/J/K failures=0；ring_test ALL PASS。
未推 GitHub。

---

# MSC v3.15（ID 讀取恢復，未上實體板驗證）

v3.14 實機：`i` 一致讀到 `JEDEC ID: 00 00 14`（真值
C2 20 1A）、`m` live re-read sample `02 00 10`，各速度
都一樣。FF 是接線/無晶片，隨機亂碼是訊號問題；一致
的移位型資料表示晶片停在 QPI / 4-byte / continuous-
read / deep power-down 等模式，把 0x9F 當 address/dummy
吃掉。v3.15 修正：

- 開機 RDID 前（6MHz）送晶片 reset 序列：0xFF exit QPI、
  0xE9 exit 4-byte、0xAB release deep power-down、
  0x66+0x99 software reset。正常模式下無害。
- `i` 讀不到合理 ID 時自動：等 WIP、SPI recover、晶片
  reset、逐級降速到 6MHz 重試，每級印 raw ID；低速讀到
  就採用該速度。`m` live re-read 同樣加 reset 恢復。
- 開機 auto 協商從 24MHz 起，不再先探 48MHz。

測試：燒 v3.15、只插高速口，先按 `i` 應印
`JEDEC ID: C2 20 1A Status: 00 @24MHz`（或降速後速度，
附 raw log）；再按 `m` 確認 JEDEC C2 20 1A READY。
若 `i` 仍印 00 00 14，把完整 raw log 貼回，並檢查
WP#/HOLD# 是否接 3.3V、拔線斷電 10 秒再插（清晶片
模式）。ID 正常後：670B 小檔 PASS，CONFIG.INI 設
`spi_speed=12` 拖 64MB。

---

# 以下為 v3.13/v3.14 背景

實機現象（2026-12-18，64MB 同一檔案三輪）：

- 輪 1：`CRC expected=8C02ADB0 readback=7A80E44D` FAIL
- 輪 2：rewrite table full（v3.12 已修）
- 輪 3（v3.12）：rewritten sectors 1480，
  `expected=9AF81109 readback=5CC21D24` FAIL，8m16s

同一檔案 expected CRC 每輪不同，表示 expected 會計被
污染，或 flash 內容不等於寫入資料（或兩者都有）。

## 根因分析

- 乾淨 flash 的 host 模擬（交錯 RMW 重寫約 1480 次、
  host 讀回 cluster 合併再寫回、部分 block 重寫）全部
  PASS 且 flash 逐 byte 正確：CRC segment tree 與
  v3.12 delta 累加器的數學本身沒問題。
- 真機才有的機制：SPI 在 24MHz 邊緣（JEDEC 8/8 穩定
  不代表 64MB 資料傳輸無位元錯誤）。program 位元錯誤、
  WIP 狀態誤讀導致指令被晶片忽略，都會讓 flash 內容
  不等於寫入資料。
- 污染放大：rewrite 的 old_crc 是從 flash 讀回舊 sector
  算的。舊 sector 若已損壞、或讀取 glitch，delta 就把
  錯誤折進 expected CRC，expected 每輪不同。即使重寫
  本身完美落地、最終資料正確，也可能因此 FAIL。

結論：資料很可能真的有損壞（不是單純會計 bug），且
會計會被損壞放大。v3.13 同時修兩邊。

## v3.15 修正（complete 判定）

v3.12/v3.13 的 `prog_check_complete()` 只看
`received >= ceil(size/512)`。主機分批更新目錄 size 時
（例如每 1MB 更新一次），第一批就會誤判
`programming complete`：watchdog 被靜音、program 時間
凍結在第一批，使用者若此時退出/按 `f` 會 finalize
截斷的檔案。v3.15 要求同時滿足：intervals 連續覆蓋
`[0, expected)`、FAT chain 以 EOC 結尾且 cluster 數
恰等於 `ceil(size/cluster)`；size 之後變大會撤銷
complete 並重新武裝 log，complete 後再到的 unique
sector 會延長 program 時間。主機若從不終止 chain，
complete 永不觸發、退回 v3.11 行為（watchdog + idle
計入），安全不誤判。測試步驟同 v3.13，第一輪仍先
`spi_speed=12` 隔離變數。

## v3.13 修正

- **逐 sector program 後 readback 比對**：每個 sector
  燒完立刻讀回與寫入資料比對（buf 還在手邊）。不一致
  先重讀一次分辨 read glitch 與真的燒錯；真的燒錯就
  計數、log、自動降一級 SPI 速度、以 block RMW 重試。
  不再等 7 分鐘後才發現整檔 CRC 對不上。
- **RMW 重寫後整 4KB block readback 比對**：重寫會
  連保留的 sector 一起重燒，只驗被重寫的 sector 會
  漏掉保留 sector 的位元錯誤（sim64 情境 J 實際抓到）。
- **rewrite old sector 雙讀**：兩次讀取不一致表示 SPI
  read glitch，降速後第三讀才當 old content，避免
  old_crc 污染 expected CRC。
- **per-MB expected CRC 定位**：64 個 1MB 累加器（同
  GF(2) fold），verify 逐 MB 比對，FAIL 時 log
  `first bad MB=N` 與 `bad MBs=M`；finalize 還交叉檢查
  segment tree 與 per-MB 兩套會計是否一致，不一致會
  明確 log `CRC accounting mismatch`（那是會計 bug，
  不是 flash 損壞）。
- `m` 與 STATUS.TXT 新增 rewrites / data verify errors /
  unstable reads / bad MBs 計數。
- 代價：每 sector 多讀 512B，64MB 約多 20–30 秒
  （24MHz）；降到 6MHz 時更多，但換取燒錄當下就抓錯
  並自動降速重試。

## 驗證（host，未上板）

- firmware 編譯零 warning（text 52024、data 2160、
  bss 62556；RAM 64KB 含 2KB stack 仍有餘裕）。
- `tests/host_test.c` ALL PASS；`tests/ring_test.c`
  ALL PASS。
- `tests/sim64.c`：A/B/D/E/F/G/H/K failures=0。
  - G：64MB 交錯重寫約 1480 次 PASS、flash exact。
  - H：host RMW 合併半 cluster PASS。
  - J：故障注入（program 位元錯誤 + read glitch +
    交錯重寫）靠 readback 比對與降速重試 PASS、
    flash exact、speed_drop 有觸發。
  - K：乾淨複製後損壞 MB5，verify 定位
    `first bad MB=5`、`bad MBs=1`。
  - I（cluster 大幅亂序）為既有 interval table 上限
    情境，明確 ERROR，不是 CRC mismatch。

## 測試步驟

1. 燒 `build/ch32v307-msc-v315.hex`，只插高速口一條線。
   按 `i` 確認 `C2 20 1A`，按 `m` 看 SPI 速度與
   JEDEC。先拖 670B 小檔確認 PASS。
2. **第一輪隔離變數**：CONFIG.INI 設 `spi_speed=12`，
   拖 64MB。預期 complete log 一次、退出後
   `rewritten sectors: N`、CRC PASS。若 log 出現
   `data verify error` / `unstable flash read` /
   `[SPI] data verify error ... dropping to ...`，
   表示當下抓到訊號錯誤並已降速重試，把 log 貼回來。
3. 12MHz PASS 後改回 `spi_speed=auto` 再拖 64MB：
   - PASS 且無 data verify error：24MHz 資料完整性 OK。
   - PASS 但有 data verify error / 降速 log：24MHz
     邊緣，靠重試救回；建議縮短線、SCK 旁配 GND，
     或 CONFIG.INI 鎖 `spi_speed=12`。
   - FAIL：看 `first bad MB=`、`bad MBs=`、
     `data verify errors=`、`unstable reads=` 與
     `CRC accounting mismatch` 是否出現，整段 log
     貼回來。bad MBs 很少 = 局部損壞；很多 = 系統性
     訊號/會計問題；accounting mismatch = 會計 bug。
4. 燒完按 `m` 回報 rewrites / data_err / unstable_rd。

注意：不要按 t/T（會擦最後一個 sector）。只接 3.3V
Flash；1.8V 晶片（例如 MX25U 系列）不可直接用 3.3V
供電。v3.9 hex 作廢不要燒。
