# Low-Power IoT Stream Processing Accelerator

這是我在 CVSD HW4 做的 Verilog 加速器。它從 8-bit 介面收資料，依模式做 DES 加解密或算術編解碼，再透過 128-bit 介面輸出。

我一開始最在意的是功能先對。等四種模式都能跑，我才回頭看哪些暫存器可以共用、哪些資料路徑在閒置時還會切換。最後保留的版本把輸入資料、符號統計和累積分布表分階段放進同一組儲存空間，也替幾組資料暫存器加上 clock gating。算術編碼送出的位元數會變動，我把這段拆到獨立的 packer，讓編碼核心不用自己處理每個 128-bit 邊界。

| `fn_sel` | 功能 |
| --- | --- |
| 1 | DES 加密 |
| 2 | DES 解密 |
| 3 | 算術編碼 |
| 4 | 算術解碼 |

頂層是 `rtl/IOTDF.v`，位元打包在 `rtl/b0_packer.v`，DES 的排列和 S-box 邏輯在 `rtl/des_functions.vh`。另外兩個 Verilog 檔是 clock gate 的 RTL 行為模型。

可用 Icarus Verilog 檢查頂層和相依模組能否編譯：

```sh
iverilog -g2012 -tnull -s IOTDF -I rtl rtl/IOTDF.v rtl/b0_packer.v rtl/icg_x6_functional.v rtl/icg_x20_functional.v
```

這條指令只做編譯檢查。提交版的功耗、時間和驗證結果放在 [成果.md](成果.md)。
