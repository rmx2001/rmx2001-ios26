# rmx2001-ios26

Experimental **iOS 26.5.2 (`23F84`, `xnu-12377.121.6` / Darwin `25.5.0`)** port for **Realme 6 (`RMX2001` / `MT6785T` Helio G90T)**.

## Architecture
- **Target SoC:** MediaTek `MT6785T` (`6x Cortex-A55 + 2x Cortex-A76`, `ARMv8.2-A`, non-PAC, `Mali-G76 MC4`, `1080x2400` `NT36672C` incell panel)
- **Kernel base:** `xnu-12377.121.6` compiled on GitHub Actions `macos-latest` via `blacktop/darwin-xnu-build` + KDK-free `CoreEntitlements/V2` headers
- **`arm64e` on non-PAC `Cortex-A76/A55`:** offline `de_pac_fast.c` / `de-pac-arm64e.py` PAC opcode stripping (preserving `DYLD_CHAINED_PTR_ARM64E` fixups for `dyld-1378`) + EL1 `locore.s` PAC trap fast-path + `sleh.c` software PAC emulator
- **RMX2001 hardware layer (`mt6785-drivers/`):** staged from our working iOS 16.5 port (`rmx2001/hakios-rmx2001`) for porting into `0152-rmx2001-mt6785-board.patch`

## Credits
Built on [`IOS-26-Hot`](https://github.com/nithinyadavamaraboina-online/IOS-26-Hot) (`xnu/patches-26`, `de_pac_fast.c`, `make-ios26-overlay.py`), [`blacktop/darwin-xnu-build`](https://github.com/blacktop/darwin-xnu-build), HakiOS, and [`rmx2001/hakios-rmx2001`](https://github.com/rmx2001/hakios-rmx2001).

*Zero Apple copyrighted files or IPSWs are stored in this repository.*