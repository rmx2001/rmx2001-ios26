#!/usr/bin/env python3
"""
Stage RMX2001 (MT6785T / Helio G90T) board overrides into a patched
xnu-12377.121.6 source tree (after IOS-26-Hot's patches-26).

Usage:
  python3 rmx2001_ios26_stage.py <xnu_src_dir> <mt6785_drivers_dir>
"""
import re
import shutil
import sys
from pathlib import Path


def main() -> None:
    if len(sys.argv) != 3:
        sys.exit("Usage: rmx2001_ios26_stage.py <xnu_src_dir> <mt6785_drivers_dir>")
    xnu = Path(sys.argv[1]).resolve()
    drv = Path(sys.argv[2]).resolve()

    # 1. Update SWEET.h defaults for MT6785T (1080x2400 FB + standard GICv3 PPI 11 = INTID 27)
    sweet_h = xnu / "pexpert/pexpert/arm64/SWEET.h"
    sh = sweet_h.read_text()
    sh = re.sub(r"#define SWEET_VTIMER_INTID\s+\d+", "#define SWEET_VTIMER_INTID        27", sh)
    sh = re.sub(r"#define SWEET_EARLY_FB_PA\s+0x[0-9a-fA-F]+", "#define SWEET_EARLY_FB_PA         0x79f20000", sh)
    sh = re.sub(r"#define SWEET_EARLY_FB_BLOCK_PA\s+0x[0-9a-fA-F]+", "#define SWEET_EARLY_FB_BLOCK_PA   0x78000000", sh)
    sh = re.sub(r"#define SWEET_EARLY_FB_WIDTH\s+\d+", "#define SWEET_EARLY_FB_WIDTH      1080", sh)
    sh = re.sub(r"#define SWEET_EARLY_FB_HEIGHT\s+\d+", "#define SWEET_EARLY_FB_HEIGHT     2400", sh)
    sh = re.sub(r"#define SWEET_EARLY_FB_STRIDE\s+\d+", "#define SWEET_EARLY_FB_STRIDE     4320", sh)
    sweet_h.write_text(sh)
    print("Updated SWEET.h for RMX2001 (MT6785T)")

    # 2. Copy verified MT6785T drivers + compatibility header into bsd/
    bsd_dev = xnu / "bsd/dev"
    bsd_sys = xnu / "bsd/sys"
    bsd_dev.mkdir(parents=True, exist_ok=True)
    bsd_sys.mkdir(parents=True, exist_ok=True)

    # Preserve any existing bsd/sys/redwood_input.h created by patches-26 (e.g. 0123 Wi-Fi)
    rwi_dst = bsd_sys / "redwood_input.h"
    rwi_add = (drv / "redwood_input_compat.h").read_text()
    if rwi_dst.exists():
        cur = rwi_dst.read_text()
        if "REDWOOD_BUTTON_LOCK" not in cur:
            rwi_dst.write_text(cur + "\n/* RMX2001 MT6785T compat */\n" + rwi_add.replace("_SYS_REDWOOD_INPUT_H", "_SYS_REDWOOD_INPUT_COMPAT_H"))
    else:
        rwi_dst.write_text(rwi_add)
    stage_files = [
        "rmx2001_ios26_bridge.c",
        "redwood_nvt.c",
        "redwood_mtkkeys.c",
        "redwood_vibr.c",
        "redwood_torch.c",
        "begonia_ufs.c",
        "begonia_extent_policy.h",
    ]
    for name in stage_files:
        shutil.copy2(drv / name, bsd_dev / name)
    print("Staged MT6785T drivers:", ", ".join(stage_files))

    # xnu-12377 moved kmem_alloc_contig() / KMA_* into <vm/vm_kern_xnu.h>
    bufs_vm = bsd_dev / "begonia_ufs.c"
    bv = bufs_vm.read_text()
    if "<vm/vm_kern_xnu.h>" not in bv:
        bv = bv.replace("#include <vm/vm_kern.h>\n", "#include <vm/vm_kern.h>\n#include <vm/vm_kern_xnu.h>\n", 1)
        bufs_vm.write_text(bv)
        print("Added <vm/vm_kern_xnu.h> to begonia_ufs.c")

    # 3. Register new C sources in bsd/conf/files
    files_p = xnu / "bsd/conf/files"
    files_txt = files_p.read_text()
    add_lines = [
        "bsd/dev/rmx2001_ios26_bridge.c\t\t\tstandard",
        "bsd/dev/redwood_nvt.c\t\t\t\tstandard",
        "bsd/dev/redwood_mtkkeys.c\t\t\tstandard",
        "bsd/dev/redwood_vibr.c\t\t\t\tstandard",
        "bsd/dev/redwood_torch.c\t\t\t\tstandard",
        "bsd/dev/begonia_ufs.c\t\t\t\tstandard",
    ]
    missing = [ln for ln in add_lines if ln.split()[0] not in files_txt]
    if missing:
        anchor = "bsd/dev/sweet_ufs.c\t\t\tstandard\n"
        assert anchor in files_txt, "sweet_ufs.c anchor missing in bsd/conf/files"
        files_txt = files_txt.replace(anchor, anchor + "\n".join(missing) + "\n", 1)
        files_p.write_text(files_txt)
        print(f"Registered {len(missing)} MT6785T sources in bsd/conf/files")

    # 4. Wire begonia_root=1 into iokit/bsddev/IOKitBSDInit.cpp (zero-wipe UFS root)
    io_p = xnu / "iokit/bsddev/IOKitBSDInit.cpp"
    io_txt = io_p.read_text()
    if "begonia_ufs_rootdev" not in io_txt:
        anchor = 'if (strcmp(rdBootVar, "ufsroot0") == 0) {'
        assert anchor in io_txt, "ufsroot0 anchor missing in IOKitBSDInit.cpp"
        hook = (
            "{\n"
            "\t\tuint32_t begonia_root = 0;\n"
            '\t\tif (PE_parse_boot_argn("begonia_root", &begonia_root, sizeof(begonia_root)) && begonia_root == 1) {\n'
            "\t\t\textern int begonia_ufs_rootdev(dev_t *dev);\n"
            "\t\t\tOSSafeReleaseNULL(matching);\n"
            "\t\t\tint berr = begonia_ufs_rootdev(root);\n"
            '\t\t\tif (berr) panic("IOFindBSDRoot: RMX2001 begonia_root unavailable: %d", berr);\n'
            '\t\t\tstrlcpy(rootName, "begonia0", rootNameSize);\n'
            "\t\t\t*oflags = 0;\n"
            "\t\t\tgoto iofrootx;\n"
            "\t\t}\n"
            "\t}\n"
            "\t" + anchor
        )
        io_txt = io_txt.replace(anchor, hook, 1)
        io_p.write_text(io_txt)
        print("Wired begonia_root=1 -> begonia_ufs_rootdev in IOKitBSDInit.cpp")

    # 5. Guard Qualcomm sweet_ufs.c init so RMX2001 input/peripherals start cleanly
    sufs_p = xnu / "bsd/dev/sweet_ufs.c"
    sufs_txt = sufs_p.read_text()
    if "redwood_nvt_init" not in sufs_txt:
        anchor = "\tsweet_keys_init();\n\tsweet_touch_init();\n"
        assert anchor in sufs_txt, "sweet_keys_init anchor missing in sweet_ufs.c"
        rmx_init = (
            "\textern void redwood_nvt_init(void);\n"
            "\textern void redwood_mtkkeys_init(void);\n"
            "\textern void redwood_vibr_init(void);\n"
            "\textern void redwood_torch_init(void);\n"
            "\tredwood_nvt_init();\n"
            "\tredwood_mtkkeys_init();\n"
            "\tredwood_vibr_init();\n"
            "\tredwood_torch_init();\n"
            + anchor
        )
        sufs_txt = sufs_txt.replace(anchor, rmx_init, 1)
        sufs_p.write_text(sufs_txt)
        print("Wired RMX2001 input/vibr/torch init in sweet_ufs.c")

    # 6. Expose a helper to call RMX2001 init directly from bsd_init / begonia_ufs too
    bufs_p = bsd_dev / "begonia_ufs.c"
    bufs_txt = bufs_p.read_text()
    if "rmx2001_mt6785_init_hook" not in bufs_txt:
        anchor = "\tsu.ready = true;\n"
        if anchor in bufs_txt:
            hook = (
                "\t/* rmx2001_mt6785_init_hook */\n"
                "\t{\n"
                "\t\textern void redwood_nvt_init(void);\n"
                "\t\textern void redwood_mtkkeys_init(void);\n"
                "\t\textern void redwood_vibr_init(void);\n"
                "\t\textern void redwood_torch_init(void);\n"
                "\t\tredwood_nvt_init();\n"
                "\t\tredwood_mtkkeys_init();\n"
                "\t\tredwood_vibr_init();\n"
                "\t\tredwood_torch_init();\n"
                "\t}\n"
                + anchor
            )
            bufs_txt = bufs_txt.replace(anchor, hook, 1)
            bufs_p.write_text(bufs_txt)
            print("Wired RMX2001 init hook inside begonia_ufs.c")


if __name__ == "__main__":
    main()
