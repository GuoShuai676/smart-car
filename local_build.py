#!/usr/bin/env python3
"""
Local Linux Arm Compiler 6 (armclang 6.24) builder for RT1064 Keil MDK project.
Parses demo/mdk/rt1064.uvprojx (target: nor_sdram_zf_dtcm) directly and builds
demo/mdk/Objects/rt1064.axf + .hex in parallel (~3-5s clean, <1s incremental).
"""
import os
import sys
import time
import shutil
import subprocess
import xml.etree.ElementTree as ET
from concurrent.futures import ThreadPoolExecutor, as_completed

ARM_BIN = "/home/ian/.vcpkg/artifacts/2139c4c6/compilers.arm.armclang/6.24.0/bin"
ARMCLANG = os.path.join(ARM_BIN, "armclang")
ARMLINK = os.path.join(ARM_BIN, "armlink")
FROMELF = os.path.join(ARM_BIN, "fromelf")

MDK_DIR = "/home/ian/智能车/demo/mdk"
UVPROJX = os.path.join(MDK_DIR, "rt1064.uvprojx")
OBJ_DIR = os.path.join(MDK_DIR, "Objects_linux")
OUT_AXF = os.path.join(MDK_DIR, "Objects", "rt1064.axf")
OUT_HEX = os.path.join(MDK_DIR, "Objects", "rt1064.hex")


def norm_win_path(p):
    return os.path.normpath(os.path.join(MDK_DIR, p.replace("\\", "/")))


def parse_defines(s):
    res = []
    for item in (s or "").split(","):
        item = item.strip()
        if not item:
            continue
        # normalize "FOO =1" -> "FOO=1"
        if "=" in item:
            k, v = item.split("=", 1)
            item = f"{k.strip()}={v.strip()}"
        res.append(f"-D{item}")
    return res


def main():
    t0 = time.time()
    clean = "--clean" in sys.argv
    if clean and os.path.exists(OBJ_DIR):
        shutil.rmtree(OBJ_DIR)
    os.makedirs(OBJ_DIR, exist_ok=True)
    os.makedirs(os.path.dirname(OUT_AXF), exist_ok=True)

    tree = ET.parse(UVPROJX)
    target = None
    for t in tree.findall(".//Target"):
        if t.findtext("TargetName") == "nor_sdram_zf_dtcm":
            target = t
            break
    if target is None:
        print("ERROR: Target nor_sdram_zf_dtcm not found")
        return 1

    cads = target.find(".//Cads")
    aads = target.find(".//Aads")
    ldads = target.find(".//LDads")

    c_defines = parse_defines(cads.findtext(".//Define")) + ["-D__MICROLIB"]
    a_defines = parse_defines(aads.findtext(".//Define")) + ["-D__MICROLIB"]
    inc_compat = os.path.join(OBJ_DIR, "inc_compat")
    os.makedirs(inc_compat, exist_ok=True)
    compat_hdr = os.path.join(inc_compat, "EVKMIMXRT1064_FLEXSPI_NOR_CONFIG.h")
    real_hdr = norm_win_path("../../libraries/sdk/xip/evkmimxrt1064_flexspi_nor_config.h")
    if not os.path.exists(compat_hdr):
        os.symlink(real_hdr, compat_hdr)
    inc_paths = [f"-I{inc_compat}"] + [
        f"-I{norm_win_path(p.strip())}"
        for p in (cads.findtext(".//IncludePath") or "").split(";")
        if p.strip()
    ]
    scatter = norm_win_path(ldads.findtext(".//ScatterFile").strip())

    # Collect source files and prebuilt libs
    c_files = []
    s_files = []
    lib_files = []
    for g in target.findall(".//Group"):
        if g.findtext("GroupOption/CommonProperty/IncludeInBuild") == "0":
            continue
        for f in g.findall(".//File"):
            if f.findtext("FileOption/CommonProperty/IncludeInBuild") == "0":
                continue
            fp = f.findtext("FilePath")
            if not fp:
                continue
            full = norm_win_path(fp)
            low = full.lower()
            if low.endswith(".c"):
                c_files.append(full)
            elif low.endswith(".s"):
                s_files.append(full)
            elif low.endswith(".lib") or low.endswith(".a"):
                lib_files.append(full)

    # Check latest header mtime in demo/user/inc for safe incremental rebuild of demo/user/src
    user_inc_dir = os.path.normpath(os.path.join(MDK_DIR, "../user/inc"))
    latest_user_h = 0.0
    if os.path.isdir(user_inc_dir):
        for fn in os.listdir(user_inc_dir):
            p = os.path.join(user_inc_dir, fn)
            if os.path.isfile(p):
                latest_user_h = max(latest_user_h, os.path.getmtime(p))

    common_c_flags = [
        "--target=arm-arm-none-eabi",
        "-mcpu=cortex-m7",
        "-mfpu=fpv5-d16",
        "-mfloat-abi=hard",
        "-mthumb",
        "-std=c99",
        "-Oz",
        "-ffunction-sections",
        "-fdata-sections",
        "-fno-common",
        "-ffreestanding",
        "-fno-builtin",
        "-fshort-enums",
        "-fshort-wchar",
        "-Wno-invalid-source-encoding",
        "-Wno-parentheses-equality",
        "-Wno-nonportable-include-path",
        "-g",
    ] + c_defines + inc_paths

    common_s_flags = [
        "--target=arm-arm-none-eabi",
        "-mcpu=cortex-m7",
        "-mfpu=fpv5-d16",
        "-mfloat-abi=hard",
        "-mthumb",
        "-x", "assembler-with-cpp",
        "-g",
    ] + a_defines + inc_paths

    jobs = []
    objs = []
    used_names = {}

    def obj_path_for(src):
        base = os.path.basename(src)
        stem = os.path.splitext(base)[0]
        cnt = used_names.get(stem, 0)
        used_names[stem] = cnt + 1
        name = f"{stem}.o" if cnt == 0 else f"{stem}_{cnt}.o"
        return os.path.join(OBJ_DIR, name)

    for src in c_files:
        obj = obj_path_for(src)
        objs.append(obj)
        need = clean or not os.path.exists(obj)
        if not need:
            om = os.path.getmtime(obj)
            sm = os.path.getmtime(src)
            if sm > om or ("/demo/user/" in src and latest_user_h > om):
                need = True
        if need:
            jobs.append((src, obj, [ARMCLANG, "-c"] + common_c_flags + [src, "-o", obj]))

    for src in s_files:
        obj = obj_path_for(src)
        objs.append(obj)
        if clean or not os.path.exists(obj) or os.path.getmtime(src) > os.path.getmtime(obj):
            jobs.append((src, obj, [ARMCLANG, "-c"] + common_s_flags + [src, "-o", obj]))

    print(f">>> 本地 ArmClang 6.24 编译: 共 {len(objs)} 个目标文件，需编译 {len(jobs)} 个...")
    errors = []

    def run_job(item):
        src, obj, cmd = item
        r = subprocess.run(cmd, capture_output=True, text=True)
        return src, r.returncode, r.stdout, r.stderr

    if jobs:
        with ThreadPoolExecutor(max_workers=os.cpu_count() or 8) as ex:
            futs = [ex.submit(run_job, j) for j in jobs]
            for fut in as_completed(futs):
                src, rc, out, err = fut.result()
                if rc != 0:
                    errors.append((src, out, err))
                elif err.strip():
                    # print warnings for demo/user files only
                    if "/demo/user/" in src:
                        print(f"[WARN {os.path.basename(src)}]\n{err.strip()}")

    if errors:
        for src, out, err in errors[:5]:
            print(f"=== ERROR compiling {src} ===\n{err}\n{out}")
        print(f"编译失败：{len(errors)} 个文件出错")
        return 1

    print(f">>> 链接 {OUT_AXF} ...")
    link_cmd = [
        ARMLINK,
        "--cpu=Cortex-M7.fp.dp",
        "--library_type=microlib",
        f"--scatter={scatter}",
        "--strict",
        "--remove",
        "--entry=Reset_Handler",
        "--summary_stderr",
        "--info=summarysizes",
        "-o", OUT_AXF,
    ] + objs + lib_files

    r = subprocess.run(link_cmd, capture_output=True, text=True)
    if r.returncode != 0:
        print("=== LINK ERROR ===")
        print(r.stderr)
        print(r.stdout)
        return 1
    if r.stderr.strip():
        print(r.stderr.strip())

    # Generate Intel HEX
    r2 = subprocess.run([FROMELF, "--i32combined", "--output", OUT_HEX, OUT_AXF], capture_output=True, text=True)
    if r2.returncode != 0:
        print("fromelf warn:", r2.stderr)

    print(f"✅ 本地编译成功！耗时 {time.time() - t0:.2f}s -> {OUT_AXF}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
