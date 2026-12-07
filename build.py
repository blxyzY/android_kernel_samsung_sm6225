#!/usr/bin/env python3
"""
ProjectZesT Kernel Builder for Samsung Galaxy A23 (SM-A235F/M/N - sm6225 / khaje)

Examples:
  python3 build.py --root --pack-boot
  python3 build.py --nonroot --pack-boot
  python3 build.py --root --overclock --thinlto --pack-boot --ak3
  python3 build.py --nonroot --overclock --pack-boot
  python3 build.py --all --pack-boot --ak3
"""

from __future__ import annotations

import argparse
import datetime
import hashlib
import os
import shutil
import subprocess
import sys
from pathlib import Path

KERNEL_DIR = Path(__file__).resolve().parent
BASE_DEFCONFIG = "a23_eur_open_defconfig"
FRAGMENTS_DIR = KERNEL_DIR / "arch" / "arm64" / "configs" / "fragments"

NEUTRON_CLANG_URL = (
    "https://github.com/Neutron-Toolchains/clang-build-catalogue/releases/download/"
    "26052026/neutron-clang-26052026.tar.zst"
)

# Exact Samsung Galaxy A23 (SM-A235F / sm6225) boot.img v2 header parameters
A23_BOOT_CONFIG = {
    "header_version": "2",
    "base": "0x00000000",
    "kernel_offset": "0x00008000",
    "ramdisk_offset": "0x02000000",
    "second_offset": "0x00000000",
    "dtb_offset": "0x01f00000",
    "tags_offset": "0x01e00000",
    "board": "SRPUK11C014",
    "pagesize": "4096",
    "os_version": "11.0.0",
    "cmdline": (
        "console=null androidboot.hardware=qcom androidboot.memcg=1 "
        "lpm_levels.sleep_disabled=1 video=vfb:640x400,bpp=32,memsize=3072000 "
        "msm_rtb.filter=0x237 service_locator.enable=1 "
        "androidboot.usbcontroller=4e00000.dwc3 swiotlb=2048 loop.max_part=7 "
        "cgroup.memory=nokmem,nosocket firmware_class.path=/vendor/firmware_mnt/image "
        "printk.devkmsg=on"
    ),
}


def run(cmd: list[str], env: dict[str, str] | None = None, cwd: Path | None = None) -> None:
    print(f"\n>>> {' '.join(str(c) for c in cmd)}", flush=True)
    subprocess.run(cmd, env=env, cwd=cwd, check=True)


def ensure_neutron_clang(clang_dir: Path) -> Path:
    clang_bin = clang_dir / "bin" / "clang"
    if clang_bin.is_file():
        print(f"[Toolchain] Using existing Clang at {clang_dir}", flush=True)
        return clang_dir

    clang_dir.mkdir(parents=True, exist_ok=True)
    archive = clang_dir.parent / "neutron-clang-26052026.tar.zst"
    if not archive.is_file():
        print(f"[Toolchain] Downloading Neutron Clang 26052026...", flush=True)
        run(["wget", "-q", "-O", str(archive), NEUTRON_CLANG_URL])

    print(f"[Toolchain] Extracting {archive.name} into {clang_dir}...", flush=True)
    run(["tar", "--zstd", "-xf", str(archive), "-C", str(clang_dir)])

    # Handle case where tarball extracts into a nested subdirectory
    if not clang_bin.is_file():
        nested = list(clang_dir.glob("*/bin/clang"))
        if nested:
            return nested[0].parent.parent
        raise FileNotFoundError(f"clang binary not found inside {clang_dir}")
    return clang_dir


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def build_variant(
    *,
    variant_name: str,
    enable_root: bool,
    enable_oc: bool,
    enable_thinlto: bool,
    extra_fragments: list[Path],
    clang_dir: Path,
    out_dir: Path,
    dist_dir: Path,
    device: str,
    jobs: int,
    clean: bool,
    pack_boot: bool,
    pack_dtbo: bool,
    pack_ak3: bool,
    localversion: str | None,
) -> list[Path]:
    print("\n" + "=" * 68)
    print(f" Building ProjectZesT [{variant_name}] for {device}")
    print(f"   Root (KSU+SUSFS) : {enable_root}")
    print(f"   Overclock        : {enable_oc}")
    print(f"   ThinLTO          : {enable_thinlto}")
    print("=" * 68, flush=True)

    if clean and out_dir.exists():
        shutil.rmtree(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    dist_dir.mkdir(parents=True, exist_ok=True)

    # Assemble temporary merged defconfig
    temp_defconfig_name = f"temp_{variant_name.replace('-', '_')}_defconfig"
    temp_defconfig_path = KERNEL_DIR / "arch" / "arm64" / "configs" / temp_defconfig_name

    frag_list: list[Path] = [
        KERNEL_DIR / "arch" / "arm64" / "configs" / BASE_DEFCONFIG,
        FRAGMENTS_DIR / ("root.config" if enable_root else "nonroot.config"),
        FRAGMENTS_DIR / ("overclock.config" if enable_oc else "balanced.config"),
        FRAGMENTS_DIR / ("thinlto.config" if enable_thinlto else "nolto.config"),
        *extra_fragments,
    ]

    merged_lines: list[str] = []
    for fp in frag_list:
        if not fp.is_file():
            raise FileNotFoundError(f"Config fragment not found: {fp}")
        merged_lines.append(f"# --- Fragment: {fp.name} ---")
        merged_lines.append(fp.read_text(encoding="utf-8"))

    suffix = localversion if localversion is not None else f"-ProjectZesT-{variant_name}"
    merged_lines.append(f'CONFIG_LOCALVERSION="{suffix}"')
    merged_lines.append("# CONFIG_LOCALVERSION_AUTO is not set")
    temp_defconfig_path.write_text("\n".join(merged_lines) + "\n", encoding="utf-8")

    env = os.environ.copy()
    env["ARCH"] = "arm64"
    env["SUBARCH"] = "arm64"
    env["PATH"] = f"{clang_dir / 'bin'}:{env.get('PATH', '')}"
    env["KBUILD_BUILD_USER"] = env.get("KBUILD_BUILD_USER", "ProjectZesT")
    env["KBUILD_BUILD_HOST"] = env.get("KBUILD_BUILD_HOST", "ProjectZesT")

    dtc_ext = KERNEL_DIR / "tools" / "dtc"
    make_args = [
        "make",
        f"-j{jobs}",
        "-C",
        str(KERNEL_DIR),
        f"O={out_dir}",
        "ARCH=arm64",
        "CC=clang",
        "LD=ld.lld",
        "AR=llvm-ar",
        "NM=llvm-nm",
        "OBJCOPY=llvm-objcopy",
        "OBJDUMP=llvm-objdump",
        "STRIP=llvm-strip",
        "CROSS_COMPILE=aarch64-linux-gnu-",
        "CROSS_COMPILE_ARM32=arm-linux-gnueabi-",
        "LLVM=1",
        "LLVM_IAS=1",
        "CONFIG_BUILD_ARM64_DT_OVERLAY=y",
        "CONFIG_SECTION_MISMATCH_WARN_ONLY=y",
        "KCFLAGS=-w",
    ]
    if dtc_ext.is_file():
        make_args.append(f"DTC_EXT={dtc_ext}")

    try:
        run([*make_args, temp_defconfig_name], env=env)
    finally:
        if temp_defconfig_path.exists():
            temp_defconfig_path.unlink()

    build_targets = ["Image"]
    if pack_dtbo:
        build_targets.append("dtbs")
    run([*make_args, *build_targets], env=env)

    image_path = out_dir / "arch" / "arm64" / "boot" / "Image"
    if not image_path.is_file():
        # Fallback to Image.gz if Image was not generated
        gz_path = out_dir / "arch" / "arm64" / "boot" / "Image.gz"
        if gz_path.is_file():
            image_path = gz_path
        else:
            raise FileNotFoundError(f"Compiled kernel Image not found in {out_dir}/arch/arm64/boot/")

    artifacts: list[Path] = []
    date_tag = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%d")

    # Copy raw Image to dist
    out_image = dist_dir / f"Image-{device}-{variant_name}"
    shutil.copy2(image_path, out_image)
    artifacts.append(out_image)

    # Pack boot.img separately (exact filename: boot.img)
    if pack_boot:
        boot_img = pack_boot_image(
            image_path=image_path,
            out_path=dist_dir / "boot.img",
            enable_oc=enable_oc,
        )
        artifacts.append(boot_img)

    # Pack dtbo.img separately (exact filename: dtbo.img)
    if pack_dtbo:
        dtbo_img = pack_dtbo_image(
            out_dir=out_dir,
            out_path=dist_dir / "dtbo.img",
            device=device,
        )
        artifacts.append(dtbo_img)

    # Pack AnyKernel3 zip (raw Image ONLY — never bundled with boot.img/dtbo.img)
    if pack_ak3:
        ak3_zip = pack_anykernel3(
            image_path=image_path,
            out_path=dist_dir / f"ProjectZesT-{device}-{variant_name}-{date_tag}.zip",
            device=device,
        )
        artifacts.append(ak3_zip)

    print(f"\n[Done] Variant '{variant_name}' artifacts:")
    for a in artifacts:
        print(f"  - {a.name} ({a.stat().st_size // 1024} KB) sha256={sha256_file(a)[:16]}...")
    return artifacts


def pack_boot_image(*, image_path: Path, out_path: Path, enable_oc: bool = False) -> Path:
    mkbootimg = KERNEL_DIR / "mkbootimg" / "mkbootimg.py"
    ramdisk = KERNEL_DIR / "boot" / "ramdisk"
    dtb = KERNEL_DIR / "boot" / ("dtb-oc" if enable_oc else "dtb")

    for req in (mkbootimg, ramdisk, dtb):
        if not req.is_file():
            raise FileNotFoundError(f"Required boot asset missing: {req}")

    patch_level = datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m")
    cmd = [
        sys.executable,
        str(mkbootimg),
        "--header_version", A23_BOOT_CONFIG["header_version"],
        "--kernel", str(image_path),
        "--ramdisk", str(ramdisk),
        "--dtb", str(dtb),
        "--cmdline", A23_BOOT_CONFIG["cmdline"],
        "--base", A23_BOOT_CONFIG["base"],
        "--kernel_offset", A23_BOOT_CONFIG["kernel_offset"],
        "--ramdisk_offset", A23_BOOT_CONFIG["ramdisk_offset"],
        "--second_offset", A23_BOOT_CONFIG["second_offset"],
        "--dtb_offset", A23_BOOT_CONFIG["dtb_offset"],
        "--tags_offset", A23_BOOT_CONFIG["tags_offset"],
        "--board", A23_BOOT_CONFIG["board"],
        "--pagesize", A23_BOOT_CONFIG["pagesize"],
        "--os_version", A23_BOOT_CONFIG["os_version"],
        "--os_patch_level", patch_level,
        "--output", str(out_path),
    ]
    run(cmd)
    sign_image_avb(out_path, partition_name="boot", partition_size=100663296)
    return out_path


def sign_image_avb(image_path: Path, *, partition_name: str, partition_size: int) -> None:
    avbtool = KERNEL_DIR / "mkbootimg" / "avbtool.py"
    avb_key = KERNEL_DIR / "mkbootimg" / "testkey_rsa4096.pem"
    for req in (avbtool, avb_key):
        if not req.is_file():
            raise FileNotFoundError(f"Required AVB asset missing: {req}")

    cmd = [
        sys.executable,
        str(avbtool),
        "add_hash_footer",
        "--image", str(image_path),
        "--partition_size", str(partition_size),
        "--partition_name", partition_name,
        "--hash_algorithm", "sha256",
        "--algorithm", "SHA256_RSA4096",
        "--key", str(avb_key),
    ]
    run(cmd)


def pack_dtbo_image(*, out_dir: Path, out_path: Path, device: str) -> Path:
    # SolsticeKernel ships prebuilt boot/dtb (no vendor/qcom/khaje*.dtsi in tree),
    # so use the prebuilt 5-entry SM-A235F patched DTBO (r00/r01/r08/r09 + SPU)
    # when present instead of falling back to a single-entry SPU-only overlay.
    prebuilt_dtbo = KERNEL_DIR / "boot" / "dtbo.img"
    if prebuilt_dtbo.is_file():
        shutil.copy2(prebuilt_dtbo, out_path)
        sign_image_avb(out_path, partition_name="dtbo", partition_size=8388608)
        return out_path

    mkdtboimg = KERNEL_DIR / "mkbootimg" / "mkdtboimg.py"
    if not mkdtboimg.is_file():
        raise FileNotFoundError(f"Required mkdtboimg tool missing: {mkdtboimg}")

    dts_samsung = out_dir / "arch" / "arm64" / "boot" / "dts" / "samsung"
    dtbo_files = sorted(dts_samsung.rglob(f"{device}_*.dtbo"))
    if not dtbo_files:
        raise FileNotFoundError(f"No compiled {device}_*.dtbo files found under {dts_samsung}")
    spu_overlays = sorted(dts_samsung.rglob("khaje-sec-system-update-overlay.dtbo"))
    for spu in spu_overlays:
        if spu not in dtbo_files:
            dtbo_files.append(spu)

    cmd = [
        sys.executable,
        str(mkdtboimg),
        "create",
        str(out_path),
        "--page_size=4096",
        *[str(p) for p in dtbo_files],
    ]
    run(cmd)
    sign_image_avb(out_path, partition_name="dtbo", partition_size=8388608)
    return out_path


def pack_anykernel3(*, image_path: Path, out_path: Path, device: str) -> Path:
    ak3_dir = KERNEL_DIR / "AnyKernel3"
    if not ak3_dir.is_dir():
        raise FileNotFoundError(
            f"AnyKernel3 directory not found at {ak3_dir}. Clone AnyKernel3 first or omit --ak3."
        )
    stage = KERNEL_DIR / "out" / "ak3_stage"
    if stage.exists():
        shutil.rmtree(stage)
    shutil.copytree(ak3_dir, stage, ignore=shutil.ignore_patterns(".git", "*.zip"))

    # Clean upstream osm0sis sample ramdisk/patch/modules folders so only raw Image is flashed
    for sample_dir in ("ramdisk", "patch", "modules"):
        d = stage / sample_dir
        if d.is_dir():
            shutil.rmtree(d)

    # AnyKernel3 zip carries raw compiled Image ONLY (boot.img & dtbo.img are released separately)
    shutil.copy2(image_path, stage / "Image")

    # Write clean Galaxy A23 (SM-A235F/M/N - sm6225) anykernel.sh (fixes OMAP template BLOCK error)
    ak3_sh = stage / "anykernel.sh"
    ak3_script = f"""### AnyKernel3 Ramdisk Mod Script
## osm0sis @ xda-developers

### AnyKernel setup
properties() {{ '
kernel.string=ProjectZesT Kernel for Samsung Galaxy A23 (sm6225)
do.devicecheck=1
do.modules=0
do.systemless=1
do.cleanup=1
do.cleanuponabort=0
device.name1={device}
device.name2=a23nsxx
device.name3=a23n
device.name4=a23ub
device.name5=a23xq
supported.versions=
supported.patchlevels=
supported.vendorpatchlevels=
'; }}

### AnyKernel install
BLOCK=auto;
IS_SLOT_DEVICE=0;
RAMDISK_COMPRESSION=auto;
PATCH_VBMETA_FLAG=auto;

# import functions/variables and setup patching - see for reference (DO NOT REMOVE)
. tools/ak3-core.sh;

# boot install (raw Image only — preserves existing ramdisk & dtb)
split_boot;
flash_boot;
"""
    ak3_sh.write_text(ak3_script, encoding="utf-8")
    ak3_sh.chmod(0o755)

    if out_path.exists():
        out_path.unlink()
    base_name = str(out_path.with_suffix(""))
    shutil.make_archive(base_name, "zip", root_dir=stage)
    shutil.rmtree(stage)
    return out_path


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description="ProjectZesT multi-variant Python kernel builder (Galaxy A23 / sm6225)"
    )
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--root", action="store_true", help="Build Root variant (KernelSU + SUSFS)")
    mode.add_argument("--nonroot", action="store_true", help="Build Non-Root variant (clean stock SELinux)")
    mode.add_argument(
        "--all",
        action="store_true",
        help="Build ALL 4 variants: root, nonroot, root-oc, nonroot-oc",
    )

    p.add_argument("--overclock", "--oc", dest="overclock", action="store_true", help="Enable Overclock / Performance profile")
    p.add_argument("--thinlto", action="store_true", help="Enable Clang ThinLTO")
    p.add_argument("--extra-config", action="append", default=[], help="Additional Kconfig fragment path(s)")
    p.add_argument("--device", default="a23", help="Target device codename (default: a23)")
    p.add_argument("--localversion", default=None, help="Override CONFIG_LOCALVERSION suffix")
    p.add_argument("--clang-dir", default=str(KERNEL_DIR / "neutron-clang"), help="Path to Neutron Clang toolchain")
    p.add_argument("--out-dir", default=str(KERNEL_DIR / "out"), help="Kernel build output directory")
    p.add_argument("--dist-dir", default=str(KERNEL_DIR / "dist"), help="Final release artifacts directory")
    p.add_argument("-j", "--jobs", type=int, default=os.cpu_count() or 4, help="Parallel build jobs")
    p.add_argument("--clean", action="store_true", help="Clean output directory before build")
    p.add_argument("--pack-boot", action="store_true", help="Pack flashable boot.img separately")
    p.add_argument("--pack-dtbo", action="store_true", help="Pack flashable dtbo.img separately")
    p.add_argument("--ak3", action="store_true", help="Pack AnyKernel3 flashable .zip (raw Image only)")
    return p.parse_args()


def main() -> int:
    args = parse_args()
    clang_dir = ensure_neutron_clang(Path(args.clang_dir).resolve())
    out_dir = Path(args.out_dir).resolve()
    dist_dir = Path(args.dist_dir).resolve()
    extra_frags = [Path(x).resolve() for x in args.extra_config]

    if args.all:
        plan = [
            ("root", True, False),
            ("nonroot", False, False),
            ("root-oc", True, True),
            ("nonroot-oc", False, True),
        ]
    else:
        enable_root = True if args.root or not args.nonroot else False
        vname = ("root" if enable_root else "nonroot") + ("-oc" if args.overclock else "")
        plan = [(vname, enable_root, args.overclock)]

    all_artifacts: list[Path] = []
    for vname, is_root, is_oc in plan:
        arts = build_variant(
            variant_name=vname,
            enable_root=is_root,
            enable_oc=is_oc,
            enable_thinlto=args.thinlto,
            extra_fragments=extra_frags,
            clang_dir=clang_dir,
            out_dir=out_dir / vname if args.all else out_dir,
            dist_dir=dist_dir / vname if args.all else dist_dir,
            device=args.device,
            jobs=args.jobs,
            clean=args.clean,
            pack_boot=args.pack_boot,
            pack_dtbo=args.pack_dtbo,
            pack_ak3=args.ak3,
            localversion=args.localversion,
        )
        all_artifacts.extend(arts)

    # Write SHA256SUMS.txt
    sums_path = dist_dir / "SHA256SUMS.txt"
    with sums_path.open("w", encoding="utf-8") as f:
        for a in all_artifacts:
            f.write(f"{sha256_file(a)}  {a.name}\n")
    print(f"\n[All Done] SHA256SUMS written to {sums_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
