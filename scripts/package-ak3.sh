#!/usr/bin/env bash
# =============================================================================
# 把编译产物 Image 打包成可刷入的 AnyKernel3 zip
#   用法: package-ak3.sh <kernel_dir> [tag]
#   产物: ./out/ak3-<version>-<tag>.zip
# =============================================================================
set -euo pipefail

K=${1:?用法: package-ak3.sh <kernel_dir> [tag]}
TAG=${2:-build}
ROOT=$PWD

IMG=$(ls "$K"/out/arch/arm64/boot/Image "$K"/out/dist/Image 2>/dev/null | head -1 || true)
[ -n "${IMG:-}" ] && [ -f "$IMG" ] || { echo "找不到 Image"; exit 1; }
echo ">> Image: $IMG ($(du -h "$IMG" | cut -f1))"

work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
cd "$work"

echo ">> 下载 AnyKernel3 模板"
curl -fsSL -o ak3.zip https://github.com/osm0sis/AnyKernel3/archive/refs/heads/master.zip
unzip -q ak3.zip
d=$(find . -maxdepth 1 -type d -name 'AnyKernel3-*' | head -1)
[ -d "$d" ] || { echo "AnyKernel3 解压失败"; exit 1; }

cp "$IMG" "$d/Image"

cat > "$d/anykernel.sh" <<'AK3EOF'
### AnyKernel3 Ramdisk Mod Script
## 由 CI 生成 — GKI 5.10 kernel-only 替换（xaga / AnyKernel3 v3）

properties() { '
kernel.string=GKI 5.10 ztc1997 build (CI)
do.devicecheck=0
do.modules=0
do.systemless=1
do.cleanup=1
do.cleanuponabort=0
device.name1=
'; }

BLOCK=boot;
IS_SLOT_DEVICE=auto;
RAMDISK_COMPRESSION=auto;
PATCH_VBMETA_FLAG=auto;

has_part() {
  ls /dev/block/by-name/$1* /dev/block/bootdevice/by-name/$1* >/dev/null 2>&1;
}
if ! has_part boot && has_part init_boot; then
  BLOCK=init_boot;
fi

. tools/ak3-core.sh;

split_boot;
flash_boot;
AK3EOF

ver=$(strings "$IMG" | grep -m1 '^Linux version ' | awk '{print $3}' || echo unknown)
mkdir -p "$ROOT/out"
OUT="$ROOT/out/ak3-${ver}-${TAG}.zip"
( cd "$d" && zip -rq9 "$OUT" . )

echo ">> 打包完成: $OUT ($(du -h "$OUT" | cut -f1))"
sha256sum "$OUT" | tee "$OUT.sha256"
