#!/usr/bin/env bash
# =============================================================================
# 在 CI 中对 ztc1997 GKI 5.10 的 gki_defconfig 做批量修改（幂等）
# 用法: patch-config.sh <kernel_dir>
# =============================================================================
set -euo pipefail

K=${1:?用法: patch-config.sh <kernel_dir>}
DEF="$K/arch/arm64/configs/gki_defconfig"
[ -f "$DEF" ] || { echo "找不到 $DEF"; exit 1; }

strip() { sed -i "/^$1=/d; /^# $1 is not set/d" "$DEF"; }
off()   { strip "$1"; printf '# %s is not set\n' "$1" >> "$DEF"; }
on()    { strip "$1"; printf '%s=y\n' "$1" >> "$DEF"; }
str()   { strip "$1"; printf '%s="%s"\n' "$1" "$2" >> "$DEF"; }

echo ">> 1) 去掉调试脚手架（缩小 Image / 加快构建 / 避免 KASAN 拖慢）"
for s in CONFIG_KASAN CONFIG_KASAN_HW_TAGS CONFIG_KASAN_INLINE \
         CONFIG_PAGE_OWNER CONFIG_DEBUG_INFO CONFIG_DEBUG_INFO_DWARF4 \
         CONFIG_DEBUG_INFO_BTF CONFIG_INIT_ON_ALLOC_DEFAULT_ON \
         CONFIG_KALLSYMS_ALL CONFIG_SCHED_DEBUG CONFIG_SCHEDSTATS; do
  off "$s"
done

echo ">> 2) 关闭 TRIM_UNUSED_KSYMS / LOCALVERSION_AUTO，保留 vendor 导出符号与可控版本号"
off CONFIG_TRIM_UNUSED_KSYMS
off CONFIG_LOCALVERSION_AUTO

echo ">> 2b) 禁用 KernelSU（ztc1997 的 KSU Kconfig 默认 y，必须显式关掉）"
off CONFIG_KSU
off CONFIG_KSU_DEBUG

echo ">> 3) LOCALVERSION 对齐官方 GKI（xaga vendor_dlkm 模块 vermagic 需要 -android12-9）"
str CONFIG_LOCALVERSION "-android12-9"

echo ">> 4) PELT 半衰期 16ms -> 12ms（若内核树支持该选项）"
if grep -rq 'PELT_UTIL_HALFLIFE_12' "$K/kernel" "$K/arch" "$K/init" 2>/dev/null; then
  strip CONFIG_PELT_UTIL_HALFLIFE_8
  strip CONFIG_PELT_UTIL_HALFLIFE_16
  strip CONFIG_PELT_UTIL_HALFLIFE_32
  strip CONFIG_PELT_UTIL_HALFLIFE_DEFAULT
  on CONFIG_PELT_UTIL_HALFLIFE_12
else
  echo "   未找到 PELT_UTIL_HALFLIFE_12，跳过"
fi

echo ">> 5) BBR（可选配置；保留 CUBIC 兜底）"
if [ -f "$K/net/ipv4/tcp_bbr.c" ]; then
  on CONFIG_TCP_CONG_ADVANCED
  on CONFIG_TCP_CONG_BBR
  str CONFIG_DEFAULT_TCP_CONG "bbr"
else
  echo "   未找到 tcp_bbr.c，跳过"
fi

echo ">> 结果:"
grep -E 'KASAN|PAGE_OWNER|DEBUG_INFO=|INIT_ON_ALLOC|KALLSYMS_ALL|SCHED_DEBUG|SCHEDSTATS|TRIM_UNUSED|LOCALVERSION|PELT_UTIL|TCP_CONG' "$DEF" || true
#!/usr/bin/env bash
# =============================================================================
# 在 CI 中对 ztc1997 GKI 5.10 的 gki_defconfig 做批量修改（幂等）
# 用法: patch-config.sh <kernel_dir>
# =============================================================================
set -euo pipefail

K=${1:?用法: patch-config.sh <kernel_dir>}
DEF="$K/arch/arm64/configs/gki_defconfig"
[ -f "$DEF" ] || { echo "找不到 $DEF"; exit 1; }

strip() { sed -i "/^$1=/d; /^# $1 is not set/d" "$DEF"; }
off()   { strip "$1"; printf '# %s is not set\n' "$1" >> "$DEF"; }
on()    { strip "$1"; printf '%s=y\n' "$1" >> "$DEF"; }
str()   { strip "$1"; printf '%s="%s"\n' "$1" "$2" >> "$DEF"; }

echo ">> 1) 去掉调试脚手架（缩小 Image / 加快构建 / 避免 KASAN 拖慢）"
for s in CONFIG_KASAN CONFIG_KASAN_HW_TAGS CONFIG_KASAN_INLINE \
         CONFIG_PAGE_OWNER CONFIG_DEBUG_INFO CONFIG_DEBUG_INFO_DWARF4 \
         CONFIG_DEBUG_INFO_BTF CONFIG_INIT_ON_ALLOC_DEFAULT_ON \
         CONFIG_KALLSYMS_ALL CONFIG_SCHED_DEBUG CONFIG_SCHEDSTATS; do
  off "$s"
done

echo ">> 2) 关闭 TRIM_UNUSED_KSYMS / LOCALVERSION_AUTO，保留 vendor 导出符号与可控版本号"
off CONFIG_TRIM_UNUSED_KSYMS
off CONFIG_LOCALVERSION_AUTO

echo ">> 3) LOCALVERSION 对齐官方 GKI（xaga vendor_dlkm 模块 vermagic 需要 -android12-9）"
str CONFIG_LOCALVERSION "-android12-9"

echo ">> 4) PELT 半衰期 16ms -> 12ms（若内核树支持该选项）"
if grep -rq 'PELT_UTIL_HALFLIFE_12' "$K/kernel" "$K/arch" "$K/init" 2>/dev/null; then
  strip CONFIG_PELT_UTIL_HALFLIFE_8
  strip CONFIG_PELT_UTIL_HALFLIFE_16
  strip CONFIG_PELT_UTIL_HALFLIFE_32
  strip CONFIG_PELT_UTIL_HALFLIFE_DEFAULT
  on CONFIG_PELT_UTIL_HALFLIFE_12
else
  echo "   未找到 PELT_UTIL_HALFLIFE_12，跳过"
fi

echo ">> 5) BBR（可选配置；保留 CUBIC 兜底）"
if [ -f "$K/net/ipv4/tcp_bbr.c" ]; then
  on CONFIG_TCP_CONG_ADVANCED
  on CONFIG_TCP_CONG_BBR
  str CONFIG_DEFAULT_TCP_CONG "bbr"
else
  echo "   未找到 tcp_bbr.c，跳过"
fi

echo ">> 结果:"
grep -E 'KASAN|PAGE_OWNER|DEBUG_INFO=|INIT_ON_ALLOC|KALLSYMS_ALL|SCHED_DEBUG|SCHEDSTATS|TRIM_UNUSED|LOCALVERSION|PELT_UTIL|TCP_CONG' "$DEF" || true
