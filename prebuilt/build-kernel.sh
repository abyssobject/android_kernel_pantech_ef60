#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
#
# Rebuild the prebuilt kernel of this directory (zImage + QCDT dt.img) from the kernel source
# that this directory is part of.
#   prebuilt/build-kernel.sh [output dir]      (default: out-ef60 in the kernel source)
# VERSION names the source commit of the files here (tag ef60-67060ed1c). Needs an ARM
# cross compiler (arm-linux-gnueabihf-, e.g. Ubuntu gcc-arm-linux-gnueabihf), python3 and the
# usual kernel build tools. The files are written next to this script; the boot image itself is
# packed by the ROM build (device/pantech/msm8974-common/mkbootimg.mk), with the kernel command line from
# BOARD_KERNEL_CMDLINE of device/pantech/ef60/BoardConfig.mk (nothing here sets it).
#
# Configuration: qcom_defconfig + ef60_android.config + ef60_size.config + ef60_audio.config.
# Device tree: qcom-msm8974-pantech-ef60-cam.dtb (ef60 -> gpu -> audio -> venus -> camid ->
# camss -> cam). The Pantech LK loads the kernel at a fixed address: the build fails if the
# kernel and the compressed image do not fit below the ramdisk.
set -e
HERE=$(dirname "$(realpath "$0")")
K=$(dirname "$HERE")
O=$(realpath -m "${1:-$K/out-ef60}")
DTB=qcom-msm8974-pantech-ef60-cam.dtb
CROSS_COMPILE=${CROSS_COMPILE:-arm-linux-gnueabihf-}
export ARCH=arm CROSS_COMPILE KBUILD_BUILD_USER=$(id -un) KBUILD_BUILD_HOST=$(hostname | tr "[:lower:]" "[:upper:]")-ef60-linux7
cd "$K"
mkdir -p "$O"
KCONFIG_CONFIG=$O/.config scripts/kconfig/merge_config.sh -m -O "$O" arch/arm/configs/qcom_defconfig \
	arch/arm/configs/ef60_android.config arch/arm/configs/ef60_size.config \
	arch/arm/configs/ef60_audio.config > /dev/null
make O="$O" olddefconfig > /dev/null
make O="$O" -j"$(nproc)" zImage qcom/$DTB
# LK: kernel at 0x8000, ramdisk at 0x02000000; the decompressed kernel (up to _end) plus the
# zImage and 1 MB of slack must stay below 0x01e00000 (tags).
end=$(${CROSS_COMPILE}nm "$O/vmlinux" | awk '$3=="_end"{print $1}')
z=$(stat -c%s "$O/arch/arm/boot/zImage")
[ $(( 0x$end - 0xc0000000 + z + 0x100000 )) -lt $(( 0x01e00000 )) ] || { echo "kernel too big for the LK layout"; exit 1; }
python3 -I "$HERE/mkqcdt.py" --dtc "$O/scripts/dtc/dtc" -s 2048 -o "$HERE/dt.img" \
	"$O/arch/arm/boot/dts/qcom/$DTB"
cp "$O/arch/arm/boot/zImage" "$HERE/zImage"
sha256sum "$HERE/zImage" "$HERE/dt.img"
