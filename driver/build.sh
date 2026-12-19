#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "$0")"
KBASE=$(realpath ../../k8c-g431-can/build/socketcan)
export PATH="$KBASE/tools/usr/bin:$PATH" M4="$KBASE/tools/usr/bin/m4" BISON_PKGDATADIR="$KBASE/tools/usr/share/bison"
[[ $(uname -r) == "$(cat "$KBASE/linux/include/config/kernel.release")" ]]
cmp "$KBASE/original.config" <(zcat /proc/config.gz)
umask 077
mkdir -p build
exec 9>>build/session.lock
flock -n 9 || { echo "设备采集中，暂不重编译";exit 1; }
# A reboot without RTC can put old objects in the future.
stage=$(mktemp -d "$PWD/build/tmp.XXXXXXXX")
trap 'rm -rf -- "$stage"' EXIT
cp Makefile k8c_mpu6050.c "$stage/"
make -C "$KBASE/linux" -j4 M="$stage" KBUILD_MODPOST_WARN=1 modules >build/build.log 2>&1 || { tail -30 build/build.log;exit 1; }
ko="$stage/k8c_mpu6050.ko"
[[ $(modinfo -F vermagic "$ko") == "$(modinfo -F vermagic /lib/modules/skw_usb_lite.ko)" ]]
modinfo "$ko" |grep -E 'alias:|vermagic:|license:'
mv "$ko" build/k8c_mpu6050.ko
sha256sum build/k8c_mpu6050.ko >build/module.sha256
sha256sum Makefile k8c_mpu6050.c >build/sources.sha256
