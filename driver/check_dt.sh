#!/usr/bin/env bash
# Offline only. Never writes the boot partition or live device tree.
set -euo pipefail
umask 077
cd -- "$(dirname -- "$0")"
tools=../../k8c-g431-can/build/socketcan/linux/scripts/dtc
base=/sys/firmware/fdt
gpio=/pinctrl/gpio@fec50000
node=/i2c@feca0000/imu@68
[[ -r $base ]] || { echo '需要只读访问 /sys/firmware/fdt';exit 1; }
dir=$(mktemp -d /dev/shm/k8c-dt.XXXXXX)
trap 'rm -f -- "$dir/frag.dts" "$dir/frag.dtbo" "$dir/test.dtb";rmdir -- "$dir"' EXIT
handle=$(fdtget -t x "$base" "$gpio" phandle)
[[ $handle =~ ^[a-f0-9]+$ && $(fdtget -t u "$base" "$gpio" '#interrupt-cells') == 2 ]]
[[ $(fdtget -t s "$base" /i2c@feca0000 status) == okay ]]
if fdtget -p "$base" "$node" &>/dev/null;then echo 'already declared';exit 1;fi
sed "s/@GPIO4_PHANDLE@/0x$handle/g" mpu6050-overlay.dts.in > "$dir/frag.dts"
"$tools/dtc" -@ -I dts -O dtb -o "$dir/frag.dtbo" "$dir/frag.dts"
"$tools/fdtoverlay" -i "$base" -o "$dir/test.dtb" "$dir/frag.dtbo"
get(){ fdtget -t "$1" "$dir/test.dtb" "$node" "$2"; }
[[ $(get s compatible) == k8c-lab,mpu6050 && $(get x reg) == 68 &&
   $(get x interrupt-parent) == "$handle" && $(get u interrupts) == '13 1' ]]
echo "PASS offline only: $node GPIO4 offset 13 rising, status=$(get s status)"
