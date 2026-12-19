#!/usr/bin/env bash
# One bounded session, scoped to K8C header bus 8. No persistent boot changes.
set -euo pipefail
cd -- "$(dirname -- "$0")"
umask 077
stop(){ echo "$*" >&2; exit 1; }
mode=${1:-irq}
case "$mode" in irq|direct|check|id) ;; *) stop '用法 bash run.sh [check|id|direct|irq] [样本数]' ;; esac
n=${2:-300}
[[ $# -le 2 && $n =~ ^[1-9][0-9]{0,3}$ && $n -ge 2 && $n -le 6000 ]] || stop '样本数应为 2 到 6000'
bus=/sys/class/i2c-adapter/i2c-8
ko=build/k8c_mpu6050.ko
[[ $(tr -d '\0' </sys/firmware/devicetree/base/model) == *KICKPI*K8C* &&
   $(realpath "$bus/of_node") == /sys/firmware/devicetree/base/i2c@feca0000 &&
   -c /dev/i2c-8 ]] || stop '不是已核对的 K8C I2C8'
[[ $(uname -r) == 6.1.141 && -f $ko ]] || stop '检查内核和模块，先运行 bash build.sh'
cmp -s ../../k8c-g431-can/build/socketcan/original.config <(zcat /proc/config.gz) || stop '内核配置有变化'
exec 9>>build/session.lock
flock -n 9 || stop '已有一轮采集或编译'
sha256sum -c build/sources.sha256 || stop '源文件已修改，请先 bash build.sh'
sha256sum -c build/module.sha256
python3 -B read_iio.py --self-test
[[ $mode != check ]] || exit 0
asroot=()
if (( EUID ));then sudo -v; asroot=(sudo);fi
[[ ! -e /sys/module/k8c_mpu6050 ]] || stop '模块已被加载，请先检查是否有其他用户'
for slot in 8-0068 8-0069;do
    [[ ! -e /sys/bus/i2c/devices/$slot ]] || stop "地址 $slot 已绑定，不接管"
done
pins=/sys/kernel/debug/pinctrl/pinctrl-rockchip-pinctrl/pinmux-pins
for pin in 30 31;do
    "${asroot[@]}" grep -Eq "gpio1-$pin\\).*group i2c8m2-xfer" "$pins" || stop 'I2C8 引脚复用不匹配'
done
found=()
probe_failures=0
for addr in 0x68 0x69;do
    if who=$("${asroot[@]}" i2ctransfer -y 8 w1@$addr 0x75 r1 2>&1);then
        echo "I2C8 $addr WHO_AM_I=$who"
        if [[ $who == 0x68 || $who == 0x70 ]];then found+=("$addr");fi
    else
        ((++probe_failures))
        detail=$who
    fi
done
if (( probe_failures == 2 ));then
    echo "I2C8 读取 0x68 和 0x69 都失败，最后一次报错为 $detail" >&2
    stop '未进入驱动绑定阶段。先检查供电和 I2C 接线，读身份寄存器不需要 INT 线。'
fi
(( ${#found[@]} == 1 )) || stop '未找到唯一匹配的 WHO_AM_I (0x68 / 0x70)，保留设备原状。'
addr=${found[0]}
[[ $mode != id ]] || exit 0
params=()
if [[ $mode == irq ]];then
    [[ $(cat /sys/class/gpio/gpiochip128/label) == gpio4 ]] || stop '请核对 GPIO 编号'
    "${asroot[@]}" grep -Eq 'gpio4-13\): \(MUX UNCLAIMED\) \(GPIO UNCLAIMED\)' "$pins" || stop '5 脚被占用'
    params=(int_gpio=141)
fi
client=/sys/bus/i2c/devices/8-00${addr#0x}
loaded=0
created=0
cleanup(){
    rc=$?
    trap - EXIT
    if (( created )) && [[ -e $client/name && $(cat "$client/name") == k8c_mpu6050 ]];then
        printf '%s\n' "$addr" | "${asroot[@]}" tee "$bus/delete_device" >/dev/null || rc=1
    fi
    if (( loaded ));then "${asroot[@]}" rmmod k8c_mpu6050 || rc=1;fi
    exit "$rc"
}
trap cleanup EXIT
trap 'exit 130' INT TERM
"${asroot[@]}" insmod "$ko" "${params[@]}"
loaded=1
printf 'k8c_mpu6050 %s\n' "$addr" | "${asroot[@]}" tee "$bus/new_device" >/dev/null
created=1
[[ -L $client/driver && $(basename "$(realpath "$client/driver")") == k8c_mpu6050 ]] || stop 'probe 失败，请检查内核日志'
if [[ $mode == direct ]];then
    "${asroot[@]}" python3 -IBu read_iio.py
else
    mkdir -p evidence
    out=$(mktemp -d evidence/imu-XXXXXX)
    echo "保存到 $out"
    cp build/sources.sha256 build/module.sha256 "$out/"
    printf 'I2C8 %s, IRQ GPIO4_B5, kernel %s\n' "$addr" "$(uname -r)" >"$out/device.log"
    "${asroot[@]}" python3 -IBu read_iio.py --count "$n" --csv "$out/data.csv" | tee "$out/result.log"
    "${asroot[@]}" chown "$(id -u):$(id -g)" "$out/data.csv"
    python3 -IB stats.py "$out/data.csv" >"$out/stats.json"
    grep 'k8c-mpu-drdy' /proc/interrupts | tee "$out/interrupts.log"
    sync -f "$out"
fi
