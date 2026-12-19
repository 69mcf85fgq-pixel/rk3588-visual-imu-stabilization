#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "$0")"
umask 077
mkdir -p build evidence
live_args=()
if [[ ${1:-} == eis-accept ]]; then
  export K8C_ACCEPT=1 K8C_EIS_BASELINE=0 K8C_PAN_ON_MOVE=0 K8C_EIS_CAN_TEST=0
  set -- ros-live
fi
if [[ ${1:-} == eis-can-test ]]; then
  echo '本次使用真实相机，主机将忽略 CAN 回复 3 秒。请保持静止，窗口约 18 秒后关闭。'
  export K8C_EIS_CAN_TEST=1 K8C_EIS_BASELINE=0
  set -- live
fi
if [[ ${1:-} == eis-regress ]]; then
  [[ $# == 1 ]] || { echo "eis-regress 使用固定双样本，不接收额外参数"; exit 2; }
  set -- eis-report --regress
fi
if [[ ${1:-} =~ ^(ros-live|ros-check|bag-record|bag-info|bag-view|bag-play|bag-check|eis-report|eis-drop-test|eis-view|eis-compare|eis-weak)$ ]]; then
  source ../k8c-g431-can/host/ros-env.sh
  export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery><Peers><Peer Address="127.0.0.1"/></Peers></Discovery></Domain></CycloneDDS>'
  if [[ $1 == ros-check ]]; then exec python3 -Bu src/ros_pair.py; fi
  if [[ $1 == eis-drop-test ]]; then
    exec 9>build/bench.lock
    flock -n 9 || { echo "已有评估在运行"; exit 1; }
    shift
    exec python3 -Bu src/drop_test.py "$@"
  fi
  if [[ $1 == eis-view ]]; then
    shift
    exec python3 -Bu src/compare_view.py "$@"
  fi
  if [[ $1 == eis-report || $1 == eis-compare || $1 == eis-weak ]]; then
    exec 9>build/bench.lock
    flock -n 9 || { echo "已有评估在运行"; exit 1; }
    for f in src/bench_flow.cpp src/frame_luma.hpp src/flow.hpp; do
      if [[ ! -f build/bench-flow.so || $f -nt build/bench-flow.so ]]; then
        g++ -std=c++17 -Wall -O2 -fPIC -shared src/bench_flow.cpp -o build/bench-flow.tmp.so \
          $(pkg-config --cflags --libs gdk-pixbuf-2.0 gio-2.0) $(pkg-config --cflags opencv4) \
          -lopencv_video -lopencv_imgproc -lopencv_core
        mv build/bench-flow.tmp.so build/bench-flow.so
        break
      fi
    done
    if [[ $1 == eis-weak ]]; then shift; exec python3 -Bu src/weak_test.py "$@"; fi
    if [[ $1 == eis-compare ]]; then exec python3 -Bu src/compare_runs.py; fi
    shift
    exec python3 -Bu src/eis_report.py "$@"
  fi
  if [[ $1 == bag-* ]]; then exec python3 -Bu src/pair_bag.py "$@"; fi
  live_args=(--ros)
  set -- live
fi
exec 8>build/dual.lock
flock -n 8 || { echo "双路采集已在运行"; exit 1; }
cam=../smart-camera-v2
case ${1:-probe} in
  test)
    g++ -std=c++17 -O2 src/test_flow.cpp $(pkg-config --cflags opencv4) -lopencv_video -lopencv_imgproc -lopencv_core -o build/test-flow
    build/test-flow
    exec python3 -B src/test_sync.py ;;
  probe|build|live) ;;
  *) echo "bash run.sh [probe [2~60秒] [720|480]|live|ros-live|ros-check|bag-record [秒]|bag-info|bag-view|bag-play|bag-check|eis-view|eis-compare|eis-weak [包目录]|eis-accept|eis-report [包目录]|eis-regress|eis-drop-test [包目录]|eis-can-test|test|build]"; exit 2;;
esac
for src in src/frame_clock.cpp src/frame_luma.hpp src/flow.hpp "$cam"/include/{v4l2_capture,frame,frame_pool}.hpp "$cam"/src/{v4l2_capture,frame_pool}.cpp; do
  if [[ ! -x build/frame-clock || $src -nt build/frame-clock ]]; then
    g++ -std=c++17 -Wall -Wextra -O2 -pthread -I"$cam/include" src/frame_clock.cpp \
      "$cam"/src/{v4l2_capture,frame_pool}.cpp $(pkg-config --cflags --libs gdk-pixbuf-2.0 gio-2.0) $(pkg-config --cflags opencv4) -lopencv_video -lopencv_imgproc -lopencv_core -o build/frame-clock.tmp
    mv build/frame-clock.tmp build/frame-clock
    break
  fi
done
if [[ ${1:-probe} != probe && ( ! -f build/head.so || src/head.cpp -nt build/head.so ) ]]; then
  g++ -std=c++17 -O3 -Wall -Wextra -fPIC -shared src/head.cpp -o build/head.tmp.so
  mv build/head.tmp.so build/head.so
fi
[[ ${1:-probe} != build ]] || exit 0
shopt -s nullglob
cams=(/dev/v4l/by-id/usb-HD_720P_Webcam_*-video-index0)
[[ ${#cams[@]} == 1 && -c ${cams[0]} ]] || { echo "请确认仅接入一只 HD 720P Webcam"; exit 1; }
if fuser -s "$(realpath "${cams[0]}")"; then echo "摄像头正被占用，请先关闭预览"; exit 1; fi
if [[ ${1:-} == live ]]; then
  # Request authentication in the foreground before opening the GUI.
  for p in /sys/bus/usb/devices/*; do
    [[ -r $p/product && $(<"$p/product") == XCAN-USB && ! -L "$p:1.0/driver" ]] || continue
    printf -v usb '/dev/bus/usb/%03d/%03d' "$(<"$p/busnum")" "$(<"$p/devnum")"
    if [[ -c $usb && ! -w $usb && -t 0 ]]; then
      echo '打开机器人窗口前，请在此终端完成 CAN 临时授权。'
      sudo -v
    fi
  done
  # Xvfb desktop. Keep native HDMI/other displays and explicit overrides intact.
  if [[ ${DISPLAY:-} == :1 || ${DISPLAY:-} == :1.0 ]]; then
    export GDK_RENDERING=${GDK_RENDERING:-image}
  fi
  exec python3 -Bu src/live.py "${cams[0]}" "${live_args[@]}"
fi
exec python3 -Bu src/dual_probe.py "${cams[0]}" "${2:-8}" "${3:-720}"
