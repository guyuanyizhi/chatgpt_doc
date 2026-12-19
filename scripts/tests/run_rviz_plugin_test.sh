#!/usr/bin/env bash
# 验证 cartographer_rviz 的 Submaps 插件能否被 pluginlib 正常加载.
#
# 背景: 这个检查不是形式主义 —— 移植期间它抓到过两个"编译通过但运行时坏掉"
# 的缺陷, 单靠 colcon build 成功是发现不了的:
#   1. cartographer_rviz 若用 find_library 拿 libcartographer.a 的裸路径去链接,
#      传递依赖(protobuf/ceres/absl/glog)会全部丢失, 结果是 .so 里残留
#      "undefined symbol: _ZTIN6google8protobuf7MessageE"。链接期不报错,
#      但 rviz2 运行时 dlopen 直接失败, 插件列表里根本看不到 Submaps。
#      正确做法是链接 find_package(cartographer) 提供的 cartographer 目标。
#   2. plugin_description.xml 的 library path 若沿用 ROS1 的
#      "lib/libcartographer_rviz", pluginlib 会拼成 .../lib/liblib/... 而查不到。
#      必须写裸库名 "cartographer_rviz"。
#
# 用法: 先 colcon build 完, 再执行本脚本(无需 source, 脚本内自己设置环境)。
set -eo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
BUILD_DIR="$WS/build/cartographer_rviz/CMakeFiles/cartographer_rviz.dir"
SRC="$WS/scripts/tests/test_rviz_plugin_load.cpp"
OUT="$(mktemp -d)"
trap 'rm -rf "$OUT"' EXIT

[[ -f "$BUILD_DIR/flags.make" ]] || {
  echo "错误: 找不到 $BUILD_DIR/flags.make, 请先 colcon build --packages-select cartographer_rviz"; exit 1; }

# 复用 cartographer_rviz 真实的编译/链接参数, 保证与插件库同环境
python3 - "$BUILD_DIR" "$WS" "$SRC" "$OUT" <<'PY'
import re, subprocess, sys, shlex
build, ws, src, out = sys.argv[1:5]
flags = open(f"{build}/flags.make").read()
grab = lambda k: (re.search(rf"^{k} = (.*)$", flags, re.M) or [None, ""])[1]
incs, defs, cxx_flags = grab("CXX_INCLUDES"), grab("CXX_DEFINES"), grab("CXX_FLAGS")

cc = (f"/usr/bin/c++ {cxx_flags} -fPIC "
      f"-DDEFAULT_RMW_IMPLEMENTATION=rmw_fastrtps_cpp "
      f"-DPLUGINLIB__DISABLE_BOOST_FUNCTIONS {defs} {incs} -c {src} -o {out}/t.o")
if subprocess.run(shlex.split(cc), capture_output=True, text=True).returncode:
    print(subprocess.run(shlex.split(cc), capture_output=True, text=True).stderr[-1500:]); sys.exit(1)

link = open(f"{build}/link.txt").read().split("-o libcartographer_rviz.so", 1)[1]
libs = re.sub(r"\S+\.(?:cpp|cc)\.o", " ", link)
ld = f"/usr/bin/c++ -fPIC -O3 {out}/t.o -o {out}/t {libs} -L{ws}/install/lib"
r = subprocess.run(shlex.split(ld), capture_output=True, text=True)
if r.returncode:
    print(r.stderr[-1500:]); sys.exit(1)
PY

# 复用工作空间自己的环境脚本，确保加载 Humble 和本地安装。
# 注意用 set +u 包住: setup.bash 里有未绑定变量, set -u 下会直接退出。
set +u
source "$WS/scripts/ros2env.sh"
source "$WS/install/setup.bash"
export LD_LIBRARY_PATH="$WS/install/lib:${LD_LIBRARY_PATH:-}"
set -u

"$OUT/t"
