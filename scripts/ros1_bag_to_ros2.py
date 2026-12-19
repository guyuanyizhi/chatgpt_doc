#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
把 ROS 1 bag 转成 ROS 2 bag, 并注入 /clock 话题 (ROS 2 Foxy)

为什么需要这个脚本
------------------
ROS 1 的 `rosbag play --clock` 会自己发布 /clock, 让所有节点走仿真时间。
ROS 2 Foxy 的 `ros2 bag play` **没有 --clock 参数, 也不会发布 /clock**,
而本工程的 shunfeng.bag 里并没有录 /clock 话题。如果直接用
`ros2 bag play` 回放, 在 `use_sim_time: true` 下所有节点时间会停在
1970-01-01, TF 查询全部失败, cartographer 收不到有效数据。

本脚本在转换时按时间戳顺序额外写入 rosgraph_msgs/msg/Clock 记录,
回放时仿真时间自然推进, 不需要再额外起一个时钟节点。

**若输入 bag 自带 /clock** (例如 sim_ws 的 route_driver 录包就带),
则自动跳过注入, 沿用 bag 内已有的时间戳 —— 否则同一话题会建出两个连接,
rosbag2 报 `Connection can only be added once: topic='/clock'`。
手动关闭注入用 `--no-clock`。

用法
----
  python3 ros1_bag_to_ros2.py <输入 ROS1 .bag> <输出 ROS2 bag 目录> \
      [--clock-topic /clock] [--clock-period-ms 10] [--ros2-distro foxy]

之后:
  ros2 bag play <输出目录> --clock   # Foxy 无此参数, 直接 play 即可

依赖: rosbags>=0.9.23  (pip3 install --user rosbags)
"""

import argparse
import os
import sys

try:
    from rosbags.rosbag1 import Reader as Rosbag1Reader
    from rosbags.rosbag2 import Writer as Rosbag2Writer
    from rosbags.typesys import Stores, get_types_from_msg, get_typestore
except ImportError as exc:  # pragma: no cover
    sys.stderr.write(
        "缺少依赖 rosbags (>=0.9.23)。请先执行:\n"
        "    pip3 install --user rosbags\n"
        "原始错误: %s\n" % exc)
    sys.exit(2)


# 目标 ROS 2 发行版 -> rosbags 内置类型仓库
STORE_BY_DISTRO = {
    "foxy": Stores.ROS2_FOXY,
    "galactic": Stores.ROS2_GALACTIC,
    "humble": Stores.ROS2_HUMBLE,
}

CLOCK_TYPE = "rosgraph_msgs/msg/Clock"
TIME_TYPE = "builtin_interfaces/msg/Time"


def build_store(distro):
    """建立一个能同时吃 ROS 1 消息定义 / 输出 CDR 的类型仓库。

    参考 rosbags 自带 rosbags-convert 的做法:
    EMPTY 仓库里注册 ROS 2 的 Header 和 Clock 定义,
    之后每个话题再从 bag 里带的 msgdef 动态注册。
    """
    store = get_typestore(Stores.EMPTY)
    foxy = get_typestore(STORE_BY_DISTRO[distro])
    # ROS 1 与 ROS 2 的 Header 定义不同 (ROS 1 是 time stamp,
    # ROS 2 是 builtin_interfaces/Time stamp), 必须用 ROS 2 的
    store.register({
        "std_msgs/msg/Header": foxy.FIELDDEFS["std_msgs/msg/Header"],
        CLOCK_TYPE: foxy.FIELDDEFS[CLOCK_TYPE],
        TIME_TYPE: foxy.FIELDDEFS[TIME_TYPE],
    })
    return store


def main():
    parser = argparse.ArgumentParser(
        description="ROS 1 bag -> ROS 2 bag 转换器 (注入 /clock)")
    parser.add_argument("input_bag", help="输入 ROS 1 .bag 文件")
    parser.add_argument("output_bag",
                        help="输出 ROS 2 bag 目录 (必须不存在)")
    parser.add_argument("--clock-topic", default="/clock",
                        help="写入的时钟话题名 (默认 /clock)")
    parser.add_argument("--clock-period-ms", type=int, default=10,
                        help="/clock 间隔毫秒 (默认 10ms = 100Hz)")
    parser.add_argument("--ros2-distro", default="foxy",
                        choices=sorted(STORE_BY_DISTRO),
                        help="目标 ROS 2 发行版 (默认 foxy)")
    parser.add_argument("--no-clock", action="store_true",
                        help="不注入 /clock (bag 自带 /clock 时使用)")
    parser.add_argument("--duration-sec", type=float, default=0.0,
                        help="只转换开头这么多秒 (0 = 全部, 用于快速验证)")
    args = parser.parse_args()

    if not os.path.isfile(args.input_bag):
        sys.stderr.write("输入 bag 不存在: %s\n" % args.input_bag)
        return 1
    if os.path.exists(args.output_bag):
        sys.stderr.write(
            "输出目录已存在, 请先删除或换个名字: %s\n" % args.output_bag)
        return 1

    clock_period_ns = max(1, args.clock_period_ms) * 1_000_000
    store = build_store(args.ros2_distro)

    with Rosbag1Reader(args.input_bag) as reader, \
            Rosbag2Writer(args.output_bag) as writer:

        connmap = {}
        for rconn in reader.connections:
            # ROS 1 里可能同一个话题存在多个连接 (例如 /tf 有 8 个连接
            # 但只对应一个话题), rosbag2 只允许每个话题一个连接。
            # 这里按 (话题, 类型) 去重并复用已建好的连接。
            existing = None
            for conn in writer.connections:
                if conn.topic == rconn.topic and conn.msgtype == rconn.msgtype:
                    existing = conn
                    break

            if existing is not None:
                connmap[rconn.id] = existing
                continue

            # 把 bag 自带的 msgdef 注册进仓库 (Header 用 ROS 2 版本, 跳过)
            typs = get_types_from_msg(rconn.msgdef, rconn.msgtype)
            typs.pop("std_msgs/msg/Header", None)
            typs.pop("builtin_interfaces/msg/Time", None)
            store.register(typs)

            connmap[rconn.id] = writer.add_connection(
                rconn.topic, rconn.msgtype, typestore=store)

        if not connmap:
            sys.stderr.write("没有任何话题可转换, 中止。\n")
            return 1

        # bag 自带 /clock 时不能再注入, 否则同一个话题会建出两个连接,
        # rosbag2 直接报 "Connection can only be added once: topic='/clock'"。
        # 仿真管线 (sim_ws 的 route_driver 录包) 的 bag 就自带 /clock,
        # 所以这里自动探测并跳过注入, 不必让调用者每次都记得加 --no-clock。
        bag_topics = {c.topic for c in reader.connections}
        has_bag_clock = args.clock_topic in bag_topics

        clock_conn = None
        if args.no_clock or has_bag_clock:
            if has_bag_clock and not args.no_clock:
                sys.stderr.write(
                    "输入 bag 已自带 %s, 跳过注入 (沿用 bag 内的时间戳)。\n"
                    % args.clock_topic)
        else:
            clock_conn = writer.add_connection(
                args.clock_topic, CLOCK_TYPE, typestore=store)

        start_time = reader.start_time
        stop_time = (start_time + int(args.duration_sec * 1e9)
                     if args.duration_sec > 0 else None)
        next_clock = start_time
        written = 0
        clocks = 0

        for rconn, timestamp, rawdata in reader.messages(stop=stop_time):
            # 先把该补的 /clock 补上 (保证回放时仿真时间单调推进)
            if clock_conn is not None:
                while next_clock <= timestamp:
                    cmsg = store.types[CLOCK_TYPE](
                        clock=store.types[TIME_TYPE](
                            sec=next_clock // 1_000_000_000,
                            nanosec=next_clock % 1_000_000_000))
                    writer.write(clock_conn, next_clock,
                                 store.serialize_cdr(cmsg, CLOCK_TYPE))
                    clocks += 1
                    next_clock += clock_period_ns

            # ROS 1 序列化字节 -> ROS 2 CDR 字节
            cdrdata = store.ros1_to_cdr(rawdata, rconn.msgtype)
            writer.write(connmap[rconn.id], timestamp, cdrdata)
            written += 1

            if written % 200000 == 0:
                sys.stderr.write("  ... 已转换 %d 条消息\n" % written)

        # 尾部的 /clock 补齐到 bag (或截取) 结束
        end_time = stop_time if stop_time is not None else reader.end_time
        if clock_conn is not None:
            while next_clock <= end_time:
                cmsg = store.types[CLOCK_TYPE](
                    clock=store.types[TIME_TYPE](
                        sec=next_clock // 1_000_000_000,
                        nanosec=next_clock % 1_000_000_000))
                writer.write(clock_conn, next_clock,
                             store.serialize_cdr(cmsg, CLOCK_TYPE))
                clocks += 1
                next_clock += clock_period_ns

        sys.stderr.write(
            "转换完成: %d 条消息, %d 条 /clock, 输出目录 %s\n"
            % (written, clocks, args.output_bag))

    return 0


if __name__ == "__main__":
    sys.exit(main())
