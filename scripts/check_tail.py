#!/usr/bin/env python3
"""Inspect one trusted Cartographer 2D pbstream or compare before/after snapshots."""
import argparse
import gzip
import math
import struct
from pathlib import Path


def varint(data, i):
    value = 0
    for shift in range(0, 70, 7):
        c = data[i]
        i += 1
        value |= (c & 127) << shift
        if c < 128:
            return value, i
    raise ValueError("Invalid varint")


def fields(data):
    """Wire types used by serialization.proto, trajectory.proto and transform.proto."""
    i = 0
    while i < len(data):
        key, i = varint(data, i)
        tag, wire = divmod(key, 8)
        if wire == 0:
            value, i = varint(data, i)
        elif wire == 1:
            value = struct.unpack_from('<d', data, i)[0]
            i += 8
        elif wire == 2:
            size, i = varint(data, i)
            value = data[i:i + size]
            i += size
        elif wire == 5:
            value = None
            i += 4
        else:
            raise ValueError("Unsupported wire type")
        if i > len(data):
            raise ValueError("Truncated protobuf")
        yield tag, value


def pose(data):
    p = dict(fields(data))
    t = dict(fields(p.get(1, b'')))
    q = dict(fields(p[2]))
    x, y, z, w = (q.get(i, 0.) for i in range(1, 5))
    return t.get(1, 0.), t.get(2, 0.), math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))


def relative(a, b):
    x, y = b[0]-a[0], b[1]-a[1]
    c, s = math.cos(a[2]), math.sin(a[2])
    return c*x+s*y, c*y-s*x, b[2]-a[2]


def delta(a, b):
    x, y, r = relative(a, b)
    deg = math.degrees(math.atan2(math.sin(r), math.cos(r)))
    return f"{100*math.hypot(x, y):.2f} cm / {deg:+.3f} deg"


def records(path):
    with path.open('rb') as f:
        if f.read(8) != struct.pack('<Q', 0x7b1d1f7b5bf501db):
            raise ValueError("Not a pbstream")
        end = path.stat().st_size
        while f.tell() < end:
            size = struct.unpack('<Q', f.read(8))[0]
            if size > end - f.tell():
                raise ValueError("Truncated record")
            yield memoryview(gzip.decompress(f.read(size)))


def graph_data(stream):
    next(stream)  # SerializationHeader
    return dict(fields(next(stream)))[1]  # SerializedData.pose_graph


def read(path):
    graph = graph_data(records(path))
    result = {}
    for tag, data in fields(graph):
        if tag != 4:
            continue
        items = list(fields(data))
        tid = dict(items).get(3, 0)
        maps, nodes = {}, []
        for key, value in items:
            if key == 2:
                m = dict(fields(value))
                maps[m.get(2, 0)] = pose(m[1])
            elif key == 1:
                node = dict(fields(value))
                nodes.append((node.get(7, 0), node.get(1, 0)))
        result[tid] = maps, nodes
    return result


def inspect(path):
    """Compare original submap geometry with placement in the saved pose graph."""
    trajectories = read(path)
    stream = records(path)
    graph = graph_data(stream)
    members = {}
    inter = []
    for tag, data in fields(graph):
        if tag != 2:
            continue
        c = dict(fields(data))
        sm, node = dict(fields(c[1])), dict(fields(c[2]))
        sid = sm.get(1, 0), sm.get(2, 0)
        nid = node.get(1, 0), node.get(2, 0)
        if c.get(5, 0) == 1:
            inter.append((sid, nid))
        else:
            members.setdefault(sid, set()).add(nid)
    local = {}
    expected = sum(len(maps) for maps, _ in trajectories.values())
    for data in stream:
        msg = dict(fields(data))
        if 3 not in msg:
            continue
        submap = dict(fields(msg[3]))
        if 2 not in submap:
            continue
        key = dict(fields(submap[1]))
        sm = dict(fields(submap[2]))
        local[key.get(1, 0), key.get(2, 0)] = pose(sm[1]), sm.get(2, 0)
        if len(local) == expected:
            break
    for tid, (maps, nodes) in trajectories.items():
        edges = sum(s[0] == tid or n[0] == tid for s, n in inter)
        print("trajectory", tid, "nodes", len(nodes), "INTER_SUBMAP", edges)
        ids = sorted(maps)
        for j, k in list(zip(ids, ids[1:]))[-3:]:
            a, b = (tid, j), (tid, k)
            if a not in local or b not in local:
                raise ValueError("Missing 2D submap data")
            shared = members.get(a, set()) & members.get(b, set())
            original = relative(local[a][0], local[b][0])
            saved = relative(maps[j], maps[k])
            print(f"  {j}.{local[a][1]} -> {k}.{local[b][1]} shared={len(shared)}"
                  f" local-vs-saved={delta(original, saved)}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('before', type=Path)
    parser.add_argument('after', type=Path, nargs='?')
    args = parser.parse_args()
    if args.after is None:
        return inspect(args.before)
    a, b = read(args.before), read(args.after)
    for tid in sorted(set(a) | set(b)):
        print("trajectory", tid)
        if tid not in a or tid not in b:
            print("Trajectory missing in one snapshot")
            continue
        old, n = a[tid]
        new, m = b[tid]
        print("nodes", len(n), "->", len(m), "submaps", len(old), "->", len(new))
        if not n or n != m:
            print("WARNING: different or missing node history, cannot isolate finish solve")
        if old.keys() != new.keys():
            print("WARNING: submap IDs changed")
        ids = sorted(old.keys() & new.keys())
        for i in range(max(0, len(ids)-4), len(ids)):
            k = ids[i]
            print(f"submap {k} map-frame change: {delta(old[k], new[k])}")
            if i:
                j = ids[i-1]
                diff = delta(relative(old[j], old[k]), relative(new[j], new[k]))
                print(f"  relative to {j}: {diff}")


if __name__ == '__main__':
    main()
