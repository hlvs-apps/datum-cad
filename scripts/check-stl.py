#!/usr/bin/env python3
"""Check exported binary STL topology after f32 rounding; no third-party modules."""
import collections
import hashlib
import json
import math
import pathlib
import struct
import sys


def inspect(path):
    data = pathlib.Path(path).read_bytes()
    if len(data) < 84:
        raise ValueError('not a binary STL')
    count, = struct.unpack_from('<I', data, 80)
    if len(data) != 84 + count * 50:
        raise ValueError('binary STL length does not match its triangle count')
    vertices = {}
    edges = collections.defaultdict(lambda: [0, 0])
    links = collections.defaultdict(list)
    degenerate = 0
    volume = 0.0
    for record in struct.iter_unpack('<12fH', data[84:]):
        points = [record[3:6], record[6:9], record[9:12]]
        if not all(math.isfinite(x) for p in points for x in p):
            raise ValueError('non-finite vertex')
        indices = [vertices.setdefault(p, len(vertices)) for p in points]
        a, b, c = points
        u = [b[i] - a[i] for i in range(3)]
        v = [c[i] - a[i] for i in range(3)]
        cross = [u[1]*v[2]-u[2]*v[1], u[2]*v[0]-u[0]*v[2], u[0]*v[1]-u[1]*v[0]]
        if len(set(indices)) != 3 or sum(x*x for x in cross) == 0:
            degenerate += 1
        volume += sum(a[i]*cross[i] for i in range(3))/6
        for k in range(3):
            links[indices[k]].append((indices[(k+1)%3], indices[(k+2)%3]))
        for i, j in zip(indices, indices[1:] + indices[:1]):
            e = edges[min(i, j), max(i, j)]
            e[0] += 1
            e[1] += 1 if i < j else -1
    nonmanifold = sum(n != 2 for n, _ in edges.values())
    inconsistent = sum(winding != 0 for _, winding in edges.values())
    bad_vertices = 0
    for pairs in links.values():
        adjacent = collections.defaultdict(list)
        for a, b in pairs:
            adjacent[a].append(b)
            adjacent[b].append(a)
        seen = set()
        stack = [next(iter(adjacent))]
        while stack:
            v = stack.pop()
            if v not in seen:
                seen.add(v)
                stack.extend(adjacent[v])
        if len(seen) != len(adjacent) or any(len(v) != 2 for v in adjacent.values()):
            bad_vertices += 1
    return dict(file=str(path), sha256=hashlib.sha256(data).hexdigest(), triangles=count,
                vertices=len(vertices), degenerate_triangles=degenerate,
                nonmanifold_edges=nonmanifold, nonmanifold_vertices=bad_vertices, inconsistent_edges=inconsistent,
                volume_mm3=volume,
                passed=count > 0 and not (degenerate or nonmanifold or bad_vertices or inconsistent) and volume > 0)


if __name__ == '__main__':
    if len(sys.argv) < 2:
        sys.exit('usage: scripts/check-stl.py FILE.stl [FILE.stl ...]')
    results = [inspect(p) for p in sys.argv[1:]]
    print(json.dumps(results, indent=2))
    sys.exit(0 if all(r['passed'] for r in results) else 1)
