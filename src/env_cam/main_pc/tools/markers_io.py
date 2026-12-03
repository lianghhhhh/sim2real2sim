#!/usr/bin/env python3
"""標記點 CSV 的讀寫。格式 (# 開頭是註解, z 可省略 = 0 = 地板):

    id,x,y,z
    1,0.000,0.000,0
    2,1.000,0.000,0
"""
from __future__ import annotations

import csv


def read_markers(path):
    """-> {id(str): [x, y, z]}"""
    out = {}
    with open(path, encoding='utf-8') as f:
        rows = [r for r in csv.reader(line for line in f
                                      if line.strip() and not line.lstrip().startswith('#'))]
    if rows and not _is_num(rows[0][1] if len(rows[0]) > 1 else ''):
        rows = rows[1:]                         # 標題列
    for r in rows:
        if len(r) < 3:
            continue
        z = float(r[3]) if len(r) > 3 and r[3].strip() and _is_num(r[3]) else 0.0
        out[r[0].strip()] = [float(r[1]), float(r[2]), z]
    return out


def write_markers(path, markers, comment=''):
    with open(path, 'w', encoding='utf-8') as f:
        if comment:
            for line in comment.strip().splitlines():
                f.write(f'# {line}\n')
        f.write('id,x,y,z\n')
        for k in sorted(markers, key=_sort_key):
            x, y, z = markers[k]
            f.write(f'{k},{x:.4f},{y:.4f},{z:.4f}\n')


def _is_num(s):
    try:
        float(s)
        return True
    except ValueError:
        return False


def _sort_key(k):
    return (0, int(k), '') if str(k).isdigit() else (1, 0, str(k))
