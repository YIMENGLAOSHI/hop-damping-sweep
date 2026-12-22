#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""analyze_hop_external.py — 外协跳跃实验一键分析（E-J1..E-J3）。

用法: python analyze_hop_external.py external/data.csv
EXTERNAL_NOT_RUN：数据未到时打印状态并退出码 2。
"""
import csv
import os
import sys
from collections import defaultdict


def main(argv=None):
    argv = argv or sys.argv[1:]
    if not argv:
        print("（EXTERNAL_NOT_RUN：实物跳跃数据未到）")
        return 2
    with open(argv[0], encoding="utf-8-sig") as f:
        rows = list(csv.DictReader(f))
    by_combo = defaultdict(list)
    for r in rows:
        try:
            by_combo[r["combo"]].append(int(r["success"]))
        except (KeyError, ValueError):
            continue
    rates = {}
    for combo, succ in by_combo.items():
        rates[combo] = sum(succ) / len(succ)
        print("%-16s 成功率 %.1f%% (n=%d)" % (combo, rates[combo] * 100, len(succ)))
    slack_keys = [k for k in rates if k.startswith("slack")]
    if slack_keys and rates[slack_keys[0]] >= 0.90:
        print("E-J1: >=90%% -> E4 达成")
    fixed = [k for k in rates if k.startswith("fixed")]
    if slack_keys and fixed:
        gain = (rates[slack_keys[0]] - rates[fixed[0]]) * 100
        print("E-J3: slack vs 固定阻尼成功率差 %+.1f 个百分点" % gain)
    return 0


if __name__ == "__main__":
    sys.exit(main())
