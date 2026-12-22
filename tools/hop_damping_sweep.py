#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""hop_damping_sweep.py — 跳跃机器人 slack 可调减振参数扫描（零硬件仿真）。

来源：garden-feasibility cases 07（跳跃机器人动力学与减振），路线 R1 复现+扩展。
教科书模型：竖直弹簧-质量跳跃器（Raibert 型 1D hopper）+ slack 阻尼器。

【假设】（教科书级，可被 CLI 覆盖）：
  A1  机体质点 m、腿部弹簧 k、原长 L0；着陆瞬间腿接触地面进入 stance 相。
  A2  slack 阻尼器：仅当压缩量 s=L0-x > slack 时阻尼力 -c*v 生效，否则为 0。
      （Sci Rep 2023 型「松弛可调减振」的 1D 等效【假设】。）
  A3  鲁棒性代理量 = 受扰着陆（v_td 增大 50%）下的最大压缩量 s_max；
      效率代价 = 标称着陆（v_td=2.0 m/s）下每跳机械能损失。
  A4  20g 冲击段：传感器安装的 SDOF 半正弦基座冲击教科书解（冲击谱）。

预注册判据（冻结）：
  J1  负对照：c=0 -> 每跳机械能损失 < 1e-9 J（能量守恒），slack 无影响（曲线恒同）。
  J2  效率单调性：固定 slack，标称能量损失随 c 单调不减。
  J3  鲁棒单调性：固定 slack，受扰 s_max 随 c 单调不增；在阻尼可介入域
      （slack < 无阻尼受扰 s_max）内须严格小于 c=0 的 s_max。
  J4  Trade-off 存在性：存在 (slack>0, c>0) 使标称损失 < 1e-9 J 且受扰 s_max
      比 c=0 基线降低 >= 10%（可调减振把鲁棒性和效率解耦的量化证据）。
"""

import argparse
import json
import math
import os
import sys

# ---- 基准参数（Crazyflie + 弹性腿量级【假设】）----
M = 0.35          # kg
K = 8000.0        # N/m
L0 = 0.25         # m
G = 9.81          # m/s^2
V_NOM = 2.0       # m/s 标称着陆速度
V_PERT = 3.0      # m/s 受扰着陆速度（+50%）
DT = 1e-6         # s 积分步长（RK4，能量漂移 <1e-9 J）
SLACKS_M = (0.0, 0.005, 0.010, 0.015, 0.020)
CS = (0.0, 10.0, 25.0, 50.0, 100.0, 200.0)   # N*s/m


def _energy(x, v):
    s = max(L0 - x, 0.0)
    return 0.5 * M * v * v + M * G * x + 0.5 * K * s * s


def integrate_stance(v_td, slack, c, dt=DT):
    """从 x=L0, v=-v_td 起，积分 stance 到回到 x=L0（起跳）。

    返回 dict(status, v_to, s_max, peak_force, loss, t_stance)。
    过阻尼 + 重力下垂下质点无法回到原长 -> status=NO_TAKEOFF（跳不起来，
    是物理结果而非数值假象；loss=None，不进单调性检查）。
    """
    x, v = L0, -v_td
    e0 = _energy(x, v)
    s_max = 0.0
    peak = 0.0
    t = 0.0

    def acc(x_, v_):
        s = L0 - x_
        f_spring = K * s if s > 0 else 0.0
        f_damp = 0.0
        if s > slack and v_ != 0.0:
            f_damp = -c * v_
        return (f_spring + f_damp) / M - G

    # RK4
    guard = 0
    while guard < 500_000:   # 0.5 s @dt=1e-6，够一次完整 stance；超过判 NO_TAKEOFF
        guard += 1
        k1v = acc(x, v)
        k1x = v
        k2v = acc(x + 0.5 * dt * k1x, v + 0.5 * dt * k1v)
        k2x = v + 0.5 * dt * k1v
        k3v = acc(x + 0.5 * dt * k2x, v + 0.5 * dt * k2v)
        k3x = v + 0.5 * dt * k2v
        k4v = acc(x + dt * k3x, v + dt * k3v)
        k4x = v + dt * k3v
        x_new = x + dt / 6.0 * (k1x + 2 * k2x + 2 * k3x + k4x)
        v_new = v + dt / 6.0 * (k1v + 2 * k2v + 2 * k3v + k4v)
        t += dt
        s = max(L0 - x_new, 0.0)
        if s > s_max:
            s_max = s
        f = K * s + (-c * v_new if (s > slack and v_new < 0) else 0.0)
        # 腿对地面的力（压缩期）取弹簧+阻尼幅值
        if s > 0 and abs(f) > peak:
            peak = abs(f)
        # 起跳判据：回到原长且向上运动
        if x_new >= L0 and v_new > 0:
            e1 = _energy(x_new, v_new)
            return {"status": "OK", "v_to": v_new, "s_max": s_max,
                    "peak_force": peak, "loss": e0 - e1, "t_stance": t}
        x, v = x_new, v_new
    return {"status": "NO_TAKEOFF", "v_to": 0.0, "s_max": s_max,
            "peak_force": peak, "loss": None, "t_stance": t}


def sweep(slacks=SLACKS_M, cs=CS):
    rows = []
    for slack in slacks:
        for c in cs:
            nom = integrate_stance(V_NOM, slack, c)
            per = integrate_stance(V_PERT, slack, c)
            rows.append({"slack_m": slack, "c": c,
                         "status": nom["status"],
                         "nominal_loss_j": nom["loss"],
                         "pert_s_max_m": per["s_max"],
                         "nom_s_max_m": nom["s_max"],
                         "v_to": nom["v_to"]})
    return rows


def shock_sdof(peak_g, duration_s, fn_hz, zeta, dt=1e-6):
    """SDOF 半正弦基座冲击（教科书）：返回传感器峰值响应 (g)。

    m*ddot_y + c*dot_y + k*y = -m*ddot_u，基座加速度 u 为半正弦。
    """
    omega_n = 2.0 * math.pi * fn_hz
    y, v = 0.0, 0.0
    n = int(6.0 * duration_s / dt) + 1
    peak_resp = 0.0
    for i in range(n):
        t = i * dt
        if t <= duration_s:
            ddu = peak_g * G * math.sin(math.pi * t / duration_s)
        else:
            ddu = 0.0
        a = -ddu - 2.0 * zeta * omega_n * v - omega_n * omega_n * y
        v += a * dt
        y += v * dt
        resp = abs(a + ddu) / G  # 绝对加速度（传感器所测）
        if resp > peak_resp:
            peak_resp = resp
    return peak_resp


def run_all(out_dir):
    os.makedirs(out_dir, exist_ok=True)
    rows = sweep()
    path = os.path.join(out_dir, "sweep.csv")
    import csv
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    def g(slack, c):
        return next(r for r in rows if r["slack_m"] == slack and r["c"] == c)

    # J1 负对照：c=0 能量守恒 + slack 无影响
    ref = g(0.0, 0.0)
    j1 = abs(ref["nominal_loss_j"]) < 1e-9
    for slack in SLACKS_M:
        if abs(g(slack, 0.0)["nominal_loss_j"] - ref["nominal_loss_j"]) > 1e-9:
            j1 = False
        if abs(g(slack, 0.0)["pert_s_max_m"] - ref["pert_s_max_m"]) > 1e-9:
            j1 = False

    # J2/J3 单调性（J2 只在可起跳行间比较；loss=None 行不进检查）
    j2, j3 = True, True
    for slack in SLACKS_M:
        losses = [(c, g(slack, c)["nominal_loss_j"]) for c in CS
                  if g(slack, c)["nominal_loss_j"] is not None]
        for i in range(1, len(losses)):
            if losses[i][1] < losses[i - 1][1] - 1e-12:
                j2 = False
        base = g(slack, 0.0)["pert_s_max_m"]
        smax = [g(slack, c)["pert_s_max_m"] for c in CS]
        for i in range(1, len(smax)):
            if smax[i] > smax[i - 1] + 1e-12:
                j3 = False
        engaged = slack < base - 1e-12   # 阻尼可介入域
        if engaged:
            for c in CS[1:]:
                if g(slack, c)["pert_s_max_m"] > base - 1e-12:
                    j3 = False

    # J4 trade-off：slack>0 且标称零损失、受扰 s_max 降 >=10%
    base_pert = g(0.0, 0.0)["pert_s_max_m"]
    hits = []
    for slack in SLACKS_M[1:]:
        for c in CS[1:]:
            r = g(slack, c)
            if r["nominal_loss_j"] is not None and r["nominal_loss_j"] < 1e-9 and \
                    r["pert_s_max_m"] <= base_pert * 0.90 - 1e-12:
                hits.append({"slack_m": slack, "c": c,
                             "reduction_pct": round(
                                 (1 - r["pert_s_max_m"] / base_pert) * 100, 1)})
    j4 = bool(hits)

    no_takeoff = [{"slack_m": r["slack_m"], "c": r["c"]}
                  for r in rows if r["status"] != "OK"]
    report = {"verdict": {"J1": "PASS" if j1 else "FAIL",
                          "J2": "PASS" if j2 else "FAIL",
                          "J3": "PASS" if j3 else "FAIL",
                          "J4": "PASS" if j4 else "FAIL"},
              "j4_hits": hits, "no_takeoff": no_takeoff,
              "sweep_csv": path}
    return report


def main(argv=None):
    ap = argparse.ArgumentParser(description="跳跃机器人 slack 减振扫参")
    ap.add_argument("--out", default=os.path.join(os.path.dirname(__file__), "..", "out"))
    ap.add_argument("--shock", action="store_true", help="输出 20g 冲击谱示例")
    args = ap.parse_args(argv)
    rep = run_all(args.out)
    print(json.dumps(rep["verdict"], ensure_ascii=False))
    if rep["j4_hits"]:
        print("J4 trade-off 命中:", rep["j4_hits"][:3], "...")
    if args.shock:
        for z in (0.0, 0.05, 0.1, 0.3):
            r = shock_sdof(20.0, 0.002, 200.0, z)
            print("20g/2ms 半正弦，fn=200Hz zeta=%.2f -> 传感器峰值 %.1f g" % (z, r))
    return 0 if all(v == "PASS" for v in rep["verdict"].values()) else 1


if __name__ == "__main__":
    sys.exit(main())
