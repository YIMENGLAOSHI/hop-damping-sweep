#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""hop-damping-sweep 测试（零第三方依赖）。"""
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "tools"))

import hop_damping_sweep as hs


class TestStance(unittest.TestCase):
    def test_negative_control_j1(self):
        """J1：c=0 -> 能量守恒、slack 无影响。"""
        r = hs.integrate_stance(hs.V_NOM, 0.0, 0.0)
        self.assertEqual(r["status"], "OK")
        self.assertLess(abs(r["loss"]), 1e-9)
        r2 = hs.integrate_stance(hs.V_NOM, 0.015, 0.0)
        self.assertAlmostEqual(r["s_max"], r2["s_max"], places=9)
        self.assertAlmostEqual(r["v_to"], r2["v_to"], places=9)

    def test_takeoff_velocity_conserved_without_damping(self):
        """结构质：无阻尼起跳速度 = 着陆速度（能量守恒）。"""
        r = hs.integrate_stance(hs.V_NOM, 0.0, 0.0)
        self.assertAlmostEqual(r["v_to"], hs.V_NOM, places=5)

    def test_monotonicity_j2_j3(self):
        """J2 损失随 c 不减；J3 受扰 s_max 随 c 不增。"""
        prev_loss, prev_smax = None, None
        for c in (0.0, 10.0, 25.0, 50.0):
            nom = hs.integrate_stance(hs.V_NOM, 0.0, c)
            per = hs.integrate_stance(hs.V_PERT, 0.0, c)
            if prev_loss is not None:
                self.assertGreaterEqual(nom["loss"] + 1e-12, prev_loss)
                self.assertLessEqual(per["s_max"], prev_smax + 1e-12)
            prev_loss, prev_smax = nom["loss"], per["s_max"]

    def test_tradeoff_j4(self):
        """J4：slack>0 组合标称零损失 + 受扰 s_max 降 >=10%。"""
        base = hs.integrate_stance(hs.V_PERT, 0.0, 0.0)["s_max"]
        found = False
        for slack in (0.010, 0.015, 0.020):
            for c in (50.0, 100.0, 200.0):
                nom = hs.integrate_stance(hs.V_NOM, slack, c)
                per = hs.integrate_stance(hs.V_PERT, slack, c)
                if nom["status"] == "OK" and abs(nom["loss"]) < 1e-9 \
                        and per["s_max"] <= base * 0.90:
                    found = True
        self.assertTrue(found)

    def test_no_takeoff_regime(self):
        """全程阻尼 + 大 c -> NO_TAKEOFF（物理结果，非异常）。"""
        r = hs.integrate_stance(hs.V_NOM, 0.0, 200.0)
        self.assertEqual(r["status"], "NO_TAKEOFF")
        self.assertIsNone(r["loss"])


class TestShock(unittest.TestCase):
    def test_shock_amplification_bounded(self):
        """20g/2ms、fn=200Hz：无阻尼放大 < 30g（教科书冲击谱形状）。"""
        r0 = hs.shock_sdof(20.0, 0.002, 200.0, 0.0)
        self.assertLess(r0, 30.0)
        self.assertGreater(r0, 20.0)

    def test_shock_damping_reduces_peak(self):
        """结构质：阻尼越大峰值响应越小。"""
        peaks = [hs.shock_sdof(20.0, 0.002, 200.0, z) for z in (0.0, 0.1, 0.3)]
        self.assertGreater(peaks[0], peaks[1])
        self.assertGreater(peaks[1], peaks[2])


class TestSweep(unittest.TestCase):
    def test_sweep_runs(self):
        rows = hs.sweep(slacks=(0.0, 0.015), cs=(0.0, 100.0))
        self.assertEqual(len(rows), 4)
        self.assertTrue(all("status" in r for r in rows))


if __name__ == "__main__":
    unittest.main()
