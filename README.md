# hop-damping-sweep — 跳跃机器人 slack 可调减振扫参（garden-feasibility 07 号执行线）

> [!NOTE]
> **📌 仓库状态** · 🟢 活跃 · `Python` · 最近推送 2026-12-24 · 提交历史见 [commits](https://github.com/YIMENGLAOSHI/hop-damping-sweep/commits/main) · **research-os 方法与执行线**
> 🏠 [账户主页](https://github.com/YIMENGLAOSHI) ｜ 🗂 [全目录 garden-index](https://github.com/YIMENGLAOSHI/garden-index) ｜ 📜 [运营登记 garden-registry](https://github.com/YIMENGLAOSHI/garden-registry)

零硬件 1D 弹簧-质量跳跃仿真 + slack 阻尼器参数扫描 + 20g 冲击谱。
零第三方依赖（Python 3.8+），判据冻结于代码。

## 一键复现

```
python tools/hop_damping_sweep.py --shock    # J1-J4 + 冲击谱
python -m unittest discover tests            # 8 tests
```

## 核心结论（docs/RESULTS.md）

- **J4 成立**：slack=15 mm + c=100/200 → 标称零损失 + 受扰压缩降 12–16.3%；
  同 c 全程介入（slack=0）→ **NO_TAKEOFF**。可调减振解耦效率与鲁棒性（1D 量化）。
- 20g/2ms 冲击谱：无阻尼放大 27.5 g，ζ=0.3 → 21.5 g；LiDAR 失效阈值 E0 待实测。

## 目录

- `tools/hop_damping_sweep.py` — 扫参 + SDOF 冲击谱
- `docs/` — 审计方法与结论
- `external/` — C-HD2 外协五件套（Crazyflie 实物，EXTERNAL_NOT_RUN）
- `tests/` — 8 项 unittest
