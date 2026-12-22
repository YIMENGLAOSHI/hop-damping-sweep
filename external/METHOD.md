# 外协方法 — C-HD2

1. **搭建**：Crazyflie + 3D 打印弹性腿 + 自制 slack damper（弹簧+钢丝绳松弛段）。
2. **分组**：无 damper / 固定阻尼（c 等效 100 N·s/m）/ slack damper（15 mm）。
3. **协议**：每组 100 跳，地面高度随机 ±30%（第 41–60 跳为扰动段），高速相机记 apex。
4. **冲击**：腿顶挂 Hesai JT16 配重，20g/2 ms 半正弦冲击台后扫点云质量（E-J4）。
5. **分析**：`analyze_hop_external.py` 读 data_template.csv 出成功率/高度比（E-J1..3）。
