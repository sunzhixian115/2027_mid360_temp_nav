=== 实车可用 RL 模型说明（pb_rl_pursuit_controller/models） ===

1. diff_v1_2mps_smooth.bin   [当前默认上车用]
   - 适用底盘: 差速模式（只发 vx + wz，vy 恒为 0，麦轮测试车用）
   - 特点    : 最高 2.0 m/s，内置 EMA 0.50 平滑 + 5 层防抖，支持倒车
   - 对应配置: drive_mode: "diff", v_model_max: 2.0, w_model_max: 3.0, cmd_smooth_alpha: 0.50

2. omni_v4_2p5mps_smooth.bin  [推荐：全向/半舵/四舵满速防抖版]
   - 适用底盘: 20 kg 半舵 / 四舵 / 全向 / 麦轮通用（80 万步满速版）
   - 特点    : 指令上限 2.5 m/s，原生适配 v_cap=1.2 / 1.9 / 2.5 任意限速，内置 EMA 0.50 防抖 + 过洞红绿灯（越线 0 cm）
   - 对应配置: drive_mode: "omni", v_model_max: 2.5, v_cap: 1.9（按需调）, cmd_smooth_alpha: 0.50

3. omni_v4_1p4mps_smooth.bin
   - 适用底盘: 全向 / 四舵 / 麦轮通用（早期 24 万步版，峰值约 1.4 m/s）
   - 对应配置: drive_mode: "omni", v_model_max: 2.5, cmd_smooth_alpha: 0.50

4. omni_v3_2p5mps_tunnel_raw.bin
   - 适用底盘: 20 kg 四舵哨兵高速过洞版
   - 特点    : 最高 2.5 m/s，带大 yaw 自旋 + 过洞红绿灯，无 EMA 平滑（高增益，勿直接给慢滞后麦轮车用）
   - 对应配置: drive_mode: "omni", v_model_max: 2.5, cmd_smooth_alpha: 1.0

5. omni_lesson5_final_review.bin   [实车和仿真配置默认]
   - 来源为 lesson5_final_review_20261213_191844 的 final.zip，PPO 累计步数 10,772,480。
   - 结构为 146 → 128 (Tanh) → 128 (Tanh) → 2，按 RLW3 格式保存。
   - 配置使用 drive_mode: "omni_costmap"、v_model_max: 2.5、v_cap: 1.9，控制频率为 20 Hz。
   - 策略输入包括路径特征、速度与指令历史、Nav2 局部代价地图。运动反馈沿用现有 TF 位姿差分。
   - 实车和仿真共用此权重。实车动态表现待验证。
