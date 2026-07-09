版本：outer_inner_position_loop_v8_2026_07_08

本版只改 Mode==2 飞行/扑翼逻辑，Mode==0 平翅、Mode==1 立翅保留原来的慢速姿态闭环。

一、已应用你的当前实机标定
1. main.h 机械端点：
   CH0 右前：上 883，下 3680
   CH1 左后：上 880，下 3555
   CH2 左前：上 673，下 3315
   CH3 右后：上 820，下 3610

2. main.c 固定摆正中心：
   CH0 右前：2230
   CH1 左后：2150
   CH2 左前：1875
   CH3 右后：2030

3. 当前基础幅度：EP_SYMMETRIC_AMP_ADC = 525
   所以目标大致是 center ± 525，并且会被机械端点安全边距限制。

二、控制逻辑
1. 外环：每完整一个 DOWN+UP 周期统计每个翅膀真实 min/max。
   measured_center = (min + max) / 2
   measured_amp    = (max - min) / 2

2. 外环不移动目标中心，只根据实际偏差修正补力：
   实际中心偏低 -> 加强 ADC 增大方向 outer_pwm_boost_high
   实际中心偏高 -> 加强 ADC 减小方向 outer_pwm_boost_low
   实际幅度不足 -> 双方向增加 outer_pwm_boost_amp

3. 内环：每个翅膀单独追目标ADC。
   PWM = 基础前馈 + Kp * |error| + 滞后补力 + 外环补力
   接近目标且还在冲时，会短时使用 MX115 双高主动刹车。

4. 换向：正常四个翅膀都到位才统一换向；如果半拍超过 timeout，则强制换向保护。

三、Keil Watch 建议观察
fly_target_now[4]
fly_track_error_now[4]
fly_adc_velocity[4]
ep_down_target_now[4]
ep_up_target_now[4]
ep_reached_now[4]
ep_timeout_now
outer_measured_center[4]
outer_center_error_lpf[4]
outer_measured_amp[4]
outer_amp_error_lpf[4]
outer_pwm_boost_high[4]
outer_pwm_boost_low[4]
outer_pwm_boost_amp[4]
fly_brake_active_now[4]

四、调参顺序
1. 先直接烧录测试，不要马上改参数。
2. 如果经常 ep_timeout_now=1，说明当前幅度/频率/力矩组合到不了位：
   优先把 EP_DOWN_TIMEOUT_MS / EP_UP_TIMEOUT_MS 从 120 提到 130，或把 EP_SYMMETRIC_AMP_ADC 从 525 降到 480。
3. 如果能稳定到位但频率低，再把 timeout 从 120 逐步降到 110、105。
4. 如果中心仍偏，先看 outer_center_error_lpf。不要先改中心值，除非确认摆正ADC测错。

五、注意
请在 Keil 里 Rebuild All 后再下载。不要直接烧旧的 MDK 输出 hex。
