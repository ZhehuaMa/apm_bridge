# C20S/C40D/C200T 云台台架判别探针

换机型/换固件后复验协议符号约定用。方法论文档见 `doc/gimbal_protocol_verified.md` 附录 C。
依赖：`/usr/bin/python3 -m pip install pyserial`（系统 python3）。

| 脚本 | 用途 |
|---|---|
| `probe_angle_domain.py` | LOCK+角度 ±10° 阶跃：姿态域符号、姿态↔编码器关系 |
| `probe_rate_fpv_domain.py` | 真实角速度 ±30°/s + FPV+角度 ±20°：速率命令域、FPV 相对角域 |
| `probe_direction_ab.py` | A/B 两段 ±30° 摆动：肉眼判别 cam+/op+ 的绝对抬头/低头方向 |
| `probe_manual_log.py <out.tsv>` | 60s 全遥测 50Hz 记录器：手动滚转/偏航激励后离线判符号 |
| `probe_go_zero.py` | go_zero 回中位行为（实测 C20S fw38: 完全无效，不回中不干扰） |
| `probe_fpv_to_lock.py` | FPV+角度0(fl_sens=15)→LOCK+速率 转换：回中原语与模式切换连续性 |
| `probe_aim_after_home.py` | 复刻节点 home_on_connect+AIM 速率律：回中后 AIM 收敛性 |

用法示例：
```
/usr/bin/python3 -I probe_angle_domain.py          # 直接跑, 云台在 /dev/ttyUSB0
/usr/bin/python3 -I probe_manual_log.py /tmp/log.tsv
```
注意：若上一工具退出时发过 STOP（如 gimbal_selftest/驱动），需先发 START（probe 脚本会在
首包发 cmd=2 的场合自行处理；手动场景用 probe_rate_fpv_domain.py 开头补发）。

## `mission_live.py` MISSION bench check

The bridge connects directly to an upright C20S gimbal and uses a simulated
flight controller over TCP. The script reads camera orientation from
`/fpv/gimbal` and projects a fixed world target into the image. It publishes
a bounding box while the target is in view. With the hardware YAML, AIM
should settle at 80° above the nose and the MISSION pitch window spans joint
angles from −70° to +20°.

The script checks the AIM baseline, enters MISSION, and starts with a target
above the AIM direction. It moves the target in steps of at most 15° so it
stays in view. Each step must converge. It then withdraws the target to check
that the gimbal holds, exits MISSION back to AIM, and disarms.

```bash
ROS_DOMAIN_ID=42 python3 mission_live.py
ROS_DOMAIN_ID=42 python3 mission_live.py --port /dev/ttyUSB1 --targets 88 75 60 45 60
ROS_DOMAIN_ID=42 python3 mission_live.py --binary /path/to/custom_link_bridge_node --set gimbal.home_timeout_s:=12.0
```

The default gimbal port is `/dev/ttyUSB0`. Set `armed` before `mission`.
Setting both together latches `mission_blocked` and prevents the transition
to MISSION. The simulated flight controller sets the OFFBOARD bit (`1 << 13`)
in its `0x12` `mode_flags` so `rc_manual` is false. Its `0x10` frame must
contain the full 24-byte payload to publish camera orientation.

## Upright C20S bench observations (2026-12-14, fw38)

These observations supplement [the gimbal protocol guide](../../doc/gimbal_protocol_verified.md).

- The camera points up at encoder zero. Positive pitch joint angles move
  the camera toward the tail. The gimbal IMU read 91° at joint zero, 80° at
  −12° to −10° joint angle, horizontal at −96°, and 110° at +16°.
- LOCK angle and LOCK real-rate commands moved the camera. FPV angle commands
  moved it to zero with `op=0`. Nonzero FPV angle commands near the zenith
  produced less than 1° of joint movement.
- For LOCK real-rate commands from 5 to 150°/s, motion began after 30–80 ms.
  The mean rate error was at most 15%, and overshoot after stopping was at
  most 7°. The gimbal also accepted 600°/s. The IMU pitch wraps at ±180°.
  It read −147.6° at a joint angle of +117.6°.
- The difference between IMU pitch and `90° + joint angle` was +6.5° at
  horizontal, +5° to +7.4° from 20° to 70°, +1° to +2° at 80°, and about
  zero from 91° to 95°. Measured return angles repeated within 0.5°. An
  optical reference would distinguish encoder or transmission error from IMU
  error.
- The old bridge commanded zero pitch rate in all 97 samples where a target
  below the boresight called for correction. Its MISSION window omitted the
  upright mounting offset.
- The serial connection should be direct. An intermediate relay added about
  90 ms of feedback delay and made AIM unstable in the bench setup.
