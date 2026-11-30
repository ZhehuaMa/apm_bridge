#pragma once

#include <cstdint>

#include "custom_link/protocol.h"

namespace custom_link
{
    /// 载荷以飞控 ts_us（u32, micros()）开头、客户端会把它的采样时刻换算到主机时钟并发布的遥测帧。
    ///
    /// 其余帧开头是别的数据：0x13 电机帧是 {count, motor...}，0x15 CLI 响应是请求号。把它们当
    /// 时间戳会换算出任意时刻，并触发"时间线大幅回退 = FC 重启"的检测 —— SITL 打开
    /// motors_stream 时对时模型被每一帧 0x13 重置（两次对时之间几乎一直无效），所有发布出去的
    /// 时间戳退化成到达时刻（2026-11-26 复查发现）。
    inline bool payloadStartsWithFcTime(uint8_t msgId)
    {
        switch (msgId)
        {
        case protocol::MSG_FC_FAST:
        case protocol::MSG_FC_MEDIUM:
        case protocol::MSG_FC_SLOW:
        case protocol::MSG_FC_ODOMETRY:
        case protocol::MSG_FC_ESC_TELEMETRY:
        case protocol::MSG_FC_ATTITUDE_INC:
            return true;
        default:
            return false;
        }
    }
} // namespace custom_link
