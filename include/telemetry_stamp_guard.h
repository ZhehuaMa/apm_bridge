#pragma once

#include <cstdint>

namespace apm_bridge
{

/// 遥测时间戳单调性保护（client->setTelemetryCallback 入口）。只用于载荷以飞控 ts_us 开头、
/// 且时间戳会被发布的帧（0x10/0x11/0x12/0x14/0x16）：0x13 电机帧开头是电机数据，客户端会把它
/// 当成时间戳换算出一个任意时刻，不能进入本保护。
///
/// 遥测帧的 hostUs 是飞控时间戳经对时模型（偏置 + 漂移率拟合）换算到主机墙钟的
/// 采样时刻。模型每收一个对时样本都会重拟合，连续野值后还会整体重锁定；实机飞控
/// 晶振漂移大（实测达 ±7000 ppm），重拟合/重锁定都可能让换算结果比上一帧小一步，
/// 而主机本地时钟并没有任何跳变。下游不接收倒退的时间戳：陀螺积分的 dt、姿态/云台
/// 历史的插值、ROS 消息时间戳都会出问题。
///
/// 规则：
///   - hostUs 不小于上一帧接受的值：接受，并更新基线。
///   - hostUs 回退，且本地墙钟相对单调钟没有跳变：判为对时模型造成的回退，本帧
///     不处理（丢弃），基线保持不变，直到 hostUs 重新超过它。
///   - hostUs 回退，但本地墙钟相对单调钟确实跳变了（NTP 步进 / 人工对时）：这是
///     真实的时间线变化，接受并重新基线。
///   - 保护性上限：因回退连续丢弃的时间超过 max_starvation_us（单调钟）时重新
///     基线并接受，避免模型严重偏差时遥测被长期饿死。
///
/// 只在链路读取线程（遥测回调）使用，非线程安全。
class TelemetryStampGuard
{
public:
    enum class Verdict : uint8_t
    {
        Accept,   // 时间戳单调（或丢弃后重新越过基线），正常处理
        Dropped,  // 对时模型造成的回退：本帧不处理
        Rebased,  // 接受了一个回退的帧（本地时钟跳变 / 丢弃超限）：时间线被重新基线，值得记一笔
    };

    /// local_step_us: 相邻两次调用之间 (墙钟 - 单调钟) 的变化超过它即视为本地时钟
    /// 被改动（正常抖动在微秒级，NTP 渐变调整在每秒百微秒级）。
    /// max_starvation_us: 连续丢弃的最长单调时间，<= 0 表示不限。
    void configure(int64_t local_step_us, int64_t max_starvation_us)
    {
        local_step_us_ = local_step_us;
        max_starvation_us_ = max_starvation_us;
    }

    /// hostUs: 客户端换算出的采样时刻（墙钟域，us）；monoUs / wallUs: 此刻的本地
    /// 单调钟与墙钟（us）。
    Verdict accept(int64_t hostUs, uint64_t monoUs, uint64_t wallUs)
    {
        if (!based_)
            return rebase(hostUs, monoUs, wallUs, false);

        if (hostUs >= last_host_us_)
            return rebase(hostUs, monoUs, wallUs, false);

        // hostUs 回退：先看本地时间线是否真的变了。
        const int64_t wall_step = static_cast<int64_t>(wallUs) - last_wall_us_;
        const int64_t mono_step = static_cast<int64_t>(monoUs) - last_mono_us_;
        if (wall_step - mono_step > local_step_us_ || mono_step - wall_step > local_step_us_)
            return rebase(hostUs, monoUs, wallUs, true); // 本地时钟被改动：回退是真实的

        // 本地时间连续，回退来自对时模型：不处理本帧。
        if (drop_since_mono_us_ == 0)
            drop_since_mono_us_ = monoUs;
        if (max_starvation_us_ > 0 &&
            static_cast<int64_t>(monoUs) - static_cast<int64_t>(drop_since_mono_us_) > max_starvation_us_)
            return rebase(hostUs, monoUs, wallUs, true); // 丢弃超限：宁可接受一次回退也不饿死遥测
        ++dropped_;
        return Verdict::Dropped;
    }

    uint64_t dropped() const
    {
        return dropped_;
    }

    void reset()
    {
        based_ = false;
        drop_since_mono_us_ = 0;
    }

private:
    Verdict rebase(int64_t hostUs, uint64_t monoUs, uint64_t wallUs, bool accepted_backwards)
    {
        based_ = true;
        last_host_us_ = hostUs;
        last_mono_us_ = static_cast<int64_t>(monoUs);
        last_wall_us_ = static_cast<int64_t>(wallUs);
        const Verdict verdict = accepted_backwards ? Verdict::Rebased : Verdict::Accept;
        drop_since_mono_us_ = 0;
        return verdict;
    }

    int64_t local_step_us_ = 1000;
    int64_t max_starvation_us_ = 500000;
    bool based_ = false;
    int64_t last_host_us_ = 0;
    int64_t last_mono_us_ = 0;
    int64_t last_wall_us_ = 0;
    uint64_t drop_since_mono_us_ = 0;
    uint64_t dropped_ = 0;
};

} // namespace apm_bridge
