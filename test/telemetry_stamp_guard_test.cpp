// TelemetryStampGuard tests for telemetry_stamp_guard.h: hostUs regressions caused by the
// time-sync model are dropped, those caused by a real local clock change are accepted.
#include "telemetry_stamp_guard.h"

#include <cstdint>
#include <stdexcept>

namespace
{
    using apm_bridge::TelemetryStampGuard;
    using Verdict = TelemetryStampGuard::Verdict;

    constexpr uint64_t kWall0 = 1700000000000000ull; // some wall-clock instant, us
    constexpr uint64_t kMono0 = 123456789ull;        // some steady-clock instant, us

    void require(bool condition, const char *message)
    {
        if (!condition)
            throw std::runtime_error(message);
    }

    // Monotonic telemetry at 5 ms: every frame accepted, nothing dropped.
    void monotonic_stream()
    {
        TelemetryStampGuard g;
        for (int i = 0; i < 100; ++i)
        {
            const uint64_t mono = kMono0 + 5000ull * i;
            require(g.accept(static_cast<int64_t>(kWall0) + 5000 * i - 1200, mono, mono - kMono0 + kWall0) == Verdict::Accept,
                    "monotonic: frame must be accepted");
        }
        require(g.dropped() == 0, "monotonic: nothing may be dropped");
        // two frames of the same controller tick carry the same stamp
        require(g.accept(static_cast<int64_t>(kWall0) + 5000 * 99 - 1200, kMono0 + 500000ull, kWall0 + 500000ull) == Verdict::Accept,
                "monotonic: equal stamp must be accepted");
    }

    // The model re-fits and maps the next frame 2 ms behind the last accepted one while the
    // local clocks run on: dropped until the stamps pass the old baseline again.
    void model_regression_dropped()
    {
        TelemetryStampGuard g;
        const int64_t base = static_cast<int64_t>(kWall0);
        uint64_t mono = kMono0;
        for (int i = 0; i < 10; ++i, mono += 5000)
            require(g.accept(base + 5000 * i, mono, mono - kMono0 + kWall0) == Verdict::Accept, "model: warm-up accepted");
        int64_t last = base + 5000 * 9;
        // refit: the mapping moves 8 ms back, so the next frame (5 ms on) is still 3 ms
        // behind the last accepted stamp: dropped. The frame after that passes the baseline.
        mono += 5000;
        last += 5000;
        require(g.accept(last - 8000, mono, mono - kMono0 + kWall0) == Verdict::Dropped, "model: regressed frame must be dropped");
        const int dropped = 1;
        last += 5000;
        mono += 5000;
        require(g.accept(last - 8000, mono, mono - kMono0 + kWall0) == Verdict::Accept,
                "model: the first frame past the baseline is a normal accept (nothing to warn about)");
        require(g.dropped() == static_cast<uint64_t>(dropped), "model: drop counter");
        // from here the stream is monotonic on the new mapping
        for (int i = 0; i < 10; ++i)
        {
            last += 5000;
            mono += 5000;
            require(g.accept(last - 8000, mono, mono - kMono0 + kWall0) == Verdict::Accept, "model: stream continues");
        }
    }

    // A real local clock change (wall clock set back) makes every later stamp smaller: that
    // is a genuine timeline change and must be accepted at once, not starved.
    void local_clock_step_accepted()
    {
        TelemetryStampGuard g;
        const int64_t base = static_cast<int64_t>(kWall0);
        uint64_t mono = kMono0;
        for (int i = 0; i < 10; ++i, mono += 5000)
            require(g.accept(base + 5000 * i, mono, mono - kMono0 + kWall0) == Verdict::Accept, "step: warm-up accepted");
        // the wall clock is set 1 h back between two frames
        const uint64_t wall = kWall0 + 50000ull + 5000ull - 3600000000ull;
        mono += 5000;
        require(g.accept(base + 50000 - 3600000000ll + 5000, mono, wall) == Verdict::Rebased,
                "step: regression caused by the local clock must be accepted");
        for (int i = 1; i < 10; ++i)
        {
            const uint64_t m = kMono0 + 50000ull + 5000ull * (i + 1);
            require(g.accept(base + 50000 - 3600000000ll + 5000 * (i + 1), m, m - kMono0 + kWall0 - 3600000000ull) == Verdict::Accept,
                    "step: stream continues on the new timeline");
        }
        require(g.dropped() == 0, "step: nothing dropped");
    }

    // NTP slews the wall clock by a few hundred ppm: that is not a clock change.
    void small_wall_drift_is_not_a_step()
    {
        TelemetryStampGuard g;
        const int64_t base = static_cast<int64_t>(kWall0);
        uint64_t mono = kMono0;
        for (int i = 0; i < 10; ++i, mono += 5000)
            require(g.accept(base + 5000 * i, mono, mono - kMono0 + kWall0 + 2 * i) == Verdict::Accept, "slew: warm-up accepted");
        // (the warm-up loop already advanced mono to the next frame) 8 ms back behind the
        // last accepted stamp, with the wall clock still slewing at 400 ppm
        require(g.accept(base + 5000 * 10 - 8000, mono, mono - kMono0 + kWall0 + 20) == Verdict::Dropped,
                "slew: a model regression with a slewing wall clock must be dropped");
    }

    // A model that stays behind for long must not starve the telemetry: after the limit the
    // frame is accepted and the baseline moves.
    void starvation_limit()
    {
        TelemetryStampGuard g;
        g.configure(1000, 50000);
        const int64_t base = static_cast<int64_t>(kWall0);
        uint64_t mono = kMono0;
        for (int i = 0; i < 10; ++i, mono += 5000)
            require(g.accept(base + 5000 * i, mono, mono - kMono0 + kWall0) == Verdict::Accept, "limit: warm-up accepted");
        int dropped = 0;
        int verdict = 0;
        for (int i = 0; i < 20; ++i, mono += 5000)
        {
            verdict = static_cast<int>(g.accept(base + 45000 - 100000, mono, mono - kMono0 + kWall0));
            if (verdict == static_cast<int>(Verdict::Dropped))
                ++dropped;
            else
                break;
        }
        // frames at 0, 5, ... 50 ms after the first drop are dropped (11), the one at 55 ms is accepted
        require(verdict == static_cast<int>(Verdict::Rebased) && dropped == 11, "limit: rebase after 50 ms of drops");
        require(g.dropped() == static_cast<uint64_t>(dropped), "limit: drop counter");
        mono += 5000;
        require(g.accept(base + 45000 - 100000, mono, mono - kMono0 + kWall0) == Verdict::Accept, "limit: stream continues");
    }

    // reset(): the next frame re-baselines whatever its stamp (e.g. link re-established).
    void reset_rebaselines()
    {
        TelemetryStampGuard g;
        const int64_t base = static_cast<int64_t>(kWall0);
        require(g.accept(base + 100000, kMono0, kWall0) == Verdict::Accept, "reset: first frame");
        g.reset();
        require(g.accept(base, kMono0 + 5000, kWall0 + 5000) == Verdict::Accept, "reset: lower stamp after reset is accepted");
    }
}

int main()
{
    monotonic_stream();
    model_regression_dropped();
    local_clock_step_accepted();
    small_wall_drift_is_not_a_step();
    starvation_limit();
    reset_rebaselines();
    return 0;
}
