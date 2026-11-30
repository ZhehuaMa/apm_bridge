// Only the telemetry frames whose payload starts with the controller's ts_us go through the
// time-sync mapping. The motors frame (0x13) starts with motor data: mapped as a timestamp it
// reset the time-sync model on every frame while the motors streamed.
#include "custom_link/frame_time.h"

#include <cstdio>

using namespace custom_link;

namespace
{
    int check(uint8_t msgId, bool expected)
    {
        if (payloadStartsWithFcTime(msgId) == expected)
            return 0;
        std::printf("frame 0x%02X: expected %s\n", msgId, expected ? "stamped" : "not stamped");
        return 1;
    }
}

int main()
{
    int failed = 0;
    failed += check(protocol::MSG_FC_FAST, true);
    failed += check(protocol::MSG_FC_MEDIUM, true);
    failed += check(protocol::MSG_FC_SLOW, true);
    failed += check(protocol::MSG_FC_ODOMETRY, true);
    failed += check(protocol::MSG_FC_ESC_TELEMETRY, true);
    failed += check(protocol::MSG_FC_ATTITUDE_INC, true);   // its first field is the attitude time, mapped the same way
    failed += check(0x13, false);                            // motors: {count, motor values}
    failed += check(protocol::MSG_FC_CLI, false);
    failed += check(protocol::MSG_HOST_CONTROL, false);
    failed += check(protocol::MSG_FC_TIMESYNC, false);
    failed += check(0x00, false);
    failed += check(0xFF, false);
    if (failed == 0)
        std::printf("frame_time_test: OK\n");
    return failed == 0 ? 0 : 1;
}
