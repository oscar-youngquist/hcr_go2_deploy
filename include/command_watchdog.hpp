#pragma once
#include <cstdint>
namespace unitree::common {
// Times are steady-clock nanoseconds. A command carries the sensor timestamp
// used to compute it, so a quick result from an old snapshot cannot look fresh.
// Zero is the never-received sentinel. Reject future stamps too: accepting
// mixed clock domains could otherwise mask a stale packet for an arbitrary
// duration. Production callers must use the same monotonic clock throughout.
inline bool freshTimestamp(int64_t now,int64_t timestamp,int64_t maximum_age) {
    return timestamp>0&&now>=timestamp&&now-timestamp<=maximum_age;
}
// Three independent checks: data are still arriving; the sample used by this
// command is recent; and computation produced this command recently. Receiving
// new sensor packets cannot extend a stalled solver's command lifetime.
// This pure predicate is shared with deterministic mock-clock tests.
inline bool commandCanPublish(int64_t now,int64_t sensor,int64_t produced,int64_t source,
                              int64_t sensor_timeout,int64_t command_timeout) {
    return freshTimestamp(now,sensor,sensor_timeout)&&freshTimestamp(now,source,sensor_timeout)&&
           freshTimestamp(now,produced,command_timeout);
}
}
