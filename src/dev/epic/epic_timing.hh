#ifndef EPIC_DEV_EPIC_TIMING_HH
#define EPIC_DEV_EPIC_TIMING_HH

// The compiler's runtime/include/epic_timing.h on gem5's clock: absolute times are
// Ticks, durations ticks, rates bytes per tick.
#include "base/types.hh"

#define EPIC_TIME_T ::gem5::Tick
#include "epic_timing.h"

namespace gem5
{

/** A row timed by `fixed` and by a MemoryBandwidth parameter, ticks per byte.
 */
inline EpicResource
epicResource(EpicResourceKind kind, Tick fixed, double ticksPerByte)
{
    EpicResource row{};
    row.kind = kind;
    row.rows = row.servers = 1;
    row.rate = 1.0 / ticksPerByte;
    row.fixed = fixed;
    return row;
}

} // namespace gem5

#endif
