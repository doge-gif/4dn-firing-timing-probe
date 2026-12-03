#pragma once
// Uneven pulses: where in its rev the emitter puts each edge when the tooth gaps
// are stretched or squeezed by Config::gap_scale. Pure (no SDK), shared by the
// emitter (hal/soft_pattern.hpp), the config check and the host tests.
#include "core/pickup_track.hpp"
#include "core/types.hpp"

#include <cstddef>

namespace core {

// The time of each edge after the rev's start (tooth-0's leading edge at an even
// wheel), as a fraction of the rev period, for the even (parity 0) or odd
// (parity 1) revs; out[] holds 2 * tooth_count entries in emitted order
// (leading, trailing per tooth). Within tooth gap i (tooth i's leading edge to
// tooth i+1's) the speed is the even speed / gap_scale[parity * tooth_count + i];
// the gaps are then normalised so the rev keeps its period. Returns the edge
// count.
std::size_t edge_time_fracs(const Config& c, unsigned parity, float* out);

// The same as an edge pattern in time-degrees (fraction x wheel): what the
// pickup's gap ratios look like to core::SyncTracker in that rev.
EdgePattern timing_pattern(const Config& c, unsigned parity);

} // namespace core
