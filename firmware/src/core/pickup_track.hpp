#pragma once
// Pickup-edge tracking: which wheel angle each captured pickup edge is, and the
// crank angle of an event bracketed by two of them. Pure (no SDK), so the host
// tests cover it.
//
// Why ratios, not a threshold in ticks: the sync gap used to be found by a gap
// threshold scaled from the COMMANDED rpm. The emitter applies a new rpm only at
// a rev boundary, so on a fast ramp down the command runs ahead of the real
// pickup; once it fell below ~0.65x the real rpm, the real sync gap read shorter
// than the threshold, sync was lost, and every edge became unbracketable. Gap
// RATIOS need no rpm at all: within one rev the emitter's speed is constant, so
// the sync gap against the larger of the two gaps before it is an exact,
// speed-free ratio (3.4 on the SRV250 wheel, every other gap <= 1).
//
// Why no NaN sentinel: the RP2040's float and double routines treat NaN as an
// infinity (PICO_FLOAT_PROPAGATE_NANS is off), so a NaN angle came out of the
// interpolation as +inf and hung to_btdc's fold. An edge carries an explicit
// `known` flag instead.
#include "core/types.hpp"

#include <cstddef>
#include <cstdint>

namespace core {

// One captured pickup edge: its time, its wheel angle within the rev (small, in
// [0, wheel)), the rev it belongs to, and whether that angle is known.
struct PkEdge {
  std::uint64_t t = 0;
  float intra = 0.0f;
  std::uint32_t rev = 0;
  bool known = false;
};

// The pattern's edge angles in emitted order (leading, trailing per tooth).
struct EdgePattern {
  float angle[kMaxTeeth * 2]{};
  std::size_t n = 0;
  float wheel_deg = 360.0f;
};

EdgePattern edge_pattern_from_cfg(const Config& cfg);

// The ratio a gap must reach against the larger of the two gaps before it to be
// the sync gap: the geometric mean of the sync gap's own ratio and the largest
// ratio of any other gap in a rev at constant speed. 0 if the pattern cannot be
// synced this way (fewer than 3 edges, or no gap stands out).
float sync_ratio(const EdgePattern& p);

// Whether a rev emitted with edge times `timing` (time-degrees, see
// core::timing_pattern) still syncs against `ratio` with `margin` to spare
// either way: its sync gap at least ratio x margin, every other gap at most
// ratio / margin, each against the larger of the two gaps before it.
bool sync_stands_out(const EdgePattern& timing, float ratio, float margin);

// Assigns each pickup edge its angle. A gap at least sync_ratio x the larger of
// the two gaps before it is a sync gap. Searching, a sync gap is only a
// candidate: it is confirmed when the next one comes exactly one rev of edges
// later, and only then are edges labelled (a speed change at a rev boundary can
// make a gap just after it look like a sync gap; one rev of confirmation keeps
// that from ever labelling an edge wrongly). Synced, the edges are counted: the
// sync gap must come exactly after the rev's last edge, and from the rev's 3rd
// edge on (where both gaps compared with lie in the same rev, at one speed) a
// sync gap anywhere else means a missing edge. Either mismatch drops the labels
// until the next confirmed rev.
class SyncTracker {
public:
  void init(const EdgePattern& p);

  // Feed the next pickup edge (time in ticks); returns it labelled. `idx` is
  // its index within the rev (valid when known): 0 is tooth-0's leading edge.
  struct Labelled {
    PkEdge edge;
    std::size_t idx = 0;
  };
  Labelled on_edge(std::uint64_t t);

  bool synced() const { return synced_; }
  // The current rev index: 0 from the first sync, +1 per sync after it.
  std::uint32_t rev() const { return rev_; }

private:
  bool is_sync_gap(std::uint64_t gap) const;

  enum class State : std::uint8_t { Searching, Candidate, Synced };

  EdgePattern p_{};
  float ratio_ = 0.0f;
  std::uint64_t last_t_ = 0;
  std::uint64_t gap1_ = 0; // the gap before the current one
  std::uint64_t gap2_ = 0; // the one before that
  std::size_t edges_seen_ = 0;
  State state_ = State::Searching;
  bool synced_ = false; // state_ == Synced
  bool ever_synced_ = false;
  std::size_t idx_ = 0; // index of the last edge within its rev (Candidate, Synced)
  std::uint32_t rev_ = 0;
};

// Find the two consecutive known edges around t in the last min(total, cap)
// entries of the ring and return true with the crank angle of t (in the frame
// of the earlier edge's rev) and that rev. False if t is not bracketed by two
// known edges.
bool bracket_pk(const PkEdge* ring, std::uint32_t cap, std::uint32_t total, float wheel_deg,
                std::uint64_t t, float& angle_out, std::uint32_t& rev_out);

} // namespace core
