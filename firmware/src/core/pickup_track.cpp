#include "core/pickup_track.hpp"

#include "core/angle.hpp"

#include <cmath>

namespace core {

EdgePattern edge_pattern_from_cfg(const Config& cfg) {
  EdgePattern p{};
  p.wheel_deg = cfg.wheel_deg > 0.0f ? cfg.wheel_deg : 360.0f;
  const std::size_t tc = cfg.tooth_count > kMaxTeeth ? kMaxTeeth : cfg.tooth_count;
  for (std::size_t i = 0; i < tc; ++i) {
    p.angle[p.n++] = cfg.teeth[i].leading_deg;
    p.angle[p.n++] = cfg.teeth[i].trailing_deg;
  }
  return p;
}

namespace {

// The gap (deg) from edge i to the next one, wrapping at the wheel.
float gap_deg(const EdgePattern& p, std::size_t i) {
  return (i + 1 < p.n) ? (p.angle[i + 1] - p.angle[i]) : (p.angle[0] + p.wheel_deg - p.angle[i]);
}

// Gap i against the larger of the two gaps before it (cyclic, constant speed).
float gap_ratio(const EdgePattern& p, std::size_t i) {
  const float g1 = gap_deg(p, (i + p.n - 1) % p.n);
  const float g2 = gap_deg(p, (i + p.n - 2) % p.n);
  const float m = g1 > g2 ? g1 : g2;
  return m > 0.0f ? gap_deg(p, i) / m : 0.0f;
}

} // namespace

float sync_ratio(const EdgePattern& p) {
  if (p.n < 3)
    return 0.0f;
  // The sync gap closes the rev: from the last edge back to edge 0.
  const std::size_t s = p.n - 1;
  const float r_sync = gap_ratio(p, s);
  float r_other = 0.0f;
  for (std::size_t i = 0; i + 1 < p.n; ++i) {
    const float r = gap_ratio(p, i);
    if (r > r_other)
      r_other = r;
  }
  if (r_sync <= r_other || r_other <= 0.0f)
    return 0.0f;
  return std::sqrt(r_sync * r_other);
}

bool sync_stands_out(const EdgePattern& timing, float ratio, float margin) {
  if (timing.n < 3 || ratio <= 0.0f)
    return false;
  for (std::size_t i = 0; i < timing.n; ++i) {
    const float r = gap_ratio(timing, i);
    const bool is_sync = (i + 1 == timing.n);
    if (is_sync ? r < ratio * margin : r > ratio / margin)
      return false;
  }
  return true;
}

void SyncTracker::init(const EdgePattern& p) {
  *this = SyncTracker{};
  p_ = p;
  ratio_ = sync_ratio(p);
}

bool SyncTracker::is_sync_gap(std::uint64_t gap) const {
  if (ratio_ <= 0.0f || edges_seen_ < 3)
    return false; // two earlier gaps are needed to compare against
  const std::uint64_t m = gap1_ > gap2_ ? gap1_ : gap2_;
  return double(gap) >= double(ratio_) * double(m);
}

SyncTracker::Labelled SyncTracker::on_edge(std::uint64_t t) {
  const std::uint64_t gap = edges_seen_ > 0 ? t - last_t_ : 0;
  const bool sync_gap = is_sync_gap(gap);
  const std::size_t next = idx_ + 1; // this edge's index if the count holds
  switch (state_) {
  case State::Searching:
    if (sync_gap) {
      state_ = State::Candidate;
      idx_ = 0;
    }
    break;
  case State::Candidate:
  case State::Synced: {
    const bool due = (next == p_.n);
    if (sync_gap && due) {
      idx_ = 0;
      if (state_ == State::Synced || ever_synced_)
        ++rev_; // a rev index never repeats, even across a lost sync
      state_ = State::Synced;
      ever_synced_ = true;
    } else if (due) {
      state_ = State::Searching; // no sync gap where due: an extra edge
    } else if (sync_gap && next >= 3) {
      state_ = State::Candidate; // a sync gap early: a missing edge; restart here
      idx_ = 0;
    } else {
      idx_ = next;
    }
    break;
  }
  }
  synced_ = (state_ == State::Synced);
  gap2_ = gap1_;
  gap1_ = gap;
  last_t_ = t;
  ++edges_seen_;

  Labelled out{};
  out.edge.t = t;
  out.edge.rev = rev_;
  out.edge.known = synced_;
  out.edge.intra = synced_ ? p_.angle[idx_] : 0.0f;
  out.idx = idx_;
  return out;
}

// The numeric params (cap, total, wheel_deg, t) are distinct quantities; the proper
// guard is the deferred Ticks/Deg units layer, so for now the callers pass named
// values (as the in-app bracket_pk this replaces did).
// NOLINTBEGIN(bugprone-easily-swappable-parameters)
bool bracket_pk(const PkEdge* ring, std::uint32_t cap, std::uint32_t total, float wheel_deg,
                std::uint64_t t, float& angle_out, std::uint32_t& rev_out) {
  // NOLINTEND(bugprone-easily-swappable-parameters)
  const std::uint32_t valid = (total < cap) ? total : cap;
  if (valid < 2)
    return false;
  for (std::uint32_t k = total - valid; k + 1 < total; ++k) {
    const PkEdge& b = ring[k % cap];
    const PkEdge& a = ring[(k + 1) % cap];
    if (b.t <= t && t < a.t) {
      // The rev counter can jump across a lost sync; only neighbours in the same
      // or the next rev give a meaningful angle span.
      if (!b.known || !a.known || a.rev < b.rev || a.rev - b.rev > 1)
        return false;
      const EdgeRef before{b.t, b.intra};
      const EdgeRef after{a.t, a.intra + float(a.rev - b.rev) * wheel_deg};
      angle_out = interp_angle(t, before, after);
      rev_out = b.rev;
      return true;
    }
  }
  return false;
}

} // namespace core
