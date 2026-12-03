#include "core/angle.hpp"
#include "core/pickup_track.hpp"
#include "doctest/doctest.h"

#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace {

// The SRV250 wheel: 4 teeth, 10 deg wide, leading edges at 0/60/120/180.
core::Config srv250() {
  core::Config c{};
  c.tooth_count = 4;
  c.wheel_deg = 360.0f;
  for (int i = 0; i < 4; ++i) {
    c.teeth[i].leading_deg = 60.0f * float(i);
    c.teeth[i].trailing_deg = 60.0f * float(i) + 10.0f;
  }
  return c;
}

struct TrueEdge {
  std::uint64_t t;
  float angle;
};

// The emitter's stream: each rev at its own constant period (ticks), the period
// changing only at the rev boundary (tooth-0's leading edge), as SoftPattern does.
std::vector<TrueEdge> stream(const core::EdgePattern& p, const std::vector<double>& periods,
                             std::uint64_t t0 = 1000) {
  std::vector<TrueEdge> out;
  double start = double(t0);
  for (double period : periods) {
    for (std::size_t i = 0; i < p.n; ++i)
      out.push_back(
          {std::uint64_t(std::llround(start + p.angle[i] / p.wheel_deg * period)), p.angle[i]});
    start += period;
  }
  return out;
}

// Feed the stream; every edge labelled known must carry its true angle. Returns
// the number of known edges and, via first_known, the index of the first one.
std::size_t check_labels(core::SyncTracker& tr, const std::vector<TrueEdge>& s,
                         std::size_t* first_known = nullptr) {
  std::size_t known = 0;
  for (std::size_t i = 0; i < s.size(); ++i) {
    const core::SyncTracker::Labelled l = tr.on_edge(s[i].t);
    if (l.edge.known) {
      CHECK(l.edge.intra == doctest::Approx(s[i].angle));
      if (known == 0 && first_known)
        *first_known = i;
      ++known;
    }
  }
  return known;
}

constexpr double kTicksPerRevAt1000Rpm = 62.5e6 * 60.0 / 1000.0; // 62.5 MHz capture clock

} // namespace

TEST_CASE("pickup_track: SRV250 sync ratio is the geometric mean of 3.4 and 1") {
  const core::EdgePattern p = core::edge_pattern_from_cfg(srv250());
  REQUIRE(p.n == 8);
  CHECK(core::sync_ratio(p) == doctest::Approx(std::sqrt(3.4f)));
}

TEST_CASE("pickup_track: constant speed labels every edge from the confirmed rev on") {
  const core::EdgePattern p = core::edge_pattern_from_cfg(srv250());
  core::SyncTracker tr;
  tr.init(p);
  const std::vector<TrueEdge> s = stream(p, std::vector<double>(10, kTicksPerRevAt1000Rpm));
  std::size_t first = 0;
  const std::size_t known = check_labels(tr, s, &first);
  // rev 0 closes with the first sync gap (a candidate); rev 1 closes with the
  // second, one rev of edges later, which confirms it: edge 0 of rev 2 is the first known.
  CHECK(first == 16);
  CHECK(known == s.size() - 16);
  CHECK(tr.rev() == 7);
}

TEST_CASE("pickup_track: the rig's hang -- a ramp down far behind its command stays synced") {
  // Rev periods from the 2026-12-04 hang (ticks, 62.5 MHz): 383 rpm, then 310,
  // then 222 rpm, while the command was already at 128 rpm. The old threshold
  // (scaled from the command) lost sync here; ratios do not depend on it.
  const core::EdgePattern p = core::edge_pattern_from_cfg(srv250());
  core::SyncTracker tr;
  tr.init(p);
  const std::vector<double> periods = {9791127.0, 9791127.0, 12096751.0, 16890000.0, 16890000.0};
  const std::vector<TrueEdge> s = stream(p, periods);
  std::size_t first = 0;
  CHECK(check_labels(tr, s, &first) == s.size() - 16);
  CHECK(first == 16);
}

TEST_CASE("pickup_track: harsh per-rev speed changes never mislabel and keep sync") {
  const core::EdgePattern p = core::edge_pattern_from_cfg(srv250());
  for (double step : {1.5, 3.0, 6.0, 10.0, 1.0 / 1.5, 1.0 / 3.0, 1.0 / 6.0, 1.0 / 16.0}) {
    CAPTURE(step);
    core::SyncTracker tr;
    tr.init(p);
    std::vector<double> periods = {kTicksPerRevAt1000Rpm, kTicksPerRevAt1000Rpm};
    for (int i = 0; i < 3; ++i)
      periods.push_back(periods.back() * step);
    const std::vector<TrueEdge> s = stream(p, periods);
    CHECK(check_labels(tr, s) == s.size() - 16);
  }
}

// An extra or a missing edge is seen only at the rev's next sync check (as before
// the ratio tracker): the edges from the glitch to that check may carry a wrong
// angle, then the labels drop until a rev is confirmed again. The rig captures
// its own emitted pulses, so this is a bound, not an expected case.
TEST_CASE("pickup_track: an extra or a missing edge mislabels at most to the end of its rev") {
  const core::EdgePattern p = core::edge_pattern_from_cfg(srv250());
  const std::vector<TrueEdge> clean = stream(p, std::vector<double>(7, kTicksPerRevAt1000Rpm));

  // Wrong labels (a NaN truth counts as wrong), by edge index.
  const auto wrong_labels = [&](const std::vector<TrueEdge>& s, core::SyncTracker& tr) {
    std::vector<std::size_t> wrong;
    for (std::size_t i = 0; i < s.size(); ++i) {
      const core::SyncTracker::Labelled l = tr.on_edge(s[i].t);
      if (l.edge.known && !(std::fabs(l.edge.intra - s[i].angle) < 1e-3f))
        wrong.push_back(i);
    }
    return wrong;
  };

  SUBCASE("extra edge mid-rev") {
    std::vector<TrueEdge> s = clean;
    // Between edges 2 and 3 of rev 2 (indices 18, 19).
    s.insert(s.begin() + 19,
             TrueEdge{(s[18].t + s[19].t) / 2, std::numeric_limits<float>::quiet_NaN()});
    core::SyncTracker tr;
    tr.init(p);
    for (std::size_t i : wrong_labels(s, tr))
      CHECK((i >= 19 && i < 24)); // the glitch to the end of its rev
    CHECK(tr.synced());           // confirmed again by the end
  }

  SUBCASE("missing edge") {
    std::vector<TrueEdge> s = clean;
    s.erase(s.begin() + 20); // edge 4 of rev 2
    core::SyncTracker tr;
    tr.init(p);
    for (std::size_t i : wrong_labels(s, tr))
      CHECK((i >= 20 && i < 23));
    CHECK(tr.synced());
  }
}

TEST_CASE("pickup_track: bracket_pk interpolates between known edges, across the rev boundary") {
  core::PkEdge ring[4]{};
  ring[0] = {1000, 180.0f, 5, true};
  ring[1] = {1100, 190.0f, 5, true};
  ring[2] = {2800, 0.0f, 6, true}; // after the 170 deg sync gap
  float ang = 0.0f;
  std::uint32_t rev = 0;
  REQUIRE(core::bracket_pk(ring, 4, 3, 360.0f, 1950, ang, rev));
  CHECK(ang == doctest::Approx(275.0f)); // halfway from 190 to 360
  CHECK(rev == 5);
}

TEST_CASE("pickup_track: bracket_pk refuses unknown edges and rev jumps") {
  core::PkEdge ring[4]{};
  float ang = 0.0f;
  std::uint32_t rev = 0;

  ring[0] = {1000, 0.0f, 0, false};
  ring[1] = {1100, 0.0f, 0, false};
  CHECK_FALSE(core::bracket_pk(ring, 4, 2, 360.0f, 1050, ang, rev)); // the rig's hang

  ring[0] = {1000, 180.0f, 5, true};
  ring[1] = {1100, 0.0f, 9, true}; // known, but four revs later (sync lost between)
  CHECK_FALSE(core::bracket_pk(ring, 4, 2, 360.0f, 1050, ang, rev));
}

TEST_CASE("angle: to_btdc terminates on an infinite spark angle") {
  // -inf + 360 stays -inf: the unbounded fold hung core1 here.
  const float inf = std::numeric_limits<float>::infinity();
  const float b = core::to_btdc(inf, 130.0f, 360.0f);
  CHECK_FALSE((b >= 0.0f && b < 360.0f)); // out of range: visibly wrong, not hung
  CHECK(core::to_btdc(130.0f - 720.0f - 30.0f, 130.0f, 360.0f) == doctest::Approx(30.0f));
  CHECK(core::to_btdc(130.0f + 690.0f, 130.0f, 360.0f) == doctest::Approx(30.0f));
}
