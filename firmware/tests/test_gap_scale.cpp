#include "constants.hpp"
#include "core/config.hpp"
#include "core/gap_scale.hpp"
#include "core/pickup_track.hpp"
#include "doctest/doctest.h"

#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace {

core::LoadResult with_gap_scale(const std::string& v) {
  const std::string ini = std::string(cfg::kDefaultConfigIni) + "\nGAP_SCALE = " + v + "\n";
  return core::load_config(ini);
}

// Tooth-gap shares measured on the bike at 4000 rpm (old scope set of the
// original, capture 2: even / odd revs), as factors of the even wheel, and the
// same shape amplified k times.
std::string bike_shape(double k) {
  const double even[4] = {59.89 / 60, 60.44 / 60, 60.27 / 60, 179.40 / 180};
  const double odd[4] = {59.93 / 60, 60.37 / 60, 60.18 / 60, 179.52 / 180};
  std::string s;
  for (int r = 0; r < 2; ++r)
    for (int i = 0; i < 4; ++i) {
      const double f = 1.0 + k * ((r == 0 ? even[i] : odd[i]) - 1.0);
      s += (s.empty() ? "" : ":") + std::to_string(f);
    }
  return s;
}

} // namespace

TEST_CASE("gap_scale: absent means the even wheel") {
  const core::LoadResult lr = core::load_config(cfg::kDefaultConfigIni);
  REQUIRE(lr.ok);
  float f[16]{};
  REQUIRE(core::edge_time_fracs(lr.config, 0, f) == 8);
  const float even[8] = {0, 10, 60, 70, 120, 130, 180, 190};
  for (int j = 0; j < 8; ++j)
    CHECK(f[j] * 360.0f == doctest::Approx(even[j]));
}

TEST_CASE("gap_scale: parses 8 factors and stretches each tooth gap, keeping the rev") {
  const core::LoadResult lr = with_gap_scale("1 : 1.25 : 1 : 1 : 1 : 1 : 1 : 1");
  REQUIRE(lr.ok);
  float f[16]{};
  core::edge_time_fracs(lr.config, 0, f);
  // Even rev: tooth gap 1 (60 -> 120) at 1/1.25 speed. Scaled sum: 60+75+60+180
  // = 375 deg of time for the 360 deg rev.
  CHECK(f[2] * 375.0f == doctest::Approx(60.0f));  // tooth 1 leading
  CHECK(f[3] * 375.0f == doctest::Approx(72.5f));  // its trailing: 10 deg x 1.25
  CHECK(f[4] * 375.0f == doctest::Approx(135.0f)); // tooth 2 leading
  CHECK(f[6] * 375.0f == doctest::Approx(195.0f)); // tooth 3 leading
  core::edge_time_fracs(lr.config, 1, f);          // odd rev: even
  CHECK(f[6] * 360.0f == doctest::Approx(180.0f));
}

TEST_CASE("gap_scale: wrong count, a factor <= 0, junk, or a hidden sync gap is rejected") {
  CHECK(with_gap_scale("1:1:1:1").error == core::ConfigError::GapScale);
  CHECK(with_gap_scale("1:1:1:1:1:1:1:1:1").error == core::ConfigError::GapScale);
  CHECK(with_gap_scale("1:1:1:1:1:1:0:1").error == core::ConfigError::GapScale);
  CHECK(with_gap_scale("1:1:1:1:1:1:-1:1").error == core::ConfigError::GapScale);
  CHECK(with_gap_scale("1:1:1:x:1:1:1:1").error == core::ConfigError::GapScale);
  // The 180 deg gap squeezed to a third: the sync gap no longer stands out.
  CHECK(with_gap_scale("1:1:1:0.34:1:1:1:0.34").error == core::ConfigError::GapScale);
  // A tooth gap doubled: its 50 deg part reads like a sync gap to the rig's tracker.
  CHECK(with_gap_scale("1:1:2:1:1:1:1:1").error == core::ConfigError::GapScale);
}

TEST_CASE("gap_scale: the bike's 4000 rpm shape, up to 10x, loads and keeps the rig synced") {
  for (double k : {1.0, 2.0, 5.0, 10.0}) {
    CAPTURE(k);
    const core::LoadResult lr = with_gap_scale(bike_shape(k));
    REQUIRE(lr.ok);
    // Emit 8 revs (720 deg cycles alternate) and track them as the rig does.
    float f[2][16]{};
    core::edge_time_fracs(lr.config, 0, f[0]);
    core::edge_time_fracs(lr.config, 1, f[1]);
    const core::EdgePattern even = core::edge_pattern_from_cfg(lr.config);
    core::SyncTracker tr;
    tr.init(even);
    const double period = 937500.0; // 4000 rpm at 62.5 MHz
    std::size_t known = 0;
    std::size_t n = 0;
    for (int rev = 0; rev < 8; ++rev)
      for (std::size_t j = 0; j < 8; ++j, ++n) {
        const auto t = std::uint64_t(std::llround(1000 + (rev + f[rev & 1][j]) * period));
        const core::SyncTracker::Labelled l = tr.on_edge(t);
        if (l.edge.known) {
          CHECK(l.edge.intra == doctest::Approx(even.angle[j]));
          ++known;
        }
      }
    CHECK(known == n - 16);
  }
}
