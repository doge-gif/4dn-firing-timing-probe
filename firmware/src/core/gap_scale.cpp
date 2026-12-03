#include "core/gap_scale.hpp"

namespace core {

std::size_t edge_time_fracs(const Config& c, unsigned parity, float* out) {
  const std::size_t tc = c.tooth_count > kMaxTeeth ? kMaxTeeth : c.tooth_count;
  const float wheel = c.wheel_deg > 0.0f ? c.wheel_deg : 360.0f;
  if (tc == 0)
    return 0;
  // Scaled durations (deg at the even speed x factor) of each edge gap, edge j to j+1.
  float dur[2 * kMaxTeeth]{};
  float total = 0.0f;
  for (std::size_t i = 0; i < tc; ++i) {
    const float s = c.gap_scale[(parity & 1u) * tc + i];
    const float lead = c.teeth[i].leading_deg;
    const float trail = c.teeth[i].trailing_deg;
    const float next = (i + 1 < tc) ? c.teeth[i + 1].leading_deg : c.teeth[0].leading_deg + wheel;
    dur[2 * i] = (trail - lead) * s;
    dur[2 * i + 1] = (next - trail) * s;
    total += dur[2 * i] + dur[2 * i + 1];
  }
  // Edge 0 stays where the even wheel has it; the rev's gaps share the rest.
  float t = c.teeth[0].leading_deg / wheel;
  for (std::size_t j = 0; j < 2 * tc; ++j) {
    out[j] = t;
    t += dur[j] / total;
  }
  return 2 * tc;
}

EdgePattern timing_pattern(const Config& c, unsigned parity) {
  EdgePattern p{};
  p.wheel_deg = c.wheel_deg > 0.0f ? c.wheel_deg : 360.0f;
  float f[2 * kMaxTeeth]{};
  p.n = edge_time_fracs(c, parity, f);
  for (std::size_t j = 0; j < p.n; ++j)
    p.angle[j] = f[j] * p.wheel_deg;
  return p;
}

} // namespace core
