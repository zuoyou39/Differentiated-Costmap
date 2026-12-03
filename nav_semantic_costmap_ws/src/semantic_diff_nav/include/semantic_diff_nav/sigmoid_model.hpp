#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace semantic_diff_nav
{

struct ClassModelParams
{
  double r_ban{0.35};
  double r_inf{0.65};  // set r_inf<=r_ban for red-only (static walls)
  double theta_c{8.0};
  double s_v{8.0};
  double x0{0.45};
};

inline double sigmoid(double x)
{
  if (x >= 0.0) {
    const double z = std::exp(-x);
    return 1.0 / (1.0 + z);
  }
  const double z = std::exp(x);
  return z / (1.0 + z);
}

// xi increases with distance; denominator uses (r_inf - r_ban).
inline double normalizedXi(double d, double r_ban, double r_inf)
{
  const double den = std::max(1e-6, r_inf - r_ban);
  return std::clamp((d - r_ban) / den, 0.0, 1.0);
}

inline double costFromXi(double xi, double c_max, double theta_c, double x0)
{
  return c_max * (1.0 - sigmoid(theta_c * (xi - x0)));
}

inline double vmaxFromXi(double xi, double v_free, double s_v, double x0)
{
  return v_free * sigmoid(s_v * (xi - x0));
}

inline unsigned char toNavCost(double c, double c_max)
{
  if (c_max <= 1e-6) {
    return 1;
  }
  const double n = std::clamp(c / c_max, 0.0, 1.0);
  return static_cast<unsigned char>(std::clamp(1.0 + n * 252.0, 1.0, 253.0));
}

inline int8_t toOccPercent(double value, double max_value)
{
  if (max_value <= 1e-6) {
    return 0;
  }
  return static_cast<int8_t>(std::clamp(std::lround(100.0 * value / max_value), 0L, 100L));
}

}  // namespace semantic_diff_nav
