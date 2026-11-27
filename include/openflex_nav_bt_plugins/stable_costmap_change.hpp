#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace openflex_nav_bt_plugins
{

class StableCostmapChangeDetector
{
public:
  void reset()
  {
    baseline_.clear();
    previous_.clear();
    baseline_valid_ = false;
    previous_valid_ = false;
    consecutive_stable_changes_ = 0U;
  }

  void setBaseline(
    const std::vector<uint8_t> & data, uint32_t width, uint32_t height,
    float resolution)
  {
    baseline_ = data;
    baseline_width_ = previous_width_ = width;
    baseline_height_ = previous_height_ = height;
    baseline_resolution_ = previous_resolution_ = resolution;
    baseline_valid_ = previous_valid_ = !data.empty();
    previous_ = data;
    consecutive_stable_changes_ = 0U;
  }

  bool observe(
    const std::vector<uint8_t> & data, uint32_t width, uint32_t height,
    float resolution)
  {
    if (!baseline_valid_ || data.empty()) {
      updatePrevious(data, width, height, resolution);
      consecutive_stable_changes_ = 0U;
      return false;
    }

    const bool changed_from_failure = !sameGeometry(
      data, width, height, resolution, baseline_, baseline_width_,
      baseline_height_, baseline_resolution_) || changedCellCount(data, baseline_) >= 5U;
    const bool stable_since_previous = previous_valid_ && sameGeometry(
      data, width, height, resolution, previous_, previous_width_,
      previous_height_, previous_resolution_) && changedCellCount(data, previous_) <= 5U;

    if (!changed_from_failure) {
      consecutive_stable_changes_ = 0U;
    } else if (stable_since_previous) {
      ++consecutive_stable_changes_;
    } else {
      consecutive_stable_changes_ = 1U;
    }
    updatePrevious(data, width, height, resolution);
    return consecutive_stable_changes_ >= 2U;
  }

private:
  static bool sameGeometry(
    const std::vector<uint8_t> & lhs, uint32_t lhs_width, uint32_t lhs_height,
    float lhs_resolution, const std::vector<uint8_t> & rhs, uint32_t rhs_width,
    uint32_t rhs_height, float rhs_resolution)
  {
    return lhs_width == rhs_width && lhs_height == rhs_height &&
           lhs.size() == rhs.size() && std::abs(lhs_resolution - rhs_resolution) <= 1e-6F;
  }

  static std::size_t changedCellCount(
    const std::vector<uint8_t> & lhs, const std::vector<uint8_t> & rhs)
  {
    if (lhs.size() != rhs.size()) {
      return static_cast<std::size_t>(-1);
    }
    std::size_t changed = 0U;
    for (std::size_t index = 0U; index < lhs.size(); ++index) {
      const int difference = std::abs(
        static_cast<int>(lhs[index]) - static_cast<int>(rhs[index]));
      if (difference >= 16 || ((lhs[index] == 255U) != (rhs[index] == 255U))) {
        ++changed;
      }
    }
    return changed;
  }

  void updatePrevious(
    const std::vector<uint8_t> & data, uint32_t width, uint32_t height,
    float resolution)
  {
    previous_ = data;
    previous_width_ = width;
    previous_height_ = height;
    previous_resolution_ = resolution;
    previous_valid_ = !data.empty();
  }

  std::vector<uint8_t> baseline_;
  std::vector<uint8_t> previous_;
  uint32_t baseline_width_{0U};
  uint32_t baseline_height_{0U};
  uint32_t previous_width_{0U};
  uint32_t previous_height_{0U};
  float baseline_resolution_{0.0F};
  float previous_resolution_{0.0F};
  std::size_t consecutive_stable_changes_{0U};
  bool baseline_valid_{false};
  bool previous_valid_{false};
};

}  // namespace openflex_nav_bt_plugins
