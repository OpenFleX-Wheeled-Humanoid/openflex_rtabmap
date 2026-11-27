#pragma once

#include <algorithm>
#include <cstddef>
#include <vector>

namespace openflex_nav_core
{
// Snapshot index for a single controller cycle. Only an entirely known-free
// bounding rectangle may skip the existing exact collision checks.
class LethalGridIndex
{
public:
  void rebuild(const unsigned char * cells, size_t width, size_t height)
  {
    width_ = width;
    height_ = height;
    prefix_.assign((width + 1) * (height + 1), 0);
    row_offsets_.assign(height + 1, 0);
    lethal_columns_.clear();
    for (size_t y = 0; y < height; ++y) {
      size_t row = 0;
      for (size_t x = 0; x < width; ++x) {
        const bool lethal = cells[y * width + x] >= 254;
        row += lethal;
        prefix_[(y + 1) * (width + 1) + x + 1] =
          prefix_[y * (width + 1) + x + 1] + row;
        if (lethal) {
          lethal_columns_.push_back(static_cast<unsigned int>(x));
        }
      }
      row_offsets_[y + 1] = lethal_columns_.size();
    }
  }

  bool possiblyBlocked(size_t left, size_t bottom, size_t right, size_t top) const
  {
    if (left > right || bottom > top || right >= width_ || top >= height_) {
      return true;
    }
    const size_t stride = width_ + 1;
    return prefix_[(top + 1) * stride + right + 1] + prefix_[bottom * stride + left] >
           prefix_[bottom * stride + right + 1] + prefix_[(top + 1) * stride + left];
  }

  // Visit only the lethal (>= 254) cells inside [left, right] x [bottom, top]
  // and return true as soon as `hit(cx, cy)` does. Equivalent to scanning
  // every cell of the rectangle and testing `hit` on its lethal cells, but
  // costs O(rows + lethal cells) instead of O(area).
  template<typename Hit>
  bool anyLethal(
    size_t left, size_t bottom, size_t right, size_t top, Hit && hit,
    size_t * visited = nullptr) const
  {
    if (left > right || bottom > top || right >= width_ || top >= height_) {
      return true;
    }
    for (size_t y = bottom; y <= top; ++y) {
      const auto row_begin = lethal_columns_.begin() + static_cast<std::ptrdiff_t>(row_offsets_[y]);
      const auto row_end = lethal_columns_.begin() + static_cast<std::ptrdiff_t>(row_offsets_[y + 1]);
      if (row_begin == row_end) {
        continue;
      }
      for (auto it = std::lower_bound(row_begin, row_end, static_cast<unsigned int>(left));
        it != row_end && *it <= right; ++it)
      {
        if (visited) {
          ++(*visited);
        }
        if (hit(static_cast<unsigned int>(*it), static_cast<unsigned int>(y))) {
          return true;
        }
      }
    }
    return false;
  }

private:
  size_t width_{0}, height_{0};
  std::vector<size_t> prefix_;
  std::vector<size_t> row_offsets_;
  std::vector<unsigned int> lethal_columns_;
};
}  // namespace openflex_nav_core
