// Copyright 2026 Álvaro Valencia
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef PLAN_BOOKSTORE__BOOK_VISION_HPP_
#define PLAN_BOOKSTORE__BOOK_VISION_HPP_

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/imgproc.hpp>

namespace plan_bookstore
{

// OpenCV HSV: H ∈ [0, 179]. Red wraps so it has two ranges.
struct HueRange { const char * name; int h_lo; int h_hi; };
inline constexpr HueRange HUE_RANGES[] = {
  {"red",     0,  10},
  {"red",   165, 179},
  {"yellow", 20,  35},
  {"green",  40,  85},
  {"blue",  100, 130},
};

// A book closer than this to the border of the image (px) may be cut.
inline constexpr double IMAGE_BORDER = 3.0;

struct ColorRule
{
  int min_saturation{60};
  int min_value{60};
  double min_fraction{0.05};  // of the crop; less than this is not a color
};

struct ColorFound
{
  std::string name;
  int pixels;
  cv::Mat mask;
};

struct Intrinsics { double fx; double fy; double cx; double cy; };

// Box of a detection in the image, in pixels.
struct Box { double x0; double y0; double x1; double y1; };

struct MeasuredBook
{
  std::vector<std::string> colors;  // the main one first
  cv::Point3d position;             // m, in the optical frame of the camera
  double width;                     // m, NaN if the image cuts the book
  double height;
};

// Colors of a BGR crop, the one with most pixels first.
inline std::vector<ColorFound> find_colors(const cv::Mat & bgr, const ColorRule & rule)
{
  if (bgr.empty()) {return {};}
  cv::Mat hsv;
  cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);

  std::map<std::string, cv::Mat> masks;
  for (const auto & range : HUE_RANGES) {
    cv::Mat mask;
    cv::inRange(
      hsv,
      cv::Scalar(range.h_lo, rule.min_saturation, rule.min_value),
      cv::Scalar(range.h_hi, 255, 255),
      mask);
    cv::Mat & all = masks[range.name];
    if (all.empty()) {all = mask;} else {all |= mask;}
  }

  const int min_pixels = std::max(1, static_cast<int>(hsv.total() * rule.min_fraction));
  std::vector<ColorFound> found;
  for (const auto & [name, mask] : masks) {
    const int pixels = cv::countNonZero(mask);
    if (pixels >= min_pixels) {found.push_back({name, pixels, mask});}
  }
  std::stable_sort(found.begin(), found.end(),
    [](const ColorFound & a, const ColorFound & b) {return a.pixels > b.pixels;});
  return found;
}

// Colors, position and size of the book in a box. `depth` is in meters and has the same size
// as `bgr`. Returns nothing if the box has no color or no depth.
inline std::optional<MeasuredBook> measure_book(
  const Box & box, const cv::Mat & bgr, const cv::Mat1f & depth,
  const Intrinsics & k, const ColorRule & rule)
{
  const int x0 = std::max(0, static_cast<int>(box.x0));
  const int y0 = std::max(0, static_cast<int>(box.y0));
  const int x1 = std::min(bgr.cols, static_cast<int>(box.x1));
  const int y1 = std::min(bgr.rows, static_cast<int>(box.y1));
  if (x1 <= x0 || y1 <= y0) {return std::nullopt;}
  const cv::Rect crop(x0, y0, x1 - x0, y1 - y0);

  const auto colors = find_colors(bgr(crop), rule);
  if (colors.empty()) {return std::nullopt;}

  // Only the pixels of the main color: the box also has some background.
  const cv::Mat1f crop_depth = depth(crop);
  const cv::Mat1b mask = colors.front().mask;
  std::vector<float> distances;
  for (int row = 0; row < crop.height; ++row) {
    for (int col = 0; col < crop.width; ++col) {
      const float distance = crop_depth(row, col);
      if (mask(row, col) && std::isfinite(distance) && distance > 0.0f) {
        distances.push_back(distance);
      }
    }
  }
  if (distances.empty()) {return std::nullopt;}
  const auto middle = distances.begin() + distances.size() / 2;
  std::nth_element(distances.begin(), middle, distances.end());
  const double z = *middle;

  MeasuredBook book;
  for (const auto & color : colors) {
    book.colors.push_back(color.name);
  }
  book.position = {
    ((box.x0 + box.x1) / 2 - k.cx) * z / k.fx, ((box.y0 + box.y1) / 2 - k.cy) * z / k.fy, z};
  const bool cut = std::min(
    {box.x0, box.y0, bgr.cols - box.x1, bgr.rows - box.y1}) < IMAGE_BORDER;
  const double unknown = std::numeric_limits<double>::quiet_NaN();
  book.width = cut ? unknown : (box.x1 - box.x0) * z / k.fx;
  book.height = cut ? unknown : (box.y1 - box.y0) * z / k.fy;
  return book;
}

}  // namespace plan_bookstore

#endif  // PLAN_BOOKSTORE__BOOK_VISION_HPP_
