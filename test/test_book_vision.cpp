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

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "plan_bookstore/book_vision.hpp"

using plan_bookstore::Box;
using plan_bookstore::find_colors;
using plan_bookstore::measure_book;

namespace
{
const cv::Scalar GREY(128, 128, 128);
const cv::Scalar RED(0, 0, 200);
const cv::Scalar GREEN(0, 200, 0);
const cv::Scalar BLUE(200, 0, 0);
const cv::Scalar YELLOW(0, 200, 200);
const plan_bookstore::Intrinsics K{500, 500, 320, 240};

// A grey shelf at 1.1 m, where books are drawn.
struct Scene
{
  cv::Mat bgr{480, 640, CV_8UC3, GREY};
  cv::Mat1f depth = cv::Mat1f(480, 640, 1.1f);

  Box add(const cv::Scalar & color, int x, float distance = 1.0f, int width = 60)
  {
    const cv::Rect book(x, 200, width, 80);
    bgr(book) = color;
    depth(book) = distance;
    return {static_cast<double>(x), 200, static_cast<double>(x + width), 280};
  }

  auto measure(const Box & box) const {return measure_book(box, bgr, depth, K, {});}
};
}  // namespace

TEST(FindColors, EveryColor)
{
  const std::vector<std::pair<std::string, cv::Scalar>> colors{
    {"red", RED}, {"green", GREEN}, {"blue", BLUE}, {"yellow", YELLOW}, {"red", {60, 0, 200}}};
  for (const auto & [name, bgr] : colors) {
    const auto found = find_colors(cv::Mat(50, 50, CV_8UC3, bgr), {});
    ASSERT_EQ(found.size(), 1u) << name;
    EXPECT_EQ(found[0].name, name);
    EXPECT_EQ(found[0].pixels, 2500);
  }
}

TEST(FindColors, GreyAndEmptyHaveNone)
{
  EXPECT_TRUE(find_colors(cv::Mat(50, 50, CV_8UC3, GREY), {}).empty());
  EXPECT_TRUE(find_colors(cv::Mat(), {}).empty());
}

TEST(FindColors, AFewPixelsAreNotAColor)
{
  cv::Mat image(100, 100, CV_8UC3, GREY);
  image(cv::Rect(0, 0, 49, 10)) = RED;
  EXPECT_TRUE(find_colors(image, {}).empty());
  image(cv::Rect(0, 0, 50, 10)) = RED;
  EXPECT_EQ(find_colors(image, {}).size(), 1u);
}

TEST(MeasureBook, PositionAndSize)
{
  Scene scene;
  const auto book = scene.measure(scene.add(RED, 390));
  ASSERT_TRUE(book);
  EXPECT_EQ(book->colors, std::vector<std::string>{"red"});
  EXPECT_NEAR(book->position.x, 0.2, 1e-6);
  EXPECT_NEAR(book->position.y, 0.0, 1e-6);
  EXPECT_NEAR(book->position.z, 1.0, 1e-6);
  EXPECT_NEAR(book->width, 0.12, 1e-6);
  EXPECT_NEAR(book->height, 0.16, 1e-6);
}

TEST(MeasureBook, TheDepthIsTheOneOfTheBookNotOfTheBackground)
{
  Scene scene;
  scene.add(RED, 300, 1.0f, 20);
  scene.depth(cv::Rect(300, 200, 20, 10)) = std::numeric_limits<float>::infinity();
  const auto book = scene.measure({290, 190, 340, 290});
  ASSERT_TRUE(book);
  EXPECT_NEAR(book->position.z, 1.0, 1e-6);
}

TEST(MeasureBook, TheSizeOfACutBookIsNotKnown)
{
  Scene scene;
  const auto book = scene.measure(scene.add(RED, 0));
  ASSERT_TRUE(book);
  EXPECT_TRUE(std::isnan(book->width) && std::isnan(book->height));
  EXPECT_NEAR(book->position.z, 1.0, 1e-6);
}

TEST(MeasureBook, TwoBooksInOneBoxGiveBothColors)
{
  Scene scene;
  scene.add(RED, 300);
  scene.add(BLUE, 360, 1.0f, 80);
  const auto book = scene.measure({300, 200, 440, 280});
  ASSERT_TRUE(book);
  EXPECT_EQ(book->colors, (std::vector<std::string>{"blue", "red"}));
  EXPECT_NEAR(book->width, 0.28, 1e-6);
}

TEST(MeasureBook, NothingToMeasure)
{
  Scene scene;
  const auto box = scene.add(RED, 300);
  EXPECT_FALSE(scene.measure({700, 500, 800, 600}));    // out of the image
  EXPECT_FALSE(scene.measure({100, 100, 160, 180}));    // grey
  scene.depth = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(scene.measure(box));
  scene.depth = 0.0f;                                   // no data in 16UC1
  EXPECT_FALSE(scene.measure(box));
}
