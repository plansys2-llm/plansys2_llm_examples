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

#include <algorithm>
#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/imgproc.hpp>
#include <nlohmann/json.hpp>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "sensor_msgs/image_encodings.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "tf2/LinearMath/Transform.hpp"
#include "tf2/exceptions.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "yolo_msgs/msg/detection_array.hpp"

#include "cv_bridge/cv_bridge.hpp"

#include "plan_bookstore/book_vision.hpp"

// Publishes two things about the objects that YOLO detects:
//
// - /perception_events (std_msgs/String): one JSON event per color, from time to time. Its
//   location is the one given in `displaced_location`.
// - /perception_books (yolo_msgs/DetectionArray): every book of every image, with its color as
//   class name ("blue_book") and its measured position and size in `bbox3d`. A box with several
//   colors gives several detections in a row, with the same `bbox` and `bbox3d` and the main
//   color first. Images without books give an empty array.
//   `bbox3d.size` is width (x) and height (y), as the camera sees them: NaN if the image cuts the
//   book. The thickness (z) is not measured.

class PerceptionYoloNode : public rclcpp::Node
{
public:
  PerceptionYoloNode()
  : Node("perception_yolo_node")
  {
    publisher_ = create_publisher<std_msgs::msg::String>("/perception_events", 10);

    declare_parameter<double>("color_cooldown", 2.0);
    declare_parameter<double>("min_confidence", 0.4);
    declare_parameter<int>("min_saturation", 60);
    declare_parameter<int>("min_value", 60);
    declare_parameter<double>("min_color_fraction", 0.05);
    declare_parameter<std::string>("displaced_book", "");
    declare_parameter<std::string>("displaced_location", "");
    declare_parameter<std::vector<std::string>>(
      "target_classes", std::vector<std::string>{"book"});

    cooldown_sec_ = get_parameter("color_cooldown").as_double();
    min_confidence_ = get_parameter("min_confidence").as_double();
    min_saturation_ = get_parameter("min_saturation").as_int();
    min_value_ = get_parameter("min_value").as_int();
    min_color_fraction_ = get_parameter("min_color_fraction").as_double();
    displaced_color_ = strip_book_suffix(get_parameter("displaced_book").as_string());
    displaced_location_ = get_parameter("displaced_location").as_string();
    target_classes_ = get_parameter("target_classes").as_string_array();

    // Where the books are published: without a frame, relative to the camera. `camera_frame` is
    // the optical one, and is only needed if the images do not say it.
    target_frame_ = declare_parameter<std::string>("target_frame", "");
    camera_frame_ = declare_parameter<std::string>("camera_frame", "");
    // Images waiting for the rest of their data (YOLO, depth and transforms arrive later).
    kept_images_ = std::max<int64_t>(1, declare_parameter<int>("kept_images", 15));
    // With best effort, a busy computer loses most of the images. Not every driver offers more.
    auto image_qos = rclcpp::SensorDataQoS();
    if (declare_parameter<bool>("reliable_images", false)) {image_qos.reliable();}

    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      declare_parameter<std::string>("image_topic", "/rgbd_camera/image"), image_qos,
      std::bind(&PerceptionYoloNode::on_image, this, std::placeholders::_1));

    detection_sub_ = create_subscription<yolo_msgs::msg::DetectionArray>(
      declare_parameter<std::string>("detections_topic", "/yolo/cam0/detections"), 10,
      std::bind(&PerceptionYoloNode::on_detections, this, std::placeholders::_1));

    depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
      declare_parameter<std::string>("depth_topic", "/rgbd_camera/depth_image"), image_qos,
      [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {keep(depths_, msg);});

    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      declare_parameter<std::string>("camera_info_topic", "/rgbd_camera/camera_info"), image_qos,
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
        intrinsics_ = plan_bookstore::Intrinsics{msg->k[0], msg->k[4], msg->k[2], msg->k[5]};
      });

    books_publisher_ =
      create_publisher<yolo_msgs::msg::DetectionArray>("/perception_books", 10);
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
    books_timer_ = create_wall_timer(
      std::chrono::milliseconds(20), std::bind(&PerceptionYoloNode::publish_books, this));

    std::string classes_csv;
    for (size_t i = 0; i < target_classes_.size(); ++i) {
      classes_csv += (i ? "," : "") + target_classes_[i];
    }
    RCLCPP_INFO(get_logger(),
      "perception_yolo_node ready (target_classes=[%s], cooldown %.1fs, "
      "min_conf %.2f, min_sat %d, min_val %d, min_color_frac %.2f, "
      "displaced %s -> %s)",
      classes_csv.c_str(),
      cooldown_sec_, min_confidence_, min_saturation_, min_value_, min_color_fraction_,
      displaced_color_.empty() ? "none" : displaced_color_.c_str(),
      displaced_location_.empty() ? "none" : displaced_location_.c_str());
  }

private:
  // "blue_book" -> "blue"; anything not ending in "_book" returns empty.
  static std::string strip_book_suffix(const std::string & full)
  {
    const std::string suffix = "_book";
    if (full.size() > suffix.size() &&
      full.compare(full.size() - suffix.size(), suffix.size(), suffix) == 0)
    {
      return full.substr(0, full.size() - suffix.size());
    }
    return {};
  }

  void on_image(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    keep(images_, msg);
    std::lock_guard<std::mutex> lk(image_mutex_);
    last_image_ = msg;
  }

  void on_detections(const yolo_msgs::msg::DetectionArray::SharedPtr msg)
  {
    keep(waiting_, msg);
    publish_events(msg);
  }

  // Stores a message by its stamp and forgets the oldest ones.
  template<typename Messages>
  void keep(Messages & kept, typename Messages::mapped_type msg)
  {
    kept[rclcpp::Time(msg->header.stamp).nanoseconds()] = msg;
    while (kept.size() > static_cast<size_t>(kept_images_)) {kept.erase(kept.begin());}
  }

  // Publishes the books of the images that already have all their data.
  void publish_books()
  {
    if (!intrinsics_) {return;}
    for (auto it = waiting_.begin(); it != waiting_.end(); ) {
      const auto image = images_.find(it->first);
      const auto depth = depths_.find(it->first);
      if (image == images_.end() || depth == depths_.end()) {++it; continue;}

      // The transform is the one of the instant in which the image was taken.
      const std::string camera_frame =
        camera_frame_.empty() ? image->second->header.frame_id : camera_frame_;
      const std::string frame = target_frame_.empty() ? camera_frame : target_frame_;
      tf2::Transform camera = tf2::Transform::getIdentity();
      if (frame != camera_frame) {
        try {
          tf2::fromMsg(tf_buffer_->lookupTransform(
              frame, camera_frame, tf2_ros::fromMsg(it->second->header.stamp)).transform, camera);
        } catch (const tf2::TransformException &) {++it; continue;}
      }

      const auto books = measure_books(*it->second, image->second, depth->second, frame, camera);
      if (books) {books_publisher_->publish(*books);}
      it = waiting_.erase(it);
    }
  }

  std::optional<yolo_msgs::msg::DetectionArray> measure_books(
    const yolo_msgs::msg::DetectionArray & detections,
    const sensor_msgs::msg::Image::ConstSharedPtr & image,
    const sensor_msgs::msg::Image::ConstSharedPtr & depth_image,
    const std::string & frame, const tf2::Transform & camera)
  {
    cv::Mat bgr;
    cv::Mat1f depth;
    try {
      bgr = cv_bridge::toCvShare(image, "bgr8")->image;
      const cv::Mat raw = cv_bridge::toCvShare(depth_image)->image;
      // Cameras give the depth in meters (32FC1) or in millimeters (16UC1), where 0 is no data
      if (depth_image->encoding == sensor_msgs::image_encodings::TYPE_32FC1) {
        depth = raw;
      } else if (depth_image->encoding == sensor_msgs::image_encodings::TYPE_16UC1) {
        raw.convertTo(depth, CV_32F, 0.001);
      }
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "cv_bridge: %s", e.what());
      return std::nullopt;
    }
    if (depth.size() != bgr.size()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "The depth image (%s) is not aligned with the color one: books cannot be measured",
        depth_image->encoding.c_str());
      return std::nullopt;
    }

    yolo_msgs::msg::DetectionArray books;
    books.header = detections.header;
    for (const auto & det : detections.detections) {
      if (std::find(target_classes_.begin(), target_classes_.end(), det.class_name) ==
        target_classes_.end())
      {
        continue;
      }
      const auto & center = det.bbox.center.position;
      const auto & size = det.bbox.size;
      const auto measured = plan_bookstore::measure_book(
        {center.x - size.x / 2, center.y - size.y / 2,
          center.x + size.x / 2, center.y + size.y / 2},
        bgr, depth, *intrinsics_, color_rule());
      if (!measured) {continue;}

      auto book = det;
      const auto & seen = measured->position;
      const tf2::Vector3 position = camera * tf2::Vector3(seen.x, seen.y, seen.z);
      book.bbox3d.frame_id = frame;
      book.bbox3d.center.position.x = position.x();
      book.bbox3d.center.position.y = position.y();
      book.bbox3d.center.position.z = position.z();
      book.bbox3d.center.orientation = tf2::toMsg(camera.getRotation());
      book.bbox3d.size.x = measured->width;
      book.bbox3d.size.y = measured->height;
      for (const auto & color : measured->colors) {
        book.class_name = color + "_" + det.class_name;
        books.detections.push_back(book);
      }
    }
    return books;
  }

  plan_bookstore::ColorRule color_rule() const
  {
    return {min_saturation_, min_value_, min_color_fraction_};
  }

  void publish_events(const yolo_msgs::msg::DetectionArray::SharedPtr msg)
  {
    sensor_msgs::msg::Image::SharedPtr image;
    {
      std::lock_guard<std::mutex> lk(image_mutex_);
      image = last_image_;
    }
    if (!image) {return;}

    cv::Mat bgr;
    try {
      bgr = cv_bridge::toCvCopy(image, "bgr8")->image;
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_WARN(get_logger(), "cv_bridge: %s", e.what());
      return;
    }

    auto now = this->now();
    for (const auto & det : msg->detections) {
      if (det.score < min_confidence_) {continue;}
      if (std::find(target_classes_.begin(), target_classes_.end(), det.class_name) ==
        target_classes_.end())
      {
        continue;
      }

      std::string color = classify_color(bgr, det.bbox);
      if (color.empty()) {continue;}

      const std::string key = det.class_name + ":" + color;
      auto it = last_emit_.find(key);
      if (it != last_emit_.end() && (now - it->second).seconds() < cooldown_sec_) {
        continue;
      }
      last_emit_[key] = now;

      const bool location_known =
        !color.empty() && color == displaced_color_ && !displaced_location_.empty();

      nlohmann::ordered_json event = {
        {"observation", "object_detected"},
        {"object", det.class_name},
        {"color",
          color.empty() ? nlohmann::ordered_json(nullptr) : nlohmann::ordered_json(color)},
        {"location",
          location_known ? nlohmann::ordered_json(displaced_location_) :
                           nlohmann::ordered_json(nullptr)},
        {"confidence", det.score},
        {"detail",
          (color.empty() ? det.class_name : color + " " + det.class_name) +
          " detected by camera"},
      };

      std_msgs::msg::String out;
      out.data = event.dump();
      publisher_->publish(out);

      RCLCPP_INFO(get_logger(), "[YOLO] %s%s%s (conf %.2f)",
        color.c_str(), color.empty() ? "" : " ",
        det.class_name.c_str(), det.score);
    }
  }

  // Returns the dominant color name in the bbox crop, or "" when no color
  // bucket reaches min_color_fraction_ of the crop area.
  std::string classify_color(
    const cv::Mat & bgr, const yolo_msgs::msg::BoundingBox2D & bbox) const
  {
    int cx = static_cast<int>(bbox.center.position.x);
    int cy = static_cast<int>(bbox.center.position.y);
    int w = static_cast<int>(bbox.size.x);
    int h = static_cast<int>(bbox.size.y);
    int x = std::max(0, cx - w / 2);
    int y = std::max(0, cy - h / 2);
    w = std::min(w, bgr.cols - x);
    h = std::min(h, bgr.rows - y);
    if (w <= 0 || h <= 0) {return {};}

    const auto colors = plan_bookstore::find_colors(bgr(cv::Rect(x, y, w, h)), color_rule());
    return colors.empty() ? std::string() : colors.front().name;
  }

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<yolo_msgs::msg::DetectionArray>::SharedPtr detection_sub_;

  // Books with their measured position. The maps are ordered by the stamp of the image.
  rclcpp::Publisher<yolo_msgs::msg::DetectionArray>::SharedPtr books_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::TimerBase::SharedPtr books_timer_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::map<int64_t, sensor_msgs::msg::Image::ConstSharedPtr> images_;
  std::map<int64_t, sensor_msgs::msg::Image::ConstSharedPtr> depths_;
  std::map<int64_t, yolo_msgs::msg::DetectionArray::ConstSharedPtr> waiting_;
  std::optional<plan_bookstore::Intrinsics> intrinsics_;
  std::string target_frame_;
  std::string camera_frame_;
  int64_t kept_images_;

  std::mutex image_mutex_;
  sensor_msgs::msg::Image::SharedPtr last_image_;

  std::map<std::string, rclcpp::Time> last_emit_;

  double cooldown_sec_;
  double min_confidence_;
  int min_saturation_;
  int min_value_;
  double min_color_fraction_;

  std::string displaced_color_;
  std::string displaced_location_;
  std::vector<std::string> target_classes_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PerceptionYoloNode>());
  rclcpp::shutdown();
  return 0;
}
