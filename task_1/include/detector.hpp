#ifndef DETECTOR_HPP
#define DETECTOR_HPP

#include <vector>
#include <opencv2/opencv.hpp>
#include "armor.hpp"

namespace task
{
class Detector
{
public:
  std::vector<Armor> detect(const cv::Mat & bgr_img);
  int select(const std::vector<Armor> & armors);

private:
  //  保存上一次目标的位置，只用于匹配，不补画丢失的目标
  bool has_target = false;
  cv::Point2f last_center;
  double last_width = 1;
  Color last_color = purple;
  int lost_count = 0;

  bool check_geometry(const Lightbar & lightbar);
  bool check_geometry(const Armor & armor);
  Color get_color(const cv::Mat & bgr_img, const std::vector<cv::Point> & contour);
  cv::Mat get_pattern(const cv::Mat & bgr_img, const Armor & armor);
};
}  // namespace task

#endif
