#include <algorithm>
#include <cmath>
#include <list>
#include "../include/detector.hpp"

namespace task
{

    std::vector<Armor> Detector::detect(const cv::Mat & bgr_img){
        // 彩色图转灰度图
    cv::Mat gray_img;
    cv::cvtColor(bgr_img, gray_img, cv::COLOR_BGR2GRAY);

    // 进行二值化
    cv::Mat binary_img;
    cv::threshold(gray_img, binary_img, 170, 255, cv::THRESH_BINARY);

    // 蓝色灯条转灰度后可能偏暗，补充提取亮度足够的红蓝区域
    std::vector<cv::Mat> channels;
    cv::split(bgr_img, channels);
    cv::Mat color_diff, color_mask, bright_mask, max_channel;
    cv::absdiff(channels[0], channels[2], color_diff);
    cv::threshold(color_diff, color_mask, 40, 255, cv::THRESH_BINARY);
    cv::max(channels[0], channels[2], max_channel);
    cv::threshold(max_channel, bright_mask, 170, 255, cv::THRESH_BINARY);
    binary_img |= color_mask & bright_mask;

    // 获取轮廓点
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(binary_img, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);

    // 获取灯条
    std::size_t lightbar_id = 0;
    std::list<task::Lightbar> lightbars;
    for (const auto &contour : contours)
    {
      // 被画面边缘截断的轮廓无法提供完整灯条端点
      auto bounds = cv::boundingRect(contour);
      if(bounds.x <= 0 || bounds.y <= 0 || bounds.br().x >= bgr_img.cols || bounds.br().y >= bgr_img.rows)continue;
      auto rotated_rect = cv::minAreaRect(contour);
      auto lightbar = Lightbar(rotated_rect, lightbar_id);

      if (!check_geometry(lightbar))
        continue;

      lightbar.color = get_color(bgr_img, contour);
      if(lightbar.color == Color::purple)continue;
      lightbars.emplace_back(lightbar);
      lightbar_id += 1;
    }

    // 将灯条从左到右排序
    lightbars.sort([](const Lightbar &a, const Lightbar &b)
                   { return a.center.x < b.center.x; });

    // 获取装甲板
    std::vector<task::Armor> armors;

    for (auto left = lightbars.begin(); left != lightbars.end(); left++)
    {
      for (auto right = std::next(left); right != lightbars.end(); right++)
      {
        if (left->color != right->color)continue;
        // 透视和运动模糊会让两根灯条看起来不完全平行
        if (std::abs(left->angle - right->angle) > 0.45)continue;

        auto armor = Armor(*left, *right);
        if (!check_geometry(armor))
          continue;

        armor.pattern = get_pattern(bgr_img, armor);
        if(armor.pattern.empty())continue;

        // 优先选择面积大、形状合理的候选，不再直接取最左边的一对灯条
        double area = cv::norm(right->center - left->center) * (left->length + right->length) / 2;
        armor.confidence = area / (armor.side_ratio * (1 + std::abs(armor.ratio - 2.4)))
            * std::exp(-3 * armor.rectangular_error);

        armors.emplace_back(armor);
      }
    }

    return armors;

    }
    bool Detector::check_geometry(const Lightbar & lightbar){
        auto angle_ok = (lightbar.angle_error * 57.3) < 45; // degree
        auto ratio_ok = lightbar.ratio > 1.5 && lightbar.ratio < 20;
        auto length_ok = lightbar.length > 8;
        return angle_ok && ratio_ok && length_ok;
    }
    bool Detector::check_geometry(const Armor & armor){
        auto ratio_ok = armor.ratio > 1 && armor.ratio < 4.5;
        auto side_ratio_ok = armor.side_ratio < 1.5;
        auto rectangular_error_ok = (armor.rectangular_error * 57.3) < 25;
        return ratio_ok && side_ratio_ok && rectangular_error_ok;
    }
    Color Detector::get_color(const cv::Mat & bgr_img, const std::vector<cv::Point> & contour)
    {
        // 灯条中心可能过曝成白色，检查轮廓及周围的红蓝边缘
        cv::Rect bounds = cv::boundingRect(contour);
        int padding = std::max(2, std::min(bounds.width, bounds.height) / 4);
        bounds.x -= padding;
        bounds.y -= padding;
        bounds.width += padding * 2;
        bounds.height += padding * 2;
        bounds &= cv::Rect(0, 0, bgr_img.cols, bgr_img.rows);
        cv::Mat mask(bounds.size(), CV_8U, cv::Scalar(0));
        std::vector<cv::Point> local_contour;
        for(const auto & point : contour)local_contour.push_back(point - bounds.tl());
        cv::drawContours(mask, std::vector<std::vector<cv::Point>>{local_contour}, 0,
            cv::Scalar(255), cv::FILLED);
        cv::dilate(mask, mask, cv::getStructuringElement(cv::MORPH_RECT,
            cv::Size(padding * 2 + 1, padding * 2 + 1)));

        int red_count = 0, blue_count = 0;
        for(int y = 0; y < bounds.height; y++)
        {
            for(int x = 0; x < bounds.width; x++)
            {
                if(!mask.at<uchar>(y, x))continue;
                auto pixel = bgr_img.at<cv::Vec3b>(bounds.y + y, bounds.x + x);
                int b = pixel[0], g = pixel[1], r = pixel[2];
                if(r > 150 && r - b > 35 && r - g > 20)red_count++;
                if(b > 150 && b - r > 35 && b - g > 15)blue_count++;
            }
        }
        int min_pixels = std::max(5, static_cast<int>(contour.size() * 0.02));
        if(std::max(red_count, blue_count) < min_pixels)return Color::purple;
        if(std::max(red_count, blue_count) < 1.5 * std::min(red_count, blue_count))return Color::purple;
        return blue_count > red_count ? Color::blue : Color::red;
    }

    int Detector::select(const std::vector<Armor> & armors)
    {
        int selected = -1;
        double best_score = -1;
        for(std::size_t i = 0; i < armors.size(); i++)
        {
            const auto & armor = armors[i];
            double width = cv::norm(armor.right.center - armor.left.center);
            double score = armor.confidence;
            if(has_target)
            {
                double movement = cv::norm(armor.center - last_center) / last_width;
                double scale = width / last_width;
                if(armor.color != last_color || movement > 0.7 || scale < 0.5 || scale > 2)continue;
                score /= (1 + 4 * movement + 2 * std::abs(std::log(scale)));
            }
            if(score > best_score)
            {
                best_score = score;
                selected = static_cast<int>(i);
            }
        }
        if(selected >= 0)
        {
            const auto & armor = armors[selected];
            last_center = armor.center;
            last_width = cv::norm(armor.right.center - armor.left.center);
            last_color = armor.color;
            has_target = true;
            lost_count = 0;
        }
        else if(++lost_count >= 5)
        {
            // 连续丢失后允许重新选择，丢失期间不显示旧框和旧位姿
            has_target = false;
        }
        return selected;
    }
    cv::Mat Detector::get_pattern(const cv::Mat & bgr_img, const Armor & armor){
        // 延长灯条获得装甲板角点
        // 1.125 = 0.5 * armor_height / lightbar_length = 0.5 * 126mm / 56mm
        auto tl = armor.left.center - armor.left.top2bottom * 1.125;
        auto bl = armor.left.center + armor.left.top2bottom * 1.125;
        auto tr = armor.right.center - armor.right.top2bottom * 1.125;
        auto br = armor.right.center + armor.right.top2bottom * 1.125;

        std::vector<cv::Point2f> corners = {tl, bl, tr, br};
        cv::Rect roi = cv::boundingRect(corners) & cv::Rect(0, 0, bgr_img.cols, bgr_img.rows);
        if(roi.empty())return cv::Mat();
        return bgr_img(roi);
    }

}
