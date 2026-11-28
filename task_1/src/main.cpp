#include <iostream>

#include "../include/detector.hpp"
#include "../include/solver.hpp"
#include "../include/img_tools.hpp"
#include "fmt/format.h"

#ifndef TASK_VISION_DIR
#define TASK_VISION_DIR "vision"
#endif

int main(int argc, char ** argv)
{
    //  默认读取视频，--image读取图片；其余参数用于检查运行结果
    cv::CommandLineParser parser(argc, argv,
        "{help h |false|显示帮助}"
        "{image  |false|使用图片}"
        "{input  |     |指定图片或视频路径}"
        "{frames |0    |最多处理帧数，0表示处理到视频结束}"
        "{headless|false|不弹出窗口}"
        "{output |     |保存最后一帧处理结果}");
    if(parser.get<bool>("help"))
    {
        parser.printMessage();
        return 0;
    }
    bool use_image = parser.get<bool>("image");
    bool headless = parser.get<bool>("headless");
    int max_frames = parser.get<int>("frames");
    std::string input = parser.get<std::string>("input");
    std::string output = parser.get<std::string>("output");
    if(!parser.check() || max_frames < 0)
    {
        parser.printErrors();
        std::cerr << "[Main] Check input arguments!" << std::endl;
        return 1;
    }
    if(input.empty())
    {
        input = std::string(TASK_VISION_DIR) + (use_image ? "/picture.jpg" : "/video.avi");
    }

    try
    {
        cv::Mat img, last_img;
        cv::VideoCapture cap;
        if(use_image)
        {
            img = cv::imread(input);
            if(img.empty())
            {
                std::cerr << "[Main] Cannot open image: " << input << std::endl;
                return 1;
            }
        }
        else if(!cap.open(input))
        {
            std::cerr << "[Main] Cannot open video: " << input << std::endl;
            return 1;
        }

        task::Detector detector;
        task::Solver solver;
        int frame_count = 0, solved_count = 0;
        while(true)
        {
            if(!use_image)
            {
                if(!cap.read(img) || img.empty())break;
            }
            frame_count++;
            auto armors = detector.detect(img);
            int selected = detector.select(armors);
            if(selected >= 0)
            {
                const auto & armor = armors[selected];
                tool::draw_armor(img, armor.points);

                //  PnP解算，再将旋转向量转换为欧拉角
                if(solver.solve(task::object_points, armor.points) && solver.vec2euler())
                {
                    auto dofs = solver.get6dof();
                    auto position_text = fmt::format("Position(m): x{: .3f} y{: .3f} z{: .3f}",
                        dofs.position[0], dofs.position[1], dofs.position[2]);
                    auto euler_text = fmt::format("Euler(deg): yaw{: .2f} pitch{: .2f} roll{: .2f}",
                        dofs.euler[0], dofs.euler[1], dofs.euler[2]);
                    tool::draw_text(img, position_text, cv::Point(10, 40));
                    tool::draw_text(img, euler_text, cv::Point(10, 80));
                    if(solved_count == 0)
                    {
                        std::cout << position_text << '\n' << euler_text << std::endl;
                    }
                    solved_count++;
                }
                else
                {
                    tool::draw_text(img, "Pose solve failed", cv::Point(10, 40));
                }
            }
            else
            {
                tool::draw_text(img, "No armor detected", cv::Point(10, 40));
            }

            if(!output.empty())last_img = img.clone();

            //  无论是否检测到装甲板，都显示画面并处理退出按键
            if(!headless)
            {
                cv::Mat preview;
                cv::resize(img, preview, cv::Size(), 0.5, 0.5);
                cv::imshow("Result", preview);
                int key = cv::waitKey(use_image ? 0 : 15);
                if(key == 'q' || key == 27 || cv::getWindowProperty("Result", cv::WND_PROP_VISIBLE) < 1)
                {
                    break;
                }
            }
            if(use_image || (max_frames > 0 && frame_count >= max_frames))break;
        }
        if(frame_count == 0)
        {
            std::cerr << "[Main] No readable video frame!" << std::endl;
            return 1;
        }
        if(!output.empty() && !cv::imwrite(output, last_img))
        {
            std::cerr << "[Main] Cannot save result!" << std::endl;
            return 1;
        }
        cv::destroyAllWindows();
        std::cout << fmt::format("Frames: {}, pose solved: {}\n", frame_count, solved_count);
    }
    catch(const cv::Exception & error)
    {
        std::cerr << "[Main] " << error.what() << std::endl;
        return 1;
    }
    return 0;
}
