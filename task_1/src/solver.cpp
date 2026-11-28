#include "../include/solver.hpp"
#include <cmath>

namespace task
{
    bool Solver::solve(const std::vector<cv::Point3f> & obj_points, const std::vector<cv::Point2f> & armor_points)
    {
        //  四个三维点与画面中的四个点必须一一对应
        if(obj_points.size() != 4 || armor_points.size() != 4)
        {
            std::cerr << "[Solver] Points error!" << std::endl;
            return 0;
        }
        if(!cv::solvePnP(obj_points, armor_points, camera_matrix, distort_coeffs, r_vec, t_vec))
        {
            return 0;
        }
        if(!cv::checkRange(t_vec) || !cv::checkRange(r_vec) || t_vec.at<double>(2, 0) <= 0)
        {
            return 0;
        }

        double x, y, z;
        x = t_vec.at<double>(0, 0);
        y = t_vec.at<double>(1, 0);
        z = t_vec.at<double>(2, 0);
        six_dofs.position = cv::Vec3d(x, y, z);
        return 1;
    }

    bool Solver::vec2mat(const cv::Mat & rvec)
    {
        //  旋转向量转换为旋转矩阵
        if(rvec.empty())
        {
            std::cerr << "[Solver] R'Vector error!" << std::endl;
            return 0;
        }
        cv::Rodrigues(rvec, r_mat);
        return cv::checkRange(r_mat);
    }

    bool Solver::mat2euler(const cv::Mat & Rmat)
    {
        if(Rmat.empty() || Rmat.rows != 3 || Rmat.cols != 3 || !cv::checkRange(Rmat))
        {
            std::cerr << "[Solver] R'Mat error!" << std::endl;
            return 0;
        }
        cv::Mat rmat;
        Rmat.convertTo(rmat, CV_64F);

        //  坐标轴：x向右、y向下、z向前；R = Rz(yaw) * Ry(pitch) * Rx(roll)
        double roll, pitch, yaw;
        double sy = std::hypot(rmat.at<double>(0, 0), rmat.at<double>(1, 0));
        pitch = std::atan2(-rmat.at<double>(2, 0), sy);
        if(sy > 1e-6)
        {
            yaw = std::atan2(rmat.at<double>(1, 0), rmat.at<double>(0, 0));
            roll = std::atan2(rmat.at<double>(2, 1), rmat.at<double>(2, 2));
        }
        else
        {
            //  奇异位置固定yaw为0，此时roll与yaw不能独立确定
            yaw = 0;
            roll = std::atan2(-rmat.at<double>(1, 2), rmat.at<double>(1, 1));
        }
        six_dofs.euler = cv::Vec3d(yaw * RAD2DEG, pitch * RAD2DEG, roll * RAD2DEG);
        return 1;
    }

    bool Solver::vec2euler()
    {
        return vec2mat(r_vec) && mat2euler(r_mat);
    }
}
