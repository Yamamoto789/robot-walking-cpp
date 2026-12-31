
#ifndef RASTERIZER_TEXTURE_H
#define RASTERIZER_TEXTURE_H
#include "global.hpp"
#include <Eigen/Eigen>
#ifdef WALK_WITH_OPENCV
#include <opencv2/opencv.hpp>
class Texture{
private:
    cv::Mat image_data;

public:
    // Load a three-channel image and swap OpenCV BGR order for the shader RGB convention.
    Texture(const std::string& name)
    {
        image_data = cv::imread(name);
        cv::cvtColor(image_data, image_data, cv::COLOR_RGB2BGR);
        width = image_data.cols;
        height = image_data.rows;
    }

    int width, height;

    // The V axis points up in UV space. This lookup requires 0 <= u < 1 and 0 < v <= 1 to
    // stay inside the image.
    Eigen::Vector3f getColor(float u, float v)
    {
        auto u_img = u * width;
        auto v_img = (1 - v) * height;
        auto color = image_data.at<cv::Vec3b>(v_img, u_img);
        return Eigen::Vector3f(color[0], color[1], color[2]);
    }

};
#else
class Texture { public: Texture() = delete; };
#endif
#endif //RASTERIZER_TEXTURE_H
