#pragma once

#include <opencv2/opencv.hpp>
#include <tf.hpp>

struct config{
    int color;
    double threshold;
    cv::Mat K;
    cv::Mat D;
    trans camera_to_gimbal;
    double dt;
    double r;
    double q;
};