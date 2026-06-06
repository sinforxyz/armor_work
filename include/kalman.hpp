#pragma once

#include <vector>
#include <cmath>
#include <string>
#include <opencv2/opencv.hpp>

class KalmanFilter{
private:
cv::Mat x;//状态向量
cv::Mat F;//状态转移矩阵
cv::Mat P;//状态协方差矩阵
cv::Mat Q;//过程噪声矩阵
cv::Mat H;//观测矩阵
cv::Mat R;////测量噪声矩阵
public:
KalmanFilter(float t,float q,float r){
    F=(cv::Mat_<float>(4,4)<<
    1,0,t,0,
    0,1,0,t,
    0,0,1,0,
    0,0,0,1);
    x=cv::Mat::zeros(4,1,CV_32F);
    P=cv::Mat::eye(4,4,CV_32F);
    Q=cv::Mat::eye(4,4,CV_32F)*q;
    R=cv::Mat::eye(2,2,CV_32F)*r;
    H=(cv::Mat_<float>(2,4)<<
        1,0,0,0,
        0,1,0,0);
};
void predict(){
    x=F*x;
    P=F*P*F.t()+Q;
};
void update(const cv::Mat& z){
    cv::Mat y=z-H*x;
    cv::Mat S=H*P*H.t()+R;
    cv::Mat K=P*H.t()*S.inv();
    x=x+K*y;
    cv::Mat I=cv::Mat::eye(4,4,CV_32F);
    P=(I-K*H)*P;
};
cv::Point2f getposition(){
    return cv::Point2f(
        x.at<float>(0,0),
        x.at<float>(1,0)
    );
};
};