#include <vector>
#include <string>
#include <opencv2/opencv.hpp>
#include <cmath>
#include "detection.hpp"

namespace pnp{

double getDistance(float width, float height,
                   float x0, float y0, float x1, float y1, 
                   float x2, float y2, float x3, float y3,
                   cv::Mat& R, cv::Mat& t) {  
    cv::Mat K = (cv::Mat_<double>(3, 3) << 1567.7907457705167, 0.0, 662.3933648922284, 0.0, 1564.9113082257936, 536.8662848443158, 0.0, 0.0, 1.0);
    cv::Mat D = (cv::Mat_<double>(1, 5) << -0.0682737005569565, 0.1983544402464456, 0.0016855914452479342, 0.0024125119646311016, 0.0);
    
    std::vector<cv::Point3f> obj = {
        {-width/2, -height/2, 0},
        {-width/2,  height/2, 0},
        { width/2,  height/2, 0},
        { width/2, -height/2, 0}
    };
    
    std::vector<cv::Point2f> img = {
        {x0, y0}, {x1, y1}, {x2, y2}, {x3, y3}
    };
    
    cv::Mat rvec, tvec;
    if (!cv::solvePnP(obj, img, K, D, rvec, tvec)) {
        return -1;
    }
    
    cv::Rodrigues(rvec, R);
    t = tvec.clone();
    
    double x = tvec.at<double>(0);
    double y = tvec.at<double>(1);
    double z = tvec.at<double>(2);
    double dist = std::sqrt(x*x + y*y + z*z)/1000;
    
    return dist;
}

void process(cv::Mat img,int i,std::vector<int>& idxs,std::vector<int>& bests,
std::vector<std::vector<cv::Point2f>>& lights_v,cv::Mat& result,std::vector<double>& dists){
    detection::process(img,i,idxs,bests,lights_v,result);
    for(int i=0;i<idxs.size();i++){
        cv::Mat R,t;
        double dist = getDistance(135.0, 55.0,lights_v[idxs[i]][3].x, lights_v[idxs[i]][3].y,
        lights_v[idxs[i]][1].x, lights_v[idxs[i]][1].y,
        lights_v[bests[i]][1].x, lights_v[bests[i]][1].y,
        lights_v[bests[i]][3].x, lights_v[bests[i]][3].y,R,t);
        dists.push_back(dist);
    }

}
}