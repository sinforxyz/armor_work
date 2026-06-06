#pragma once
#include <vector>
#include <string>
#include <opencv2/opencv.hpp>
#include <cmath>
#include "detection.hpp"
#include "tf.hpp"
#include "config.hpp"

namespace pnp{

pose getDistance(float width, float height,
                   float x0, float y0, float x1, float y1, 
                   float x2, float y2, float x3, float y3,
                   cv::Mat& R, cv::Mat& t,cv::Mat& K,cv::Mat& D,
                   trans& camera_to_gimbal ) {  
    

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
    cv::solvePnP(obj, img, K, D, rvec, tvec);

    cv::Rodrigues(rvec, R);
    t = tvec.clone();
    
    double x = tvec.at<double>(0);
    double y = tvec.at<double>(1);
    double z = tvec.at<double>(2);
    double dist = std::sqrt(x*x + y*y + z*z)/1000;
    pose armor_camera(x,y,z,0,0,0);
    pose armor_gimbal =camera_to_gimbal.TF(armor_camera);
    
    return armor_gimbal;
    
}

void process(cv::Mat& img,config& configs,std::vector<int>& idxs,std::vector<int>& bests,
std::vector<std::vector<cv::Point2f>>& lights_v,cv::Mat& result,std::vector<double>& dists,std::vector<pose>& gimbal_coordinate){
    detection::process(img,configs,idxs,bests,lights_v,result);
    cv::Mat K=configs.K;
    cv::Mat D=configs.D;
    trans camera_to_gimbal=configs.camera_to_gimbal;
    for(int i=0;i<idxs.size();i++){
        cv::Mat R,t;
        pose armor_gimbal=getDistance(135.0, 55.0,lights_v[idxs[i]][3].x, lights_v[idxs[i]][3].y,
        lights_v[idxs[i]][1].x, lights_v[idxs[i]][1].y,
        lights_v[bests[i]][1].x, lights_v[bests[i]][1].y,
        lights_v[bests[i]][3].x, lights_v[bests[i]][3].y,R,t,K,D,camera_to_gimbal);
        double x=armor_gimbal.getPosition()[0];
        double y=armor_gimbal.getPosition()[1];
        double z=armor_gimbal.getPosition()[2];
        double dist = std::sqrt(x*x + y*y + z*z)/1000;
        gimbal_coordinate.push_back(armor_gimbal);
        dists.push_back(dist);
    }

}
}