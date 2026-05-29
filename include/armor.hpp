#include "pnp.hpp"
#include "kalman.hpp"
#include "tf.hpp"
#include <string>
#include <opencv2/opencv.hpp>

namespace armor{
    cv::Mat process(cv::Mat img,int i){
        cv::Mat result=img.clone();
        std::vector<int> idxs,bests;
        std::vector<std::vector<cv::Point2f>> lights_v;
        std::vector<double> dists;
        pnp::process(img,i,idxs,bests,lights_v,result,dists);
        for(int i=0;i<idxs.size();i++){
            double dist=dists[i];
            if (dist > 0) {
            std::string dist_text = std::to_string(dist).substr(0, 4) + " m";
            cv::putText(result, dist_text,
            cv::Point(lights_v[idxs[i]][1].x/2 + lights_v[bests[i]][1].x/2 - 60,lights_v[idxs[i]][1].y/2 + lights_v[bests[i]][1].y/2 - 60),
            cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 0), 2);
            std::string cordination_text ="("+std::to_string(lights_v[idxs[i]][1].x/2/1000 + lights_v[bests[i]][1].x/2/1000).substr(0,3) + " m,"+
            std::to_string(lights_v[idxs[i]][1].y/2/1000 + lights_v[bests[i]][1].y/2/1000).substr(0,3)+"m)";
            cv::putText(result, cordination_text,
            cv::Point(lights_v[idxs[i]][1].x/2 + lights_v[bests[i]][1].x/2 + 60,lights_v[idxs[i]][1].y/2 + lights_v[bests[i]][1].y/2 + 60),
            cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 0), 2);
            
        }
        }
        return result;
    }
}