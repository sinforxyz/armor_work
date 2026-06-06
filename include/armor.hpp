#pragma once
#include "pnp.hpp"
#include "kalman.hpp"
#include "tf.hpp"
#include "config.hpp"
#include <string>
#include <opencv2/opencv.hpp>

namespace armor{
    cv::Mat process(cv::VideoCapture& cap,config configs,cv::VideoWriter& writer){
        cv::Mat frame;
        std::vector<pose> gimbal_coordinate;

        KalmanFilter kf[4]={
            KalmanFilter(configs.dt,configs.q,configs.r),
            KalmanFilter(configs.dt,configs.q,configs.r),
            KalmanFilter(configs.dt,configs.q,configs.r),
            KalmanFilter(configs.dt,configs.q,configs.r)
        };

        cv::Mat result;

        while(true){
            cap>>frame;
            if(frame.empty()){
                break;
            }

            result=frame.clone();
            std::vector<int> idxs,bests;
            std::vector<std::vector<cv::Point2f>> lights_v;
            std::vector<double> dists;

            pnp::process(frame,configs,idxs,bests,lights_v,result,dists,gimbal_coordinate);

            for(int i=0;i<idxs.size();i++){
                double dist=dists[i];

                if(dist>0){
                    for(int k=0;k<4;k++){
                        cv::line(result,lights_v[idxs[i]][k],lights_v[idxs[i]][(k+1)%4],cv::Scalar(0,0,255),2);
                    }

                    for(int k=0;k<4;k++){
                        cv::line(result,lights_v[bests[i]][k],lights_v[bests[i]][(k+1)%4],cv::Scalar(0,0,255),2);
                    }

                    cv::line(result,lights_v[idxs[i]][1],lights_v[bests[i]][1],cv::Scalar(0,0,255),2);
                    cv::line(result,lights_v[idxs[i]][3],lights_v[bests[i]][3],cv::Scalar(0,0,255),2);

                    cv::Point2f armor[4]={
                        lights_v[idxs[i]][1],
                        lights_v[bests[i]][1],
                        lights_v[bests[i]][3],
                        lights_v[idxs[i]][3]
                    };

                    for(int k=0;k<4;k++){
                        kf[k].predict();
                        cv::Mat z=(cv::Mat_<float>(2,1)<<armor[k].x,armor[k].y);
                        kf[k].update(z);
                        armor[k]=kf[k].getposition();
                    }
                    for(int k=0;k<4;k++){
                        cv::line(result,armor[k],armor[(k+1)%4],cv::Scalar(0,255,0),2);
                    }

                   
                   
                    std::string dist_text=std::to_string(dist).substr(0,4)+" m";
                    cv::putText(result,dist_text,
                        cv::Point(lights_v[idxs[i]][1].x/2+lights_v[bests[i]][1].x/2-60,
                        lights_v[idxs[i]][1].y/2+lights_v[bests[i]][1].y/2-60),
                        cv::FONT_HERSHEY_SIMPLEX,0.7,cv::Scalar(0,255,0),2);

                    double x=gimbal_coordinate[i].getPosition()[0]/1000;
                    double y=gimbal_coordinate[i].getPosition()[1]/1000;
                    std::string coordination_text="("+std::to_string(x).substr(0,5)+" m,"+std::to_string(y).substr(0,5)+"m)";
                    cv::putText(result,coordination_text,
                        cv::Point(lights_v[idxs[i]][1].x/2+lights_v[bests[i]][1].x/2+60,
                        lights_v[idxs[i]][1].y/2+lights_v[bests[i]][1].y/2+60),
                        cv::FONT_HERSHEY_SIMPLEX,0.7,cv::Scalar(0,255,0),2);

                }
            }
            gimbal_coordinate.clear();

            writer.write(result);
        }

        return result;
    }
}