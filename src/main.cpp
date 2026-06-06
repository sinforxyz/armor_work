#include "armor.hpp"
#include <filesystem>
#include <opencv2/opencv.hpp>
#include <iostream>
#include "config.hpp"

int main(){

    config configs;
    cv::FileStorage fs_cal("../config/calibration.yaml",cv::FileStorage::READ);
    if(!fs_cal.isOpened()){
        std::cerr<<"文件无法打开"<<std::endl;
        return -1;
    }
    fs_cal["cameraMatrix"]>>configs.K;
    fs_cal["distCoeffs"]>>configs.D;

    
    cv::FileStorage fs_ar("../config/armor.yaml",cv::FileStorage::READ);
    if(!fs_ar.isOpened()){
        std::cerr<<"文件无法打开"<<std::endl;
        return -1;
    }
    fs_ar["dt"]>>configs.dt;
    fs_ar["r"]>>configs.r;
    fs_ar["q"]>>configs.q;
    cv::FileNode tf =fs_ar["camera_to_gimbal"];
    if(tf.empty()){
        std::cerr<< "camera_to_gimbal not found"<< std::endl;
        return -1;
    }
    fs_ar["color"]>>configs.color;
    fs_ar["threshold"]>>configs.threshold;
    std::array<double,3> t;
    std::array<double,3> r;
    for(int i=0;i<3;i++){
        tf["t"][i] >> t[i];
        tf["r"][i] >> r[i];
    }
    configs.camera_to_gimbal =trans(t,r);

    
    std::filesystem::create_directories("../output");
    for(const auto entry:std::filesystem::directory_iterator("../videos")){
        cv::VideoCapture cap(entry.path());
        if(!cap.isOpened()){
                return -1;
        }
        int width=(int)cap.get(cv::CAP_PROP_FRAME_WIDTH);
        int height = (int)cap.get(cv::CAP_PROP_FRAME_HEIGHT);
        double fps = cap.get(cv::CAP_PROP_FPS);

        std::filesystem::path inputpath=entry.path();
        std::filesystem::path outputdir="../output";
        std::filesystem::path outputpath=outputdir/inputpath.filename();
        cv::VideoWriter writer(outputpath.string(),cv::VideoWriter::fourcc('m','p','4','v'),fps,cv::Size(width, height));

        if (!writer.isOpened()) {
            return -1;
        }

        cv::Mat result=armor::process(cap,configs,writer);
        cap.release();
        writer.release();

    }
    return 0;
}