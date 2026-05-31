#include "armor.hpp"
#include <filesystem>
#include <opencv2/opencv.hpp>
#include <iostream>

int main(){
    cv::FileStorage fs("../config/calibration.yaml",cv::FileStorage::READ);
    if(!fs.isOpened()){
        std::cerr<<"文件无法打开"<<std::endl;
        return -1;
    }
    cv::Mat K;
    fs["cameraMatrix"]>>K;
    cv::Mat D;
    fs["distCoeffs"]>>D;

    fs("../config/armor.yaml",cv::FileStorage::READ);
    if(!fs.isOpened()){
        std::cerr<<"文件无法打开"<<std::endl;
        return -1;
    }
    int color;
    fs["color"]>>color;

    cv::FileStorage fs("../config/armor.yaml",cv::FileStorage::READ);
    if(!fs.isOpened()){
        std::cerr<<"文件无法打开"<<std::endl;
        return ;
    }
    int threshold;
    fs["threshold"]>>threshold;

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

        cv::Mat result=armor::process(frame,color,K,D,writer,threshold);
        cap.release();
        writer.release();

    }
    return 0;
}