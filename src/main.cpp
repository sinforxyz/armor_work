#include "armor.hpp"
#include <filesystem>
#include <opencv2/opencv.hpp>
#include <iostream>

int main(){
    std::filesystem::create_directories("../output");
    std::string path="../src/avi.mp4";
    cv::VideoCapture cap(path);
        if(!cap.isOpened()){
            return -1;
        }
        int width=(int)cap.get(cv::CAP_PROP_FRAME_WIDTH);
        int height = (int)cap.get(cv::CAP_PROP_FRAME_HEIGHT);
        double fps = cap.get(cv::CAP_PROP_FPS);

        std::filesystem::path inputpath=path;
        std::filesystem::path outputdir="../output";
        std::filesystem::path outputpath=outputdir/inputpath.filename();
        cv::VideoWriter writer(outputpath.string(),cv::VideoWriter::fourcc('m','p','4','v'),fps,cv::Size(width, height));

        if (!writer.isOpened()) {
            return -1;
        }
        cv::Mat frame;
        while(true){
            cap>>frame;
            if(frame.empty()){
                break;
            }

            cv::Mat result=armor::process(frame,2);
            writer.write(result);
        }
        cap.release();
        writer.release();
    return 0;
}