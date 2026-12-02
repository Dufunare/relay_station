#include "../relay_station.h"
#include <QCoreApplication>
#include <QElapsedTimer>
#include <QThread>
#include <opencv2/imgcodecs.hpp>
#include <iostream>
#include <stdexcept>
static void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
static cv::Mat frame(){
    cv::Mat img(480,640,CV_8UC3,cv::Scalar(95,95,95));
    for(int y=175;y<380;y+=27)for(int x=40;x<600;x+=32){
        cv::rectangle(img,{x,y,16,16},{240,240,240},cv::FILLED);
        cv::line(img,{x,y},{x+22,y+15},{20,20,20},2);
    }
    return img;
}
static cv::Mat next(OpenCvProcessingThread& worker,quint64 seq){
    const auto t=relay::steadyNowNs();worker.offerFrame(frame(),seq,t,t+1000000);
    QElapsedTimer timer;timer.start();
    while(timer.elapsed()<3000){
        auto encoded=worker.takeLatestFrame();
        if(encoded&&encoded->metadata.frameSeq==seq){
            const auto& bytes=encoded->bytes;
            std::vector<uchar> jpeg(bytes.begin(),bytes.end());
            return cv::imdecode(jpeg,cv::IMREAD_COLOR);
        }
        QThread::msleep(5);
    }
    throw std::runtime_error("processing frame timed out");
}
static int markers(const cv::Mat& img){
    int count=0;
    for(int y=175;y<390;++y)for(int x=20;x<620;++x){
        const auto bgr=img.at<cv::Vec3b>(y,x);
        if((bgr[1]>bgr[0]+50&&bgr[1]>bgr[2]+50)||
           (bgr[2]>bgr[0]+60&&bgr[2]>bgr[1]+35))++count;
    }
    return count;
}
int main(int argc,char** argv){QCoreApplication app(argc,argv);try{
    OpenCvProcessingThread worker;worker.startProcessing();
    const auto on=next(worker,1);
    require(!on.empty()&&markers(on)>100,"default annotated corners/lines missing");
    worker.setFeatureOverlayEnabled(false);
    const auto off=next(worker,2);
    require(!off.empty()&&markers(off)<10,"feature markers remained on plain video");
    worker.setFeatureOverlayEnabled(true);
    const auto restored=next(worker,3);
    require(!restored.empty()&&markers(restored)>100,"feature markers did not resume");
    worker.stopProcessing();
    std::cout<<"PASS: OpenCV worker detects, skips, and restores feature overlay\n";
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
