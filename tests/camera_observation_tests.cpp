#include "../camera_observation.h"
#include <QCoreApplication>
#include <QTemporaryFile>
#include <QDir>
#include <iostream>
#include <stdexcept>
using namespace camera_observation;
void require(bool b,const char* why){if(!b)throw std::runtime_error(why);}
int main(int argc,char** argv){QCoreApplication app(argc,argv);try{
    Config c;c.enabled=true;c.error.clear();c.calibrationId="synthetic";
    c.imageSize={640,480};c.boardSize={7,5};c.squareMm=20;c.housingRadiusMm=25;
    c.K=(cv::Mat_<double>(3,3)<<600,0,320,0,600,240,0,0,1);c.distortion=cv::Mat::zeros(1,5,CV_64F);
    const auto objects=boardPoints(c);std::vector<cv::Point2f> pixels;
    const auto project=[&](cv::Vec3d rotation,cv::Vec3d translation){cv::projectPoints(objects,rotation,translation,c.K,c.distortion,pixels);};
    project({0,0,0},{-60,-40,300});auto r=estimate(c,pixels);
    require(r.valid && std::abs(r.gapMm-275)<0.01,"metric scale/housing clearance");
    require(r.awayNormal[2]<-0.99,"normal must point toward camera");
    c.housingCenter={0,0,15};r=estimate(c,pixels);require(r.valid&&std::abs(r.gapMm-260)<0.01,"housing offset ignored");
    c.warningMm=270;r=estimate(c,pixels);require(r.near,"warning threshold");
    project({0.1,0.12,0},{-60,-40,300});r=estimate(c,pixels);require(r.valid,"tilted board rejected");
    pixels[3].x+=20;require(!estimate(c,pixels).valid,"bad match accepted");
    project({0,0,0},{-60,-40,300});c.enabled=false;require(!estimate(c,pixels).valid,"disabled accepted");c.enabled=true;
    require(!estimate(c,{}).valid,"missing corners accepted");
    require(!observe(c,cv::Mat(240,320,CV_8UC3)).valid,"resolution mismatch accepted");
    require(!observe(c,cv::Mat::zeros(480,640,CV_8UC3)).valid,"blank frame accepted");
    const auto failed=observe(c,cv::Mat::zeros(480,640,CV_8UC1));
    require(!failed.valid && failed.reason=="observation_processing_error",
            "detector exception escaped into video pipeline");
    project({0,0,0},{40,-40,300});require(!estimate(c,pixels).valid,"unobserved surface extrapolated");
    project({0,0,0},{-60,-40,3000});require(!estimate(c,pixels).valid,"tiny marker accepted");
    require(!loadConfig("missing-config.json").valid(),"missing calibration accepted");
    QTemporaryFile invalid;require(invalid.open(),"temp file");invalid.write("{\"observation_enabled\":true}");invalid.flush();
    require(!loadConfig(invalid.fileName()).valid(),"missing housing/intrinsics accepted");
    require(!Result{}.json().contains("gap_mm"),"unknown encoded as zero distance");
    // Exercise the actual detector on a rendered raw chessboard.
    c.housingCenter={0,0,0};cv::Mat board(480,640,CV_8UC3,cv::Scalar(180,180,180));
    for(int y=0;y<6;++y)for(int x=0;x<8;++x)cv::rectangle(board,{160+x*40,120+y*40,40,40},
        (x+y)%2?cv::Scalar(255,255,255):cv::Scalar(0,0,0),cv::FILLED);
    const auto detected=observe(c,board);require(detected.valid&&std::abs(detected.gapMm-275)<1,"detector to distance integration");
    if(argc==2){
        QDir directory(QString::fromLocal8Bit(argv[1]));require(directory.mkpath("."),"synthetic directory");
        cv::Mat texture(480,640,CV_8UC3);
        for(int y=0;y<6;++y)for(int x=0;x<8;++x)cv::rectangle(texture,{x*80,y*80,80,80},
            (x+y)%2?cv::Scalar(255,255,255):cv::Scalar(0,0,0),cv::FILLED);
        const std::vector<cv::Point3f> boundary{{-20,-20,0},{140,-20,0},{140,100,0},{-20,100,0}};
        const std::vector<cv::Point2f> source{{0,0},{640,0},{640,480},{0,480}};
        for(int i=0;i<30;++i){std::vector<cv::Point2f> destination;
            cv::projectPoints(boundary,cv::Vec3d(0.28*std::sin(i),0.3*std::cos(i*.7),.1*std::sin(i*.4)),
                cv::Vec3d(-60+25*std::sin(i*.8),-40+20*std::cos(i*.6),340+40*std::sin(i*.3)),c.K,c.distortion,destination);
            cv::Mat rendered;cv::warpPerspective(texture,rendered,cv::getPerspectiveTransform(source,destination),
                c.imageSize,cv::INTER_LINEAR,cv::BORDER_CONSTANT,{180,180,180});
            require(cv::imwrite(directory.filePath(QString("view_%1.png").arg(i,2,10,QChar('0'))).toStdString(),rendered),"synthetic image save");
        }
    }
    std::cout<<"Camera observation: metric scale, housing offset, tilted plane, warning, missing/invalid data, footprint and raw detector passed\n";
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}}
