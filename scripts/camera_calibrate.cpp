#include "../camera_observation.h"
#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <QSaveFile>
#include <iostream>

int main(int argc,char** argv) {
    QCoreApplication app(argc,argv);
    try {
        if(argc==3 && std::string(argv[1])=="capture") {
            QDir dir(QString::fromLocal8Bit(argv[2]));if(!dir.mkpath("."))return 1;
            cv::VideoCapture camera(0,cv::CAP_DSHOW);if(!camera.isOpened())throw std::runtime_error("Camera 0 unavailable");
            camera.set(cv::CAP_PROP_FRAME_WIDTH,640);camera.set(cv::CAP_PROP_FRAME_HEIGHT,480);
            std::cout<<"Space: save RAW frame; Esc: exit. Move a rigid board across distance/tilt/image area.\n";
            while(true){cv::Mat frame;camera>>frame;if(frame.empty())break;
                cv::imshow("Calibration raw camera",frame);const int key=cv::waitKey(20);
                if(key==27)break;if(key==32){
                    const auto path=dir.filePath(QDateTime::currentDateTimeUtc().toString("yyyyMMdd_HHmmss_zzz")+".png");
                    if(!cv::imwrite(path.toStdString(),frame))throw std::runtime_error("Image save failed");
                    std::cout<<path.toStdString()<<"\n";
                }
            }return 0;
        }
        if(argc!=7 || std::string(argv[1])!="calibrate") {
            std::cerr<<"Usage: camera_calibrate capture DIRECTORY\n"
                <<"       camera_calibrate calibrate IMAGE_GLOB COLS ROWS SQUARE_MM OUTPUT_JSON\n";return 2;
        }
        camera_observation::Config c;c.boardSize={std::stoi(argv[3]),std::stoi(argv[4])};c.squareMm=std::stod(argv[5]);
        if(c.boardSize.width<3||c.boardSize.height<3||c.boardSize.area()>500||!std::isfinite(c.squareMm)||c.squareMm<=0)
            throw std::runtime_error("Invalid board specification");
        std::vector<cv::String> files;cv::glob(argv[2],files);
        std::vector<std::vector<cv::Point2f>> train,holdout;
        std::vector<std::vector<cv::Point3f>> objects;
        for(const auto& file:files){
            cv::Mat image=cv::imread(file,cv::IMREAD_GRAYSCALE);if(image.empty())continue;
            if(c.imageSize.empty())c.imageSize=image.size();
            if(image.size()!=c.imageSize)throw std::runtime_error("Mixed image resolutions");
            std::vector<cv::Point2f> points;
            if(!cv::findChessboardCorners(image,c.boardSize,points))continue;
            cv::cornerSubPix(image,points,{5,5},{-1,-1},{cv::TermCriteria::EPS|cv::TermCriteria::COUNT,30,0.01});
            if((train.size()+holdout.size())%5==0)holdout.push_back(points);
            else {train.push_back(points);objects.push_back(camera_observation::boardPoints(c));}
        }
        if(train.size()<15||holdout.size()<3)throw std::runtime_error("Need at least 19 detected diverse board images (15 training, 4 holdout)");
        std::vector<cv::Mat> rotations,translations;
        const double rms=cv::calibrateCamera(objects,train,c.imageSize,c.K,c.distortion,rotations,translations);
        double worst=0;
        for(const auto& pixels:holdout){cv::Mat r,t;
            if(!cv::solvePnP(objects[0],pixels,c.K,c.distortion,r,t))throw std::runtime_error("Holdout PnP failed");
            std::vector<cv::Point2f> projected;cv::projectPoints(objects[0],r,t,c.K,c.distortion,projected);
            double e=0;for(size_t i=0;i<pixels.size();++i)e+=cv::norm(projected[i]-pixels[i])*cv::norm(projected[i]-pixels[i]);
            worst=std::max(worst,std::sqrt(e/pixels.size()));}
        if(!std::isfinite(rms)||!std::isfinite(worst)||rms>1||worst>1)throw std::runtime_error("Reprojection RMS >1px: inspect captures before continuing");
        QJsonArray k,d;for(int i=0;i<9;++i)k.append(c.K.at<double>(i/3,i%3));
        for(int i=0;i<int(c.distortion.total());++i)d.append(c.distortion.at<double>(i));
        QJsonObject output{{"observation_enabled",false},{"automatic_retract_enabled",false},
            {"calibration_id",QDateTime::currentDateTimeUtc().toString(Qt::ISODate)},
            {"image_width",c.imageSize.width},{"image_height",c.imageSize.height},
            {"board_columns",c.boardSize.width},{"board_rows",c.boardSize.height},{"square_mm",c.squareMm},
            {"camera_matrix",k},{"distortion",d},{"housing_center_camera_mm",QJsonArray{0,0,0}},
            {"housing_radius_mm",0},{"warning_mm",30},{"training_rms_px",rms},{"holdout_max_rms_px",worst}};
        QSaveFile f(QString::fromLocal8Bit(argv[6]));const auto bytes=QJsonDocument(output).toJson();
        if(!f.open(QIODevice::WriteOnly)||f.write(bytes)!=bytes.size()||!f.commit())throw std::runtime_error("Output save failed");
        std::cout<<"Saved disabled observation config. RMS="<<rms<<" holdout="<<worst
                 <<". Measure housing envelope and verify scale against a ruler before enabling observation.\n";
        return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
