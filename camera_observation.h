#pragma once
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <opencv2/opencv.hpp>
#include <algorithm>
#include <cmath>
#include <limits>

namespace camera_observation {
// Optical camera coordinates: x right, y down, z forward; millimetres.
// This module deliberately has NO robot command interface.
struct Config {
    bool enabled=false;
    QString calibrationId;
    cv::Size imageSize, boardSize;
    double squareMm=0, housingRadiusMm=0, warningMm=30;
    cv::Vec3d housingCenter{0,0,0};
    cv::Mat K, distortion;
    QString error="not_configured";
    bool valid() const {
        return error.isEmpty();
    }
};
inline Config loadConfig(const QString& path) {
    Config c;QFile f(path);
    if(!f.open(QIODevice::ReadOnly))return c;
    QJsonParseError parse;const auto doc=QJsonDocument::fromJson(f.readAll(),&parse);
    if(parse.error!=QJsonParseError::NoError || !doc.isObject()){c.error="invalid_json";return c;}
    const auto o=doc.object();c.enabled=o.value("observation_enabled").toBool(false);
    c.calibrationId=o.value("calibration_id").toString();
    c.imageSize={o.value("image_width").toInt(),o.value("image_height").toInt()};
    c.boardSize={o.value("board_columns").toInt(),o.value("board_rows").toInt()};
    c.squareMm=o.value("square_mm").toDouble();
    c.housingRadiusMm=o.value("housing_radius_mm").toDouble();
    c.warningMm=o.value("warning_mm").toDouble(30);
    const auto k=o.value("camera_matrix").toArray(),d=o.value("distortion").toArray();
    const auto center=o.value("housing_center_camera_mm").toArray();
    c.error="calibration_or_housing_missing";
    if(c.calibrationId.isEmpty() || k.size()!=9 || center.size()!=3 ||
       (d.size()!=4 && d.size()!=5 && d.size()!=8) || c.imageSize.width<=0 || c.imageSize.height<=0 ||
       c.boardSize.width<3 || c.boardSize.height<3 || c.boardSize.area()>500 ||
       !(c.squareMm>0) || !(c.housingRadiusMm>0) || !(c.warningMm>0))return c;
    c.K=cv::Mat(3,3,CV_64F);c.distortion=cv::Mat(1,d.size(),CV_64F);
    for(int i=0;i<9;++i){if(!k[i].isDouble())return c;c.K.at<double>(i/3,i%3)=k[i].toDouble();}
    for(int i=0;i<d.size();++i){if(!d[i].isDouble())return c;c.distortion.at<double>(0,i)=d[i].toDouble();}
    for(int i=0;i<3;++i){if(!center[i].isDouble())return c;c.housingCenter[i]=center[i].toDouble();}
    if(!cv::checkRange(c.K) || !cv::checkRange(c.distortion) || !cv::checkRange(cv::Mat(c.housingCenter)) ||
       c.K.at<double>(0,0)<=0 || c.K.at<double>(1,1)<=0 ||
       c.K.at<double>(0,1)!=0 || c.K.at<double>(1,0)!=0 ||
       c.K.at<double>(2,0)!=0 || c.K.at<double>(2,1)!=0 || c.K.at<double>(2,2)!=1)return c;
    c.error.clear();return c;
}
inline std::vector<cv::Point3f> boardPoints(const Config& c) {
    std::vector<cv::Point3f> p;
    for(int y=0;y<c.boardSize.height;++y)for(int x=0;x<c.boardSize.width;++x)
        p.emplace_back(float(x*c.squareMm),float(y*c.squareMm),0);
    return p;
}
struct Result {
    bool valid=false, near=false;
    QString reason="not_configured";
    double gapMm=0, reprojectionPx=0;
    cv::Vec3d surfacePoint{}, awayNormal{};
    QJsonObject json() const {
        QJsonObject o{{"valid",valid},{"reason",reason},{"observation_only",true},
                      {"automatic_retract_enabled",false}};
        if(valid){o["gap_mm"]=gapMm;o["near"]=near;o["reprojection_px"]=reprojectionPx;
            o["surface_point_camera_mm"]=QJsonArray{surfacePoint[0],surfacePoint[1],surfacePoint[2]};
            o["away_normal_camera"]=QJsonArray{awayNormal[0],awayNormal[1],awayNormal[2]};}
        return o;
    }
};
inline Result estimate(const Config& c,const std::vector<cv::Point2f>& pixels) {
    Result out;
    if(!c.enabled){out.reason="disabled";return out;}
    if(!c.valid()){out.reason=c.error;return out;}
    if(pixels.size()!=size_t(c.boardSize.area())){out.reason="marker_not_found";return out;}
    for(const auto& p:pixels)if(!std::isfinite(p.x)||!std::isfinite(p.y) ||
        p.x<0||p.y<0||p.x>=c.imageSize.width||p.y>=c.imageSize.height){out.reason="invalid_corners";return out;}
    const auto object=boardPoints(c);
    cv::Mat rvec,tvec;
    if(!cv::solvePnP(object,pixels,c.K,c.distortion,rvec,tvec,false,cv::SOLVEPNP_ITERATIVE)){
        out.reason="pose_failed";return out;}
    if(!cv::checkRange(rvec)||!cv::checkRange(tvec)){out.reason="invalid_pose";return out;}
    cv::Mat rotation;cv::Rodrigues(rvec,rotation);cv::Matx33d R=rotation;
    cv::Vec3d t{tvec.at<double>(0),tvec.at<double>(1),tvec.at<double>(2)};
    for(const auto& p:object)if((R*cv::Vec3d(p.x,p.y,p.z)+t)[2]<=0){out.reason="negative_depth";return out;}
    std::vector<cv::Point2f> projected;cv::projectPoints(object,rvec,tvec,c.K,c.distortion,projected);
    double squared=0;
    for(size_t i=0;i<pixels.size();++i){const double e=cv::norm(pixels[i]-projected[i]);squared+=e*e;}
    out.reprojectionPx=std::sqrt(squared/pixels.size());
    if(out.reprojectionPx>1.0){out.reason="reprojection_error";return out;}
    // A small image footprint makes depth/tilt ill-conditioned even with low RMS.
    const auto bounds=cv::boundingRect(pixels);
    if(bounds.width<60||bounds.height<60){out.reason="marker_too_small";return out;}
    cv::Vec3d normal{R(0,2),R(1,2),R(2,2)};
    if(std::abs(normal[2])<0.35){out.reason="grazing_view";return out;}
    // Distance to the marked plane, accounting for the whole camera envelope.
    // This is not a claim about unseen protrusions or other obstacles.
    if(normal.dot(c.housingCenter-t)<0)normal=-normal;
    const double centerDistance=normal.dot(c.housingCenter-t);
    out.surfacePoint=c.housingCenter-normal*centerDistance;
    const cv::Vec3d local=R.t()*(out.surfacePoint-t);
    if(local[0]<0||local[1]<0||local[0]>(c.boardSize.width-1)*c.squareMm ||
       local[1]>(c.boardSize.height-1)*c.squareMm){out.reason="outside_marked_surface";return out;}
    out.gapMm=centerDistance-c.housingRadiusMm;
    out.awayNormal=normal;out.near=out.gapMm<=c.warningMm;
    out.valid=true;out.reason="marked_plane_only";return out;
}
inline Result observe(const Config& c,const cv::Mat& image) try {
    Result out;
    if(!c.enabled){out.reason="disabled";return out;}
    if(!c.valid()){out.reason=c.error;return out;}
    if(image.size()!=c.imageSize){out.reason="resolution_mismatch";return out;}
    cv::Mat gray;cv::cvtColor(image,gray,cv::COLOR_BGR2GRAY);
    std::vector<cv::Point2f> corners;
    if(!cv::findChessboardCorners(gray,c.boardSize,corners,cv::CALIB_CB_ADAPTIVE_THRESH|cv::CALIB_CB_NORMALIZE_IMAGE|cv::CALIB_CB_FAST_CHECK)){
        out.reason="marker_not_found";return out;}
    cv::cornerSubPix(gray,corners,{5,5},{-1,-1},{cv::TermCriteria::EPS|cv::TermCriteria::COUNT,30,0.01});
    return estimate(c,corners);
} catch(const cv::Exception&) {
    Result out;out.reason="observation_processing_error";return out;
}
} // namespace camera_observation
