#pragma once
#include "relay_core.h"

#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QMutex>
#include <QMutexLocker>
#include <opencv2/opencv.hpp>
#include <algorithm>
#include <cmath>
#include <chrono>
#include <deque>
#include <limits>
#include <optional>
#include <vector>

// Read-only experimental monocular motion depth. No command or stop API.
// A metric baseline comes ONLY from measured robot TCP coordinates (mm).
namespace motion_depth {
constexpr qint64 ms = 1000000LL;
inline double norm(const cv::Vec3d& v) { return std::sqrt(v.dot(v)); }
inline bool finite(const cv::Vec3d& v) {
    return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}
inline double cross(const cv::Point2d& a,const cv::Point2d& b) {
    return a.x*b.y-a.y*b.x;
}
inline double length(const cv::Point2d& p) { return std::hypot(p.x,p.y); }
inline double median(std::vector<double> a) {
    std::sort(a.begin(),a.end());
    return a.empty()?0:(a[a.size()/2]+a[(a.size()-1)/2])*0.5;
}

struct Config {
    bool enabled=true;
    bool valid=true;
    // Default assumes the rigid camera looks along positive TCP/tool Z.
    // Verify the actual mounting; change this unit vector if different.
    cv::Vec3d axisTool{0,0,1};
};
inline Config loadConfig(const QString& path) {
    Config c;
    QFile f(path);
    if(!f.exists()) return c; // no intrinsics, board or config required
    if(!f.open(QIODevice::ReadOnly)) { c.valid=false;return c; }
    QJsonParseError error;
    const auto doc=QJsonDocument::fromJson(f.readAll(),&error);
    if(error.error!=QJsonParseError::NoError || !doc.isObject()) {c.valid=false;return c;}
    const auto o=doc.object();
    if(o.contains("enabled") && !o.value("enabled").isBool()) {c.valid=false;return c;}
    c.enabled=o.value("enabled").toBool(true);
    if(o.contains("camera_axis_tool")) {
        const auto v=o.value("camera_axis_tool").toArray();
        if(v.size()!=3) {c.valid=false;return c;}
        for(int i=0;i<3;++i) {
            if(!v[i].isDouble()) {c.valid=false;return c;}
            c.axisTool[i]=v[i].toDouble();
        }
        const double n=norm(c.axisTool);
        if(!finite(c.axisTool)||!std::isfinite(n)||n<1e-6) {c.valid=false;return c;}
        c.axisTool/=n;
    }
    return c;
}

struct Pose {
    qint64 time=0;
    quint64 generation=0,seq=0;
    cv::Vec3d xyz{};
    cv::Vec4d q{}; // controller actual_quaternion: w,x,y,z
    double speed=0;
    double timingMm=0; // heuristic acquisition alignment uncertainty, not certified bound
};
inline std::optional<Pose> fromFeedback(const relay::RobotStateSnapshot& s) {
    if(!s.valid || s.user!=0 || s.tool!=0 || s.relayReceiveSteadyNs<=0 || s.stateSeq==0)
        return {};
    Pose p;
    p.time=s.relayReceiveSteadyNs;p.generation=s.connectionGeneration;p.seq=s.stateSeq;
    p.xyz={s.toolVectorActual[0],s.toolVectorActual[1],s.toolVectorActual[2]};
    const cv::Vec3d v{s.tcpSpeedActual[0],s.tcpSpeedActual[1],s.tcpSpeedActual[2]};
    p.speed=norm(v);
    for(int i=0;i<4;++i)p.q[i]=s.actualQuaternion[i];
    const double n=std::sqrt(p.q.dot(p.q));
    if(!finite(p.xyz)||!std::isfinite(p.speed)||!std::isfinite(n)||n<0.95||n>1.05)
        return {};
    p.q/=n;
    return p;
}
inline double angleDeg(const Pose& a,const Pose& b) {
    return 2*std::acos(std::clamp(std::abs(a.q.dot(b.q)),0.0,1.0))*180.0/CV_PI;
}
inline cv::Vec3d rotate(const cv::Vec4d& q,const cv::Vec3d& v) {
    const cv::Vec3d u{q[1],q[2],q[3]};
    return v+2*q[0]*u.cross(v)+2*u.cross(u.cross(v));
}

// Bounded, mutex-protected read-only history. The relay's existing 50 Hz
// feedback notification is sufficient; never block waiting for future samples.
class PoseHistory {
public:
    void clear() {QMutexLocker l(&mutex_);poses_.clear();}
    void append(const relay::RobotStateSnapshot& s) {
        const auto p=fromFeedback(s);
        QMutexLocker l(&mutex_);
        if(!p) {poses_.clear();return;}
        if(!poses_.empty()) {
            const auto& last=poses_.back();
            if(last.generation!=p->generation || p->seq<last.seq || p->time<last.time ||
               p->time-last.time>150*ms) poses_.clear();
            else if(p->seq==last.seq) return;
            else if(p->time==last.time) {poses_.back()=*p;return;}
        }
        poses_.push_back(*p);
        while(poses_.size()>160 || p->time-poses_.front().time>3000*ms) poses_.pop_front();
    }
    std::optional<Pose> sample(qint64 begin,qint64 end) {
        if(begin<=0 || end<begin || end-begin>100*ms)return {};
        const qint64 t=begin+(end-begin)/2;
        QMutexLocker l(&mutex_);
        if(poses_.empty())return {};
        const auto next=std::lower_bound(poses_.begin(),poses_.end(),t,
            [](const Pose& p,qint64 time){return p.time<time;});
        Pose result;
        qint64 alignment=0;
        if(next!=poses_.begin() && next!=poses_.end()) {
            const auto& a=*std::prev(next);const auto& b=*next;
            const qint64 dt=b.time-a.time;
            if(dt<=0 || dt>80*ms || a.generation!=b.generation || angleDeg(a,b)>0.35)return {};
            const double u=double(t-a.time)/double(dt);
            result=a;result.xyz=a.xyz*(1-u)+b.xyz*u;
            const double sign=a.q.dot(b.q)<0?-1:1;
            result.q=a.q*(1-u)+b.q*(u*sign);
            result.q/=std::sqrt(result.q.dot(result.q));
            result.speed=std::max(a.speed,b.speed);
            result.seq=b.seq;
        } else {
            const auto& p=next==poses_.end()?poses_.back():*next;
            alignment=std::abs(t-p.time);
            if(alignment>30*ms)return {};
            result=p;
        }
        result.time=t;
        // Read midpoint is a proxy for exposure. Driver buffering is not
        // measured; this term is only a quality gate, not an error guarantee.
        result.timingMm=result.speed*double((end-begin)/2+alignment+10*ms)/1e9;
        return result;
    }
private:
    QMutex mutex_;
    std::deque<Pose> poses_;
};

struct Baseline {
    double axial=0,lateral=0,uncertainty=0;
};
inline std::optional<Baseline> baseline(const Pose& a,const Pose& b,const Config& config) {
    if(a.generation!=b.generation || b.time<=a.time || b.time-a.time>1800*ms ||
       angleDeg(a,b)>0.30) return {};
    const cv::Vec3d delta=b.xyz-a.xyz;
    const auto axis=rotate(a.q,config.axisTool);
    Baseline d;
    d.axial=delta.dot(axis);
    d.lateral=norm(delta-axis*d.axial);
    d.uncertainty=a.timingMm+b.timingMm;
    if(!std::isfinite(d.axial)||!std::isfinite(d.lateral)||!std::isfinite(d.uncertainty) ||
       std::abs(d.axial)<4 || std::abs(d.axial)>40 ||
       d.lateral>0.65*std::abs(d.axial) || d.uncertainty>0.40*std::abs(d.axial))
        return {};
    return d;
}

struct Track {cv::Point2d a,b;};
struct Result {
    bool valid=false,held=false;
    double heldDepth=0;
    qint64 heldAgeMs=0;
    QString reason="waiting_for_motion";
    double depth=0,axial=0,lateral=0,timingMm=0;
    int tracks=0,inliers=0,support=0,referenceAttempts=0;
    double residualPx=0;
    QString fitMethod="none";
    qint64 spanMs=0;
    cv::Point2d focus{};
    std::vector<cv::Point2d> supportedPoints;
    QJsonObject json() const {
        QJsonObject o{{"valid",valid},{"reason",reason},{"method","robot_motion_optical_flow"},
            {"distance_kind","optical_axis_depth"},{"observation_only",true},
            {"automatic_retract_enabled",false},{"tracked_points",tracks},
            {"flow_inliers",inliers},{"support_points",support},
            {"fit_method",fitMethod},{"fit_residual_px",residualPx},
            {"reference_attempts",referenceAttempts},
            {"axial_baseline_mm",axial},{"lateral_baseline_mm",lateral},
            {"timing_uncertainty_heuristic_mm",timingMm},{"reference_span_ms",double(spanMs)}};
        if(valid)o["depth_mm"]=depth; // deliberately NOT gap_mm
        o["held"]=held;
        if(held && !valid){
            o["held_depth_mm"]=heldDepth;
            o["held_age_ms"]=double(heldAgeMs);
        }
        return o;
    }
};

// Under rigid translation without camera rotation, all static-scene flow
// lines share an epipole e, even for different depths. For each point:
// (p2-p1) = (axial/Z2)*(p1-e). Neither f nor principal point is needed.
inline Result estimateTracks(const std::vector<Track>& input,cv::Size size,double axial) {
    Result out;out.axial=axial;
    if(!std::isfinite(axial)||std::abs(axial)<4 || std::abs(axial)>40 ||
       size.width<80||size.height<80) {out.reason="insufficient_axial_motion";return out;}
    struct Line {Track t;cv::Point2d direction,normal;double magnitude;};
    std::vector<Line> lines;
    const double sign=axial>0?1:-1;
    const auto inside=[&](const cv::Point2d& p){
        return std::isfinite(p.x)&&std::isfinite(p.y)&&p.x>=8&&p.y>=8&&
               p.x<size.width-8&&p.y<size.height-8;
    };
    for(const auto& t:input) {
        if(!inside(t.a)||!inside(t.b))continue;
        const auto d=t.b-t.a;const double m=length(d);
        if(m<1.5||m>0.30*std::min(size.width,size.height))continue;
        const auto u=d*(1/m);
        lines.push_back({t,u,{-u.y,u.x},m});
    }
    out.tracks=int(lines.size());
    if(lines.size()<12){out.reason="insufficient_flow";return out;}
    const auto plausible=[&](const cv::Point2d& f){
        return std::isfinite(f.x)&&std::isfinite(f.y)&&
            f.x>=-0.5*size.width&&f.x<=1.5*size.width&&
            f.y>=-0.5*size.height&&f.y<=1.5*size.height;
    };
    const auto residual=[](const Line& l,const cv::Point2d& f) {
        const auto r=l.t.a-f;const double radius=length(r);
        return radius>0?std::abs(cross(l.t.b-l.t.a,r))/radius:
            std::numeric_limits<double>::infinity();
    };
    const auto matches=[&](const Line& l,const cv::Point2d& f,double directionSign) {
        const auto r=l.t.a-f;const double radius=length(r);
        // Subpixel LK is not an exact pinhole flow. Allow bounded pixel
        // residual for small distortion, blur and small residual rotation.
        // Keep sign, radial strength and spatial conditioning separate.
        const double tolerance=1.25+std::min(1.0,0.025*l.magnitude);
        return radius>=28 && directionSign*l.direction.dot(r)>0 &&
            residual(l,f)<=tolerance;
    };
    cv::Point2d best;
    int bestCount=0,oppositeCount=0;
    double bestError=std::numeric_limits<double>::infinity();
    cv::RNG rng(20261130);
    for(int i=0;i<480;++i) {
        const auto& a=lines[rng.uniform(0,int(lines.size()))];
        const auto& b=lines[rng.uniform(0,int(lines.size()))];
        const double det=cross(a.direction,b.direction);
        if(std::abs(det)<0.22)continue;
        const auto f=a.t.a+a.direction*(cross(b.t.a-a.t.a,b.direction)/det);
        if(!plausible(f))continue;
        int n=0,opposite=0;double err=0;
        for(const auto& l:lines){
            if(matches(l,f,sign)){++n;err+=residual(l,f);}
            else if(matches(l,f,-sign))++opposite;
        }
        oppositeCount=std::max(oppositeCount,opposite);
        if(n>bestCount||(n==bestCount&&err<bestError)){
            best=f;bestCount=n;bestError=err;
        }
    }
    out.inliers=bestCount;
    if(bestCount>0)out.residualPx=bestError/bestCount;
    if(oppositeCount>=12&&oppositeCount*100>=int(lines.size())*65 &&
       oppositeCount>bestCount*1.25){
        out.reason="motion_direction_mismatch";return out;
    }
    if(bestCount<12||bestCount*100<int(lines.size())*60){out.reason="inconsistent_flow";return out;}
    // Refine in pixel-residual space, not just line intersection space.
    // Normalized weighting prevents close, large-flow points from dominating.
    cv::Point2d focus=best;
    for(int pass=0;pass<2;++pass){
        double xx=0,xy=0,yy=0,bx=0,by=0;
        for(const auto& l:lines)if(matches(l,focus,sign)){
            const auto n=l.normal;
            const double r=length(l.t.a-focus),g=l.magnitude/r;
            const double w=g*g/std::max(1.0,residual(l,focus));
            const double v=n.dot(l.t.a);
            xx+=w*n.x*n.x;xy+=w*n.x*n.y;yy+=w*n.y*n.y;
            bx+=w*n.x*v;by+=w*n.y*v;
        }
        const double determinant=xx*yy-xy*xy;
        if(determinant<=0.025*(xx+yy)*(xx+yy)){out.reason="degenerate_flow";return out;}
        focus={(yy*bx-xy*by)/determinant,(xx*by-xy*bx)/determinant};
        if(!plausible(focus)){out.reason="unstable_focus";return out;}
    }
    out.focus=focus;
    out.inliers=0;
    std::vector<double> acceptedResiduals;
    struct Sample {cv::Point2d pixel;double depth;};
    std::vector<Sample> samples;
    for(const auto& l:lines)if(matches(l,focus,sign)){
        ++out.inliers;
        const auto r=l.t.a-focus;
        const double scaleChange=(l.t.b-l.t.a).dot(r)/r.dot(r);
        const double error=residual(l,focus);
        acceptedResiduals.push_back(error);
        if(sign*scaleChange<0.035||std::abs(scaleChange)>1.2||scaleChange<=-0.85 ||
           std::abs(scaleChange)*length(r)<std::max(2.0,2.5*error))continue;
        const double z=axial/scaleChange;
        if(std::isfinite(z)&&z>=5&&z<=3000)samples.push_back({l.t.b,z});
    }
    out.residualPx=median(acceptedResiduals);
    if(out.inliers<12||out.inliers*100<int(lines.size())*60||samples.size()<8){
        out.reason="weak_depth_support";return out;
    }
    // A single close point is not an obstacle estimate. Find a spatially
    // supported, approximately same-depth patch; retain nearest such patch.
    // Never infer that unobserved or low-texture regions are clear.
    double nearest=std::numeric_limits<double>::infinity();
    const double radius=0.24*std::min(size.width,size.height);
    for(const auto& center:samples){
        std::vector<double> depths;
        std::vector<cv::Point2d> points;
        for(const auto& s:samples)
            if(length(s.pixel-center.pixel)<=radius &&
               std::abs(s.depth-center.depth)<=std::max(4.0,0.18*center.depth)){
                depths.push_back(s.depth);points.push_back(s.pixel);
            }
        if(points.size()<5)continue;
        double spread=0;
        for(const auto& p:points)spread=std::max(spread,length(p-center.pixel));
        if(spread<20)continue;
        const double z=median(depths);
        if(z<nearest){nearest=z;out.support=int(points.size());out.supportedPoints=std::move(points);}
    }
    if(!std::isfinite(nearest)){out.reason="no_supported_depth_patch";return out;}
    out.depth=nearest;out.valid=true;out.reason="tracked_surface_only";
    out.fitMethod="epipole";
    return out;
}

// Local, approximately same-depth patches support metric scale without
// fitting a global epipole. Use overlapping windows AND compact adaptive
// neighborhoods so texture clustered on small objects is not outvoted by
// the background. A rigid translation allows image shift even when the
// epipole is outside the image. Rotation/metric baseline gates still apply.
inline Result estimateLocalScale(const std::vector<Track>& tracks,cv::Size size,
                                 double axial,double lateral) {
    Result out;out.axial=axial;out.lateral=lateral;out.tracks=int(tracks.size());
    out.reason="local_scale_unreliable";
    if(!std::isfinite(axial)||!std::isfinite(lateral)||std::abs(axial)<4||
       std::abs(axial)>40||lateral>0.65*std::abs(axial)||tracks.size()<8||
       size.width<80||size.height<80)return out;
    const double expected=axial>0?1:-1;
    std::vector<Track> clean;
    for(const auto& t:tracks)
        if(std::isfinite(t.a.x)&&std::isfinite(t.a.y)&&std::isfinite(t.b.x)&&std::isfinite(t.b.y)&&
           t.a.x>=8&&t.a.y>=8&&t.a.x<size.width-8&&t.a.y<size.height-8&&
           t.b.x>=8&&t.b.y>=8&&t.b.x<size.width-8&&t.b.y<size.height-8)
            clean.push_back(t);
    if(clean.size()<8)return out;
    std::vector<std::vector<size_t>> groups;
    const auto addWindow=[&](const cv::Rect2d& window) {
        std::vector<size_t> indices;
        for(size_t i=0;i<clean.size();++i)if(window.contains(clean[i].a))indices.push_back(i);
        if(indices.size()>=8)groups.push_back(std::move(indices));
    };
    addWindow({0,0,double(size.width),double(size.height)});
    for(int y=0;y<2;++y)for(int x=0;x<3;++x)
        addWindow({x*size.width*0.25,y*size.height*0.35,size.width*0.50,size.height*0.65});
    // At most twelve additional compact neighborhoods (one per coarse tile).
    const double radius=0.26*std::min(size.width,size.height);
    for(int y=0;y<3;++y)for(int x=0;x<4;++x){
        const cv::Rect2d tile(x*size.width/4.0,y*size.height/3.0,size.width/4.0,size.height/3.0);
        const cv::Point2d center(tile.x+tile.width/2,tile.y+tile.height/2);
        size_t anchor=clean.size();double nearest=std::numeric_limits<double>::infinity();
        for(size_t i=0;i<clean.size();++i)if(tile.contains(clean[i].a)){
            const double d=length(clean[i].a-center);
            if(d<nearest){nearest=d;anchor=i;}
        }
        if(anchor==clean.size())continue;
        std::vector<std::pair<double,size_t>> nearby;
        for(size_t i=0;i<clean.size();++i){
            const double d=length(clean[i].a-clean[anchor].a);
            if(d<=radius)nearby.emplace_back(d,i);
        }
        std::sort(nearby.begin(),nearby.end());
        std::vector<size_t> indices;
        for(size_t i=0;i<std::min<size_t>(24,nearby.size());++i)indices.push_back(nearby[i].second);
        if(indices.size()>=8)groups.push_back(std::move(indices));
    }
    double nearest=std::numeric_limits<double>::infinity();
    for(const auto& group:groups){
        std::vector<cv::Point2f> a,b;
        for(size_t i:group){a.emplace_back(float(clean[i].a.x),float(clean[i].a.y));
                            b.emplace_back(float(clean[i].b.x),float(clean[i].b.y));}
        cv::Mat mask;
        const cv::Mat A=cv::estimateAffinePartial2D(a,b,mask,cv::RANSAC,2.2,120,0.99,8);
        if(A.empty()||!cv::checkRange(A)||mask.total()!=a.size())continue;
        const double u=A.at<double>(0,0),v=A.at<double>(1,0);
        const double scale=std::hypot(u,v),g=scale-1;
        const double roll=std::abs(std::atan2(v,u))*180.0/CV_PI;
        if(roll>0.75||expected*g<0.035||std::abs(g)>1.2||g<=-0.85)continue;
        const double z=axial/g;
        if(!std::isfinite(z)||z<5||z>3000)continue;
        const double tx=A.at<double>(0,2),ty=A.at<double>(1,2);
        std::vector<cv::Point2d> support,outputPoints;
        double squared=0;
        for(size_t i=0;i<a.size();++i)if(mask.at<uchar>(int(i))){
            const cv::Point2d predicted{u*a[i].x-v*a[i].y+tx,v*a[i].x+u*a[i].y+ty};
            const double error=length(predicted-cv::Point2d(b[i]));
            if(error>2.2)continue;
            squared+=error*error;support.emplace_back(a[i]);outputPoints.emplace_back(b[i]);
        }
        out.inliers=std::max(out.inliers,int(support.size()));
        if(support.size()<7||support.size()*100<a.size()*68)continue;
        cv::Point2d meanA{},meanB{};
        for(size_t i=0;i<support.size();++i){meanA+=support[i];meanB+=outputPoints[i];}
        meanA*=1.0/support.size();meanB*=1.0/support.size();
        double xx=0,xy=0,yy=0;
        for(const auto& p:support){const auto d=p-meanA;xx+=d.x*d.x;xy+=d.x*d.y;yy+=d.y*d.y;}
        const double smallEigen=(xx+yy-std::hypot(xx-yy,2*xy))/(2*support.size());
        // True two-dimensional texture support, not just a diagonal line.
        if(smallEigen<64)continue;
        const double span=4*std::sqrt(smallEigen);
        const double rms=std::sqrt(squared/support.size());
        if(rms>1.65||std::abs(g)*span<3*std::max(0.5,rms))continue;
        // No epipole gate. Reject gross image shifts inconsistent with the
        // observed scale for a bounded mostly-axial camera translation.
        const double diagonal=std::hypot(double(size.width),double(size.height));
        if(length(meanB-meanA)>2*diagonal*std::abs(g)+4)continue;
        // Independent pair-length evidence. Inlier membership alone is not
        // enough: expansion/contraction must agree over many long pairs.
        // Bound the pair work for a whole-frame fit by sampling <=48 points.
        std::vector<double> changes;
        const size_t stride=std::max<size_t>(1,(support.size()+47)/48);
        for(size_t i=0;i<support.size();i+=stride)for(size_t j=i+stride;j<support.size();j+=stride){
            const double before=length(support[j]-support[i]);
            if(before<24)continue;
            const double after=length(outputPoints[j]-outputPoints[i]);
            changes.push_back(after/before-1);
        }
        if(changes.size()<12)continue;
        const double pairG=median(changes);
        int agree=0;
        for(double value:changes)if(expected*value>0&&
            std::abs(value-g)<=std::max(0.025,0.30*std::abs(g)))++agree;
        if(expected*pairG<=0||std::abs(pairG-g)>std::max(0.015,0.20*std::abs(g))||
           agree*100<int(changes.size())*70)continue;
        if(z<nearest){
            nearest=z;out.valid=true;out.reason="tracked_surface_only";
            out.depth=z;out.support=int(support.size());out.inliers=out.support;
            out.residualPx=rms;out.fitMethod="local_scale";
            out.supportedPoints=std::move(outputPoints);
        }
    }
    return out;
}

inline Result estimateMotion(const std::vector<Track>& tracks,cv::Size size,
                             double axial,double lateral) {
    auto out=estimateTracks(tracks,size,axial);
    out.lateral=lateral;
    if(out.valid||out.reason=="motion_direction_mismatch")return out;
    const auto local=estimateLocalScale(tracks,size,axial,lateral);
    if(local.valid)return local;
    if(local.inliers>out.inliers)out.inliers=local.inliers;
    return out;
}

struct IndexedTrack {size_t index;Track pair;};
inline std::vector<IndexedTrack> trackIndexed(const cv::Mat& a,const cv::Mat& b,
                                               const std::vector<cv::Point2f>& corners) {
    if(corners.empty()||a.empty()||b.empty()||a.size()!=b.size())return {};
    std::vector<cv::Point2f> forward,back;
    std::vector<uchar> ok1,ok2;std::vector<float> err1,err2;
    const cv::TermCriteria stop(cv::TermCriteria::COUNT|cv::TermCriteria::EPS,25,0.01);
    cv::calcOpticalFlowPyrLK(a,b,corners,forward,ok1,err1,{21,21},3,stop);
    // Avoid feeding invalid coordinates back into LK.
    for(size_t i=0;i<forward.size();++i)
        if(!ok1[i]||!std::isfinite(forward[i].x)||!std::isfinite(forward[i].y)){
            ok1[i]=0;forward[i]=corners[i];
        }
    cv::calcOpticalFlowPyrLK(b,a,forward,back,ok2,err2,{21,21},3,stop);
    std::vector<IndexedTrack> result;
    for(size_t i=0;i<corners.size();++i)
        if(ok1[i]&&ok2[i]&&err1[i]<=25&&err2[i]<=25&&cv::norm(back[i]-corners[i])<=1.2 &&
           forward[i].x>=8&&forward[i].y>=8&&forward[i].x<b.cols-8&&forward[i].y<b.rows-8)
            result.push_back({i,{cv::Point2d(corners[i]),cv::Point2d(forward[i])}});
    return result;
}
inline std::vector<Track> track(const cv::Mat& a,const cv::Mat& b,
                               const std::vector<cv::Point2f>& corners) {
    std::vector<Track> result;
    for(const auto& item:trackIndexed(a,b,corners))result.push_back(item.pair);
    return result;
}

inline cv::Mat sceneSignature(const cv::Mat& gray) {
    cv::Mat small;cv::resize(gray,small,{160,120},0,0,cv::INTER_AREA);
    return small;
}
inline bool similarScene(const cv::Mat& reference,const cv::Mat& current,
                         const std::vector<cv::Point2d>& points,cv::Size sourceSize) {
    if(reference.empty()||reference.size()!=current.size()||points.empty()||
       sourceSize.width<=0||sourceSize.height<=0)return false;
    // Tolerate small uniform exposure shifts, but not major texture changes.
    // This heuristic cannot certify that a static scene is obstacle-free.
    cv::Mat a,b,diff;
    reference.convertTo(a,CV_32F);current.convertTo(b,CV_32F);
    const double shift=cv::mean(b)[0]-cv::mean(a)[0];
    if(std::abs(shift)>18)return false;
    cv::absdiff(a,b-shift,diff);
    const auto acceptable=[](const cv::Mat& d) {
        cv::Mat changed;cv::compare(d,18.0,changed,cv::CMP_GT);
        return cv::mean(d)[0]<=6.5 && cv::countNonZero(changed)<=0.10*d.total();
    };
    if(!acceptable(diff))return false;
    // Check patches around the actual measurement support, not only global
    // similarity (a small changed object may not change the global average).
    for(const auto& p:points) {
        const int x=cvRound(p.x*current.cols/sourceSize.width);
        const int y=cvRound(p.y*current.rows/sourceSize.height);
        const cv::Rect region=cv::Rect(x-5,y-5,11,11)&cv::Rect(0,0,current.cols,current.rows);
        if(region.area()<25||!acceptable(diff(region)))return false;
    }
    return true;
}

class Estimator {
public:
    explicit Estimator(Config config={}):config_(config){}
    void invalidateLastMeasurement(){lastGood_.reset();holding_=false;}
    Result observe(const cv::Mat& gray,const std::optional<Pose>& pose) {
        Result out;
        if(!config_.valid){out.reason="invalid_motion_depth_config";return out;}
        if(!config_.enabled){out.reason="disabled";return out;}
        if(!pose){reset();out.reason="robot_pose_unavailable";return out;}
        if(gray.empty()||gray.type()!=CV_8UC1){reset();out.reason="invalid_image";return out;}
        try {
            if(previousPose_ && (pose->time<=previousPose_->time ||
                pose->time-previousPose_->time>400*ms ||
                pose->generation!=previousPose_->generation || previousGray_.size()!=gray.size()))
                reset();
            // Do not preserve a distance across a changed pose or feedback session.
            if(lastGood_ && (pose->generation!=lastGood_->pose.generation||
                norm(pose->xyz-lastGood_->pose.xyz)>2.5||angleDeg(*pose,lastGood_->pose)>0.30))
                invalidateLastMeasurement();
            const bool steady=pose->speed<=1.5;
            if(!steady || (stationaryAnchor_ &&
                (norm(pose->xyz-stationaryAnchor_->xyz)>0.65||angleDeg(*pose,*stationaryAnchor_)>0.18))) {
                if(holding_)invalidateLastMeasurement();
                stationaryAnchor_.reset();
            }
            if(steady&&!stationaryAnchor_)stationaryAnchor_=*pose;
            const bool stationary=stationaryAnchor_&&pose->time-stationaryAnchor_->time>=200*ms;

            // One adjacent-frame bidirectional LK pass, retaining stable IDs.
            // References contain coordinates + IDs, not old images to re-match.
            if(!previousGray_.empty()&&!features_.empty()){
                std::vector<cv::Point2f> old;
                for(const auto& f:features_)old.push_back(f.point);
                std::vector<Feature> next;
                for(const auto& item:trackIndexed(previousGray_,gray,old))
                    next.push_back({features_[item.index].id,cv::Point2f(item.pair.b)});
                features_=std::move(next);
            }
            previousGray_=gray.clone();
            previousPose_=*pose;
            if(features_.size()<90||pose->time-lastSeedTime_>=120*ms)
                seed(gray,pose->time);
            while(!refs_.empty()&&(pose->time<=refs_.front().pose.time ||
                pose->time-refs_.front().pose.time>1800*ms ||
                pose->generation!=refs_.front().pose.generation))refs_.pop_front();

            if(stationary&&lastGood_){
                if(similarScene(lastGood_->signature,sceneSignature(gray),
                                lastGood_->result.supportedPoints,gray.size())){
                    // Historical measurement is NOT valid current depth.
                    out=lastGood_->result;out.valid=false;out.held=true;
                    out.heldDepth=lastGood_->result.depth;
                    out.heldAgeMs=(pose->time-lastGood_->pose.time)/ms;
                    out.depth=0;out.reason="stationary_memory";out.supportedPoints.clear();
                    holding_=true;
                    rememberReference(*pose);
                    return out;
                }
                // Invalidate the old baseline as well when the scene changes.
                reset();out.reason="scene_changed_since_measurement";return out;
            }

            struct Candidate {const Reference* ref;Baseline d;double score;std::vector<Track> pairs;};
            std::vector<Candidate> candidates;
            for(const auto& r:refs_){
                const auto d=baseline(r.pose,*pose,config_);
                if(!d)continue;
                auto pairs=commonTracks(r.features,features_);
                if(pairs.size()<8)continue;
                // More surviving features and a moderate measured baseline
                // are preferable to blindly targeting 12 mm.
                const double score=std::abs(std::abs(d->axial)-10.0)+d->lateral+
                    2*d->uncertainty-0.045*std::min<size_t>(pairs.size(),100);
                candidates.push_back({&r,*d,score,std::move(pairs)});
            }
            std::sort(candidates.begin(),candidates.end(),
                [](const Candidate& a,const Candidate& b){return a.score<b.score;});
            if(!candidates.empty()){
                const auto started=std::chrono::steady_clock::now();
                int attempts=0;
                // Geometry-only retries reuse the SAME tracked points. Bound
                // attempts and CPU time; no extra LK calls or robot commands.
                for(const auto& candidate:candidates){
                    if(attempts>=3||(attempts>0&&std::chrono::steady_clock::now()-started>
                        std::chrono::milliseconds(35)))break;
                    ++attempts;
                    const auto& d=candidate.d;
                    auto estimate=estimateMotion(candidate.pairs,gray.size(),d.axial,d.lateral);
                    estimate.timingMm=d.uncertainty;
                    estimate.spanMs=(pose->time-candidate.ref->pose.time)/ms;
                    if(attempts==1||estimate.valid||
                       (out.reason!="motion_direction_mismatch"&&
                        (estimate.reason=="motion_direction_mismatch"||estimate.inliers>out.inliers)))
                        out=std::move(estimate);
                    if(out.valid)break;
                }
                out.referenceAttempts=attempts;
            } else if(!refs_.empty()){
                if(angleDeg(refs_.back().pose,*pose)>0.30)out.reason="rotation_or_axis_motion_required";
                else out.reason="waiting_for_axial_baseline";
            }
            if(features_.size()<8&&!out.valid)out.reason="insufficient_texture";
            if(out.valid){
                lastGood_=Measurement{*pose,out,sceneSignature(gray)};
                holding_=false;
            }
            rememberReference(*pose);
        } catch(const cv::Exception&) {
            reset();out={};out.reason="motion_depth_processing_error";
        }
        return out;
    }
private:
    struct Feature {quint64 id;cv::Point2f point;};
    struct Reference {Pose pose;std::vector<Feature> features;};
    struct Measurement {Pose pose;Result result;cv::Mat signature;};

    static std::vector<Track> commonTracks(const std::vector<Feature>& before,
                                           const std::vector<Feature>& after) {
        std::vector<Track> result;
        size_t i=0,j=0;
        // Both vectors remain ID-sorted across propagation and replenishment.
        while(i<before.size()&&j<after.size()){
            if(before[i].id<after[j].id)++i;
            else if(before[i].id>after[j].id)++j;
            else {result.push_back({cv::Point2d(before[i].point),cv::Point2d(after[j].point)});++i;++j;}
        }
        return result;
    }
    void seed(const cv::Mat& gray,qint64 time){
        lastSeedTime_=time;
        if(gray.cols<80||gray.rows<80)return;
        cv::Mat mask(gray.size(),CV_8UC1,cv::Scalar(0));
        mask(cv::Rect(8,8,gray.cols-16,gray.rows-16)).setTo(255);
        for(const auto& f:features_)
            cv::circle(mask,cv::Point(cvRound(f.point.x),cvRound(f.point.y)),9,cv::Scalar(0),cv::FILLED);
        // Distributed feature replenishment avoids all features clustering
        // on the same edge. Keep existing IDs and a hard global count cap.
        for(int y=0;y<3;++y)for(int x=0;x<4;++x){
            const int l=x*gray.cols/4,r=(x+1)*gray.cols/4;
            const int t=y*gray.rows/3,b=(y+1)*gray.rows/3;
            const cv::Rect region(l,t,r-l,b-t);
            int occupied=0;
            for(const auto& f:features_)if(f.point.x>=l&&f.point.x<r&&f.point.y>=t&&f.point.y<b)++occupied;
            const int want=std::min(18-occupied,240-int(features_.size()));
            if(want<=0)continue;
            std::vector<cv::Point2f> points;
            cv::goodFeaturesToTrack(gray(region),points,want,0.012,9.0,mask(region));
            for(auto point:points){
                point.x+=l;point.y+=t;
                features_.push_back({++nextId_,point});
                cv::circle(mask,cv::Point(cvRound(point.x),cvRound(point.y)),9,cv::Scalar(0),cv::FILLED);
            }
        }
    }
    void rememberReference(const Pose& pose) {
        if(features_.size()>=8&&(refs_.empty()||pose.time-refs_.back().pose.time>=100*ms)){
            refs_.push_back({pose,features_});
            while(refs_.size()>19)refs_.pop_front();
        }
    }
    void reset(){
        refs_.clear();features_.clear();previousGray_.release();previousPose_.reset();
        stationaryAnchor_.reset();invalidateLastMeasurement();lastSeedTime_=0;
    }
    Config config_;
    std::deque<Reference> refs_;
    std::vector<Feature> features_;
    cv::Mat previousGray_;
    std::optional<Pose> previousPose_,stationaryAnchor_;
    std::optional<Measurement> lastGood_;
    quint64 nextId_=0;
    qint64 lastSeedTime_=0;
    bool holding_=false;
};
} // namespace motion_depth
