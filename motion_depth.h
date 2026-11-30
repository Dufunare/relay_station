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
    bool valid=false;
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
    const double radius=0.20*std::min(size.width,size.height);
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

// Complementary local model for mostly axial motion. A small patch at
// approximately common depth obeys p2 = s R p1 + t, s-1 = axial/Z2.
// Pairwise distances cancel the image translation and do not require
// a globally well-conditioned epipole. Small fitted roll is allowed only
// within the independent robot-pose rotation gate. This is still a sparse,
// static-scene approximation, not general depth or clearance measurement.
inline Result estimateLocalScale(const std::vector<Track>& tracks,cv::Size size,
                                 double axial,double lateral) {
    Result out;out.axial=axial;out.lateral=lateral;out.tracks=int(tracks.size());
    out.reason="local_scale_unreliable";
    if(!std::isfinite(axial)||!std::isfinite(lateral)||std::abs(axial)<4||
       std::abs(axial)>40||lateral>0.30*std::abs(axial)||tracks.size()<12||
       size.width<80||size.height<80)return out;
    const double expected=axial>0?1:-1;
    // Whole frame plus six overlapping windows. Bounded work and support
    // checks avoid selecting a single anomalously close feature.
    std::vector<cv::Rect2d> windows{{0,0,double(size.width),double(size.height)}};
    for(int y=0;y<2;++y)for(int x=0;x<3;++x)
        windows.emplace_back(x*size.width*0.25,y*size.height*0.35,
                             size.width*0.50,size.height*0.65);
    double nearest=std::numeric_limits<double>::infinity();
    for(const auto& window:windows){
        std::vector<cv::Point2f> a,b;
        for(const auto& t:tracks){
            if(!std::isfinite(t.a.x)||!std::isfinite(t.a.y)||
               !std::isfinite(t.b.x)||!std::isfinite(t.b.y)||
               !window.contains(t.a)||t.b.x<8||t.b.y<8||
               t.b.x>=size.width-8||t.b.y>=size.height-8)continue;
            a.emplace_back(float(t.a.x),float(t.a.y));
            b.emplace_back(float(t.b.x),float(t.b.y));
        }
        if(a.size()<12)continue;
        cv::Mat mask;
        const cv::Mat A=cv::estimateAffinePartial2D(a,b,mask,cv::RANSAC,2.0,160,0.99,10);
        if(A.empty()||!cv::checkRange(A)||mask.total()!=a.size())continue;
        const double u=A.at<double>(0,0),v=A.at<double>(1,0);
        const double scale=std::hypot(u,v),g=scale-1;
        const double roll=std::abs(std::atan2(v,u))*180.0/CV_PI;
        if(roll>0.55||expected*g<0.04||std::abs(g)>1.2||g<=-0.85)continue;
        const double z=axial/g;
        if(!std::isfinite(z)||z<5||z>3000)continue;
        // Reject strong unrelated image translation. For this mostly
        // axial case a similarity's fixed point should be near the image.
        const double tx=A.at<double>(0,2),ty=A.at<double>(1,2);
        const double det=(1-u)*(1-u)+v*v;
        if(det<1e-6)continue;
        const cv::Point2d focus{((1-u)*tx-v*ty)/det,(v*tx+(1-u)*ty)/det};
        if(focus.x<-0.5*size.width||focus.x>1.5*size.width||
           focus.y<-0.5*size.height||focus.y>1.5*size.height)continue;
        std::vector<cv::Point2f> support;
        std::vector<cv::Point2d> outputPoints;
        double squared=0;
        for(size_t i=0;i<a.size();++i)if(mask.at<uchar>(int(i))){
            const cv::Point2d predicted{u*a[i].x-v*a[i].y+tx,v*a[i].x+u*a[i].y+ty};
            const double error=length(predicted-cv::Point2d(b[i]));
            if(error>2.0)continue;
            squared+=error*error;support.push_back(a[i]);outputPoints.emplace_back(b[i]);
        }
        if(support.size()<10||support.size()*100<a.size()*75)continue;
        const auto bounds=cv::boundingRect(support);
        if(bounds.width<35||bounds.height<35)continue;
        const double rms=std::sqrt(squared/support.size());
        const double span=std::min(bounds.width,bounds.height);
        // Scale must be observable along BOTH image axes, and larger
        // than fit noise. Reject translation-only/low-texture patches.
        if(rms>1.5||std::abs(g)*span<3*std::max(0.5,rms))continue;
        if(z<nearest){
            nearest=z;out.valid=true;out.reason="tracked_surface_only";
            out.depth=z;out.support=int(support.size());out.inliers=out.support;
            out.residualPx=rms;out.fitMethod="local_scale";out.focus=focus;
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
    return out;
}

inline std::vector<Track> track(const cv::Mat& a,const cv::Mat& b,
                               const std::vector<cv::Point2f>& corners) {
    if(corners.size()<12||a.empty()||b.empty()||a.size()!=b.size())return {};
    std::vector<cv::Point2f> forward,back;
    std::vector<uchar> ok1,ok2;std::vector<float> err1,err2;
    const cv::TermCriteria stop(cv::TermCriteria::COUNT|cv::TermCriteria::EPS,25,0.01);
    cv::calcOpticalFlowPyrLK(a,b,corners,forward,ok1,err1,{21,21},3,stop);
    cv::calcOpticalFlowPyrLK(b,a,forward,back,ok2,err2,{21,21},3,stop);
    std::vector<Track> result;
    for(size_t i=0;i<corners.size();++i)
        if(ok1[i]&&ok2[i]&&err1[i]<=25&&err2[i]<=25&&cv::norm(back[i]-corners[i])<=1.2)
            result.push_back({cv::Point2d(corners[i]),cv::Point2d(forward[i])});
    return result;
}

class Estimator {
public:
    explicit Estimator(Config config={}):config_(config){}
    Result observe(const cv::Mat& gray,const std::optional<Pose>& pose) {
        Result out;
        if(!config_.valid){out.reason="invalid_motion_depth_config";return out;}
        if(!config_.enabled){out.reason="disabled";return out;}
        if(!pose){refs_.clear();out.reason="robot_pose_unavailable";return out;}
        if(gray.empty()||gray.type()!=CV_8UC1){refs_.clear();out.reason="invalid_image";return out;}
        try {
            while(!refs_.empty()&&(pose->time<=refs_.front().pose.time ||
                pose->time-refs_.front().pose.time>1800*ms ||
                pose->generation!=refs_.front().pose.generation ||
                gray.size()!=refs_.front().gray.size()))refs_.pop_front();
            struct Candidate {const Reference* ref;Baseline d;double score;};
            std::vector<Candidate> candidates;
            for(const auto& r:refs_)if(r.corners.size()>=12){
                const auto d=baseline(r.pose,*pose,config_);
                if(!d)continue;
                const double s=std::abs(std::abs(d->axial)-12.0)+d->lateral+2*d->uncertainty;
                candidates.push_back({&r,*d,s});
            }
            std::sort(candidates.begin(),candidates.end(),
                [](const Candidate& a,const Candidate& b){return a.score<b.score;});
            if(!candidates.empty()){
                const auto started=std::chrono::steady_clock::now();
                int attempts=0;
                // Try at most two different references, only within a soft
                // CPU budget. No additional robot reads or motion requests.
                for(const auto& candidate:candidates){
                    if(attempts>=2|| (attempts>0&&std::chrono::steady_clock::now()-started>
                        std::chrono::milliseconds(40)))break;
                    ++attempts;
                    const auto& d=candidate.d;
                    auto estimate=estimateMotion(track(candidate.ref->gray,gray,candidate.ref->corners),
                                                 gray.size(),d.axial,d.lateral);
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
            // Never use a previous valid number as a new observation.
            // While stationary, an earlier reference can still support a
            // freshly tracked measurement, but is retired within 1.8 s.
            if(refs_.empty()||pose->time-refs_.back().pose.time>=150*ms){
                Reference r;r.pose=*pose;r.gray=gray.clone();
                cv::Mat mask(gray.size(),CV_8UC1,cv::Scalar(0));
                const int mx=std::max(8,gray.cols/12),my=std::max(8,gray.rows/12);
                if(gray.cols>2*mx&&gray.rows>2*my)
                    mask(cv::Rect(mx,my,gray.cols-2*mx,gray.rows-2*my)).setTo(255);
                cv::goodFeaturesToTrack(gray,r.corners,140,0.015,9.0,mask);
                if(r.corners.size()>=12)refs_.push_back(std::move(r));
                else if(!out.valid)out.reason="insufficient_texture";
                while(refs_.size()>12)refs_.pop_front();
            }
        } catch(const cv::Exception&) {
            refs_.clear();out={};out.reason="motion_depth_processing_error";
        }
        return out;
    }
private:
    struct Reference {Pose pose;cv::Mat gray;std::vector<cv::Point2f> corners;};
    Config config_;
    std::deque<Reference> refs_;
};
} // namespace motion_depth
