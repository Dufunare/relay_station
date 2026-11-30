#include "../camera_observation.h"
#include "../motion_depth.h"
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
    // Motion-depth tests need no calibration, marker, device or robot command.
    using motion_depth::Track;
    const cv::Point2d focus(300,220);
    std::vector<Track> tracks;
    auto appendPatch=[&](int x0,int y0,double z,double dz){
        for(int y=0;y<4;++y)for(int x=0;x<4;++x){
            const cv::Point2d a(x0+18*x,y0+18*y);
            tracks.push_back({a,a+(a-focus)*(dz/z)});
        }
    };
    appendPatch(90,90,70,12);appendPatch(380,300,240,12);
    for(int i=0;i<4;++i)tracks.push_back({{120.0+20*i,320},{140.0+20*i,315}});
    auto depth=motion_depth::estimateMotion(tracks,{640,480},12,0);
    require(depth.valid&&std::abs(depth.depth-70)<1.5&&depth.support>=5,"nearest supported multi-depth patch");
    require(!depth.json().contains("gap_mm")&&depth.json().contains("depth_mm"),"optical depth mislabeled as clearance");
    require(!motion_depth::estimateTracks(tracks,{640,480},0).valid,"stationary/sideways depth invented");
    const auto wrongDirection=motion_depth::estimateMotion(tracks,{640,480},-12,0);
    require(!wrongDirection.valid&&wrongDirection.reason=="motion_direction_mismatch","wrong sign not diagnosed");
    // Realistic small tangential flow errors: fit must not require exact
    // subpixel convergence to one point.
    tracks.clear();appendPatch(90,90,100,12);appendPatch(380,300,240,12);
    for(size_t i=0;i<tracks.size();++i){
        const auto r=tracks[i].a-focus;
        const double n=motion_depth::length(r);
        const double error=(i%2?1.0:-1.0);
        tracks[i].b+=cv::Point2d(-r.y/n,r.x/n)*error;
    }
    depth=motion_depth::estimateMotion(tracks,{640,480},12,0);
    require(depth.valid&&std::abs(depth.depth-100)<12,"bounded noisy flow rejected");
    // A compact textured patch can have poorly conditioned global
    // epipolar lines but a strongly observable local scale.
    std::vector<Track> patch;
    for(int y=0;y<5;++y)for(int x=0;x<5;++x){
        const cv::Point2d a(80+x*14,80+y*14);
        patch.push_back({a,a+(a-focus)*0.15});
    }
    auto local=motion_depth::estimateLocalScale(patch,{640,480},12,0);
    require(local.valid&&std::abs(local.depth-80)<2&&local.fitMethod=="local_scale",
            "local scale failed without a globally distributed epipole");
    require(!motion_depth::estimateLocalScale(patch,{640,480},-12,0).valid,"local sign bypass");
    require(!motion_depth::estimateLocalScale(patch,{640,480},12,10).valid,"local lateral bypass");
    for(auto& t:patch)t.b=t.a+cv::Point2d(20,4);
    require(!motion_depth::estimateLocalScale(patch,{640,480},12,0).valid,"image shift invented depth");
    for(auto& t:patch)t.b=t.a;
    require(!motion_depth::estimateMotion(patch,{640,480},12,0).valid,"stationary image invented depth");
    tracks.clear();appendPatch(90,90,100,-12);appendPatch(380,300,250,-12);
    depth=motion_depth::estimateMotion(tracks,{640,480},-12,0);
    require(depth.valid&&std::abs(depth.depth-100)<1.5,"retreat sign/scale");
    // Independently exercise the global epipole on a well-distributed field.
    tracks.clear();
    for(int y=0;y<5;++y)for(int x=0;x<6;++x){
        const cv::Point2d a(90+80*x,80+75*y);
        tracks.push_back({a,a+(a-focus)*0.12});
    }
    depth=motion_depth::estimateTracks(tracks,{640,480},12);
    require(depth.valid&&depth.fitMethod=="epipole"&&std::abs(depth.depth-100)<1.5,
            "well-conditioned global epipole regression");
    motion_depth::Pose a,b;a.time=100*motion_depth::ms;b.time=500*motion_depth::ms;
    a.generation=b.generation=1;a.q=b.q={0,1,0,0}; // tool +Z points down
    b.xyz={0,0,-12};
    const auto baseline=motion_depth::baseline(a,b,{});
    require(baseline&&std::abs(baseline->axial-12)<1e-9,"actual TCP millimetres / mounted axis");
    b.xyz={12,0,0};require(!motion_depth::baseline(a,b,{}),"pure lateral movement accepted");
    b.xyz={0,0,-12};b.q={0,std::cos(0.01),0,std::sin(0.01)};
    require(!motion_depth::baseline(a,b,{}),"rotation accepted");
    b.q=a.q;b.generation=2;require(!motion_depth::baseline(a,b,{}),"cross-session baseline accepted");
    motion_depth::PoseHistory history;relay::RobotStateSnapshot feedback;
    feedback.valid=true;feedback.stateSeq=1;feedback.connectionGeneration=1;
    feedback.relayReceiveSteadyNs=100*motion_depth::ms;feedback.actualQuaternion={0,1,0,0};
    history.append(feedback);
    feedback.stateSeq=2;feedback.relayReceiveSteadyNs=120*motion_depth::ms;feedback.toolVectorActual[2]=-2;
    history.append(feedback);
    const auto interpolated=history.sample(105*motion_depth::ms,115*motion_depth::ms);
    require(interpolated&&std::abs(interpolated->xyz[2]+1)<1e-9,"pose timestamp interpolation");
    require(!history.sample(300*motion_depth::ms,310*motion_depth::ms),"stale feedback accepted");
    motion_depth::Estimator estimator;
    cv::Mat plain(480,640,CV_8UC1,cv::Scalar(127));
    require(!estimator.observe(plain,a).valid,"blank image depth invented");
    // Real optical-flow path with non-periodic texture and a known zoom.
    cv::Mat texture(480,640,CV_8UC1,cv::Scalar(60));
    cv::RNG rng(472);
    for(int i=0;i<170;++i){
        const cv::Point p(rng.uniform(60,580),rng.uniform(50,430));
        cv::rectangle(texture,cv::Rect(p.x,p.y,rng.uniform(4,12),rng.uniform(4,12)),
                      cv::Scalar(rng.uniform(90,255)),cv::FILLED);
    }
    cv::Mat zoom;
    cv::warpAffine(texture,zoom,cv::getRotationMatrix2D(cv::Point2f(320,240),0,1.12),
                   texture.size(),cv::INTER_LINEAR,cv::BORDER_CONSTANT,cv::Scalar(60));
    motion_depth::Estimator flowEstimator;
    require(!flowEstimator.observe(texture,a).valid,"first frame produced depth");
    b=a;b.time=a.time+300*motion_depth::ms;b.xyz={0,0,-12};
    depth=flowEstimator.observe(zoom,b);
    require(depth.valid&&std::abs(depth.depth-100)<12,"raw LK to measured metric depth");
    // At rest keep the last actual estimate as an explicitly historical
    // value, not a refreshed depth_mm. Continued camera/pose evidence is
    // required; a changed scene or resumed movement invalidates memory.
    for(int i=1;i<=8;++i){b.time+=100*motion_depth::ms;depth=flowEstimator.observe(zoom,b);}
    require(depth.held&&!depth.valid&&depth.heldAgeMs>0&&std::abs(depth.heldDepth-100)<12,
            "stationary memory missing");
    require(depth.json().contains("held_depth_mm")&&!depth.json().contains("depth_mm"),
            "stationary memory serialized as live depth");
    for(int i=0;i<25;++i){b.time+=100*motion_depth::ms;depth=flowEstimator.observe(zoom,b);}
    require(depth.held&&!depth.valid&&depth.heldAgeMs>1800,"memory expired with motion references");
    b.time+=100*motion_depth::ms;
    require(!flowEstimator.observe(plain,b).held,"changed scene retained memory");
    require(!flowEstimator.observe(zoom,std::nullopt).held,"missing pose retained memory");
    motion_depth::Estimator resumed;
    require(!resumed.observe(texture,a).valid,"first reference invalid");
    b=a;b.time+=300*motion_depth::ms;b.xyz={0,0,-12};
    require(resumed.observe(zoom,b).valid,"resume test source");
    for(int i=0;i<7;++i){b.time+=100*motion_depth::ms;depth=resumed.observe(zoom,b);}
    require(depth.held,"resume test memory");
    b.time+=100*motion_depth::ms;b.speed=8;b.xyz[2]-=3;
    require(!resumed.observe(zoom,b).held,"resumed motion retained held depth");
    // Local scale on a compact surface amid unrelated background flow.
    std::vector<Track> compact;
    for(int y=0;y<3;++y)for(int x=0;x<3;++x){
        const cv::Point2d p(90+22*x,90+22*y);
        compact.push_back({p,p+(p-focus)*0.12});
    }
    for(int i=0;i<40;++i){
        const cv::Point2d p(350+(i%8)*28,260+(i/8)*32);
        compact.push_back({p,p+cv::Point2d((i%3-1)*12,(i%4-2)*5)});
    }
    const auto compactDepth=motion_depth::estimateLocalScale(compact,{640,480},12,0);
    require(compactDepth.valid&&std::abs(compactDepth.depth-100)<5,"compact depth patch drowned by background");
    // Exercise sequential feature ID propagation on several small zooms.
    motion_depth::Estimator sequence;motion_depth::Pose s=a;s.speed=12;
    sequence.observe(texture,s);
    bool gotDepth=false;
    for(int i=1;i<=10;++i){
        cv::Mat frame;const double displacement=1.2*i;
        const double scale=112.0/(112.0-displacement);
        cv::warpAffine(texture,frame,cv::getRotationMatrix2D(cv::Point2f(320,240),0,scale),
                       texture.size(),cv::INTER_LINEAR,cv::BORDER_CONSTANT,cv::Scalar(60));
        s.time+=100*motion_depth::ms;s.xyz={0,0,-displacement};
        auto estimate=sequence.observe(frame,s);
        if(estimate.valid&&std::abs(estimate.depth-(112-displacement))<20)gotDepth=true;
    }
    require(gotDepth,"sequential feature tracking failed metric depth");
    std::cout<<"Motion depth: measured scale, multiple surfaces, retreat, rotation and stale rejection, pose interpolation, real optical flow passed\n";
    std::cout<<"Camera observation: metric scale, housing offset, tilted plane, warning, missing/invalid data, footprint and raw detector passed\n";
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}}
