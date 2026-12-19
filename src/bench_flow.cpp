// Use the actual preview estimator, then measure rendered output independently
// on a denser, higher-resolution fixed grid, not the estimator's corner set.
#include "frame_luma.hpp"

#include <chrono>
#include <array>

using Clock=std::chrono::steady_clock;
static double micros(Clock::time_point start) {
    return std::chrono::duration<double,std::micro>(Clock::now()-start).count();
}

struct Trial {
    std::vector<uint8_t> prev;
    cv::Mat gray, pending, degraded;
    int stress=0;
    unsigned frame=0;
    std::array<cv::Mat,4> outputs;
};

static Flow grid(const cv::Mat& a,const cv::Mat& b) {
    if (a.empty()) return {};
    std::vector<cv::Point2f> pts,to,back;
    for (int y=40;y<340;y+=40)
        for (int x=60;x<610;x+=40) pts.emplace_back(x,y);
    std::vector<uchar> ok,rev;
    std::vector<float> err,err2,dx,dy;
    auto crit=cv::TermCriteria(cv::TermCriteria::COUNT|cv::TermCriteria::EPS,18,.02);
    // Register the middle half at 1/4 size to seed large moves. Keep the
    // forward/backward check and reject weak solutions as before.
    cv::Mat smallA,smallB,corr;
    cv::resize(a,smallA,{160,90},0,0,cv::INTER_AREA);
    cv::resize(b,smallB,{160,90},0,0,cv::INTER_AREA);
    cv::matchTemplate(smallB,smallA({40,22,80,46}),corr,cv::TM_CCOEFF_NORMED);
    cv::Point best;
    double peak;
    cv::minMaxLoc(corr,nullptr,&peak,nullptr,&best);
    int flags=0,levels=3;
    if(peak>.60){
        flags=cv::OPTFLOW_USE_INITIAL_FLOW;
        levels=2;
        const cv::Point2f delta(4*(best.x-40),4*(best.y-22));
        for(auto p:pts) to.push_back(p+delta);
        for(auto p:pts) back.push_back(p);
    }
    cv::calcOpticalFlowPyrLK(a,b,pts,to,ok,err,{23,23},levels,crit,flags);
    cv::calcOpticalFlowPyrLK(b,a,to,back,rev,err2,{23,23},levels,crit,flags);
    for (size_t j=0;j<pts.size();++j) {
        if(!ok[j]||!rev[j]||err[j]>30||cv::norm(pts[j]-back[j])>1.5) continue;
        if(to[j].x<10 || to[j].x>629 || to[j].y<10 || to[j].y>349) continue;
        dx.push_back(to[j].x-pts[j].x);
        dy.push_back(to[j].y-pts[j].y);
    }
    if(dx.size()<16) return {};
    float x=median(dx),y=median(dy);
    int n=0;
    for(size_t j=0;j<dx.size();++j)
        if(std::hypot(dx[j]-x,dy[j]-y)<3+.20*std::hypot(x,y)) ++n;
    if(n<16 || n<.50*dx.size()) return {};
    return {n,x,y};
}

extern "C" Trial* create_trial(){
    cv::setNumThreads(1);
    return new Trial;
}
extern "C" void destroy_trial(Trial* t){ delete t; }

// Affect only the 160x90 motion estimator. The reference grid is always
// evaluated on untouched, independently decoded images from the same bag.
extern "C" void stress_mode(Trial* t,int mode){ t->stress=mode; }

extern "C" int measure(Trial* t, const unsigned char* data, int len, int reset, double* out){
    try {
        if(reset) t->prev.clear();
        std::vector<uint8_t> jpg(data,data+len);
        Flow flow;
        auto start=Clock::now();
        if(difference(jpg,t->prev,t->stress?nullptr:&flow)<-1) return 0;
        if(t->stress){
            if(t->prev.size()!=160*90) return 0;
            cv::Mat raw(90,160,CV_8U,t->prev.data()), input;
            if(t->stress==1){
                cv::GaussianBlur(raw,input,{13,13},2.4);
                input.convertTo(input,CV_8U,.16,107);
            }else if(t->stress==2){
                cv::blur(raw,input,{9,1});
            }else if(t->stress==3){
                cv::GaussianBlur(raw,input,{19,19},3.2);
                input.convertTo(input,CV_8U,.08,117);
            }else{
                // Bursts of directional smear between sharp frames.
                constexpr int widths[]={1,1,1,7,15,23,23,15,7,1};
                cv::blur(raw,input,{widths[t->frame++%10],1});
            }
            if(!reset) flow=global_flow(t->degraded,input);
            t->degraded=input;
        }
        out[0]=flow.count; out[1]=flow.dx; out[2]=flow.dy; out[3]=micros(start);
        auto *in=g_memory_input_stream_new_from_data(jpg.data(),jpg.size(),nullptr);
        auto *p=gdk_pixbuf_new_from_stream_at_scale(in,640,360,false,nullptr,nullptr);
        g_object_unref(in);
        if(!p) return 0;
        cv::Mat gray;
        try {
            int ch=gdk_pixbuf_get_n_channels(p);
            cv::Mat rgb(gdk_pixbuf_get_height(p),gdk_pixbuf_get_width(p),
                        CV_8UC(ch),gdk_pixbuf_get_pixels(p),gdk_pixbuf_get_rowstride(p));
            cv::cvtColor(rgb,gray,cv::COLOR_RGB2GRAY);
        } catch(...) {g_object_unref(p);throw;}
        g_object_unref(p);
        t->pending=gray;
        return gray.cols==640 && gray.rows==360;
    } catch (...) { return 0; }
}

// Freeze this image for scoring before measuring the following one.
extern "C" void select_image(Trial* t,int reset) {
    if(reset) for(auto& o:t->outputs)o.release();
    t->gray=t->pending;
}

extern "C" int rendered(Trial* t,int mode,double zoom,double x,double y,double* out){
    try {
        cv::Mat b;
        if(!mode) b=t->gray;
        else {
            cv::Matx23d m(zoom,0,320*(1-zoom)+4*x*zoom,0,zoom,180*(1-zoom)+4*y*zoom);
            cv::warpAffine(t->gray,b,m,t->gray.size(),cv::INTER_LINEAR);
        }
        Flow r=grid(t->outputs.at(mode),b);
        t->outputs.at(mode)=b;
        out[0]=r.count; out[1]=r.dx; out[2]=r.dy;
        return 1;
    } catch (...) {return 0;}
}
