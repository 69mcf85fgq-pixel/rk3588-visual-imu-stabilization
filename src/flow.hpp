#pragma once
#include <opencv2/video/tracking.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <vector>

struct Flow {
    int count=0;
    float dx=0,dy=0;
};

inline float median(std::vector<float> v){
    auto mid=v.begin()+v.size()/2;
    std::nth_element(v.begin(),mid,v.end());
    return *mid;
}

// Signed pixel displacement in the 160 x 90 analysis plane (right/down positive).
inline Flow global_flow(const cv::Mat &a,const cv::Mat &b){
    if(a.empty() || b.size()!=a.size()) return {};
    std::vector<cv::Point2f> pts,to,back;
    cv::goodFeaturesToTrack(a,pts,80,.016,8);
    if(pts.size()<8) return {};
    std::vector<uchar> ok,reverse;
    std::vector<float> err,reverseErr;
    const auto criteria=cv::TermCriteria(cv::TermCriteria::COUNT|cv::TermCriteria::EPS,14,.03);
    cv::calcOpticalFlowPyrLK(a,b,pts,to,ok,err,{15,15},2,criteria);
    cv::calcOpticalFlowPyrLK(b,a,to,back,reverse,reverseErr,{15,15},2,criteria);
    std::vector<float> xs,ys;
    std::vector<int> quadrants;
    for(size_t i=0;i<pts.size();i++){
        if(!ok[i]||!reverse[i]||err[i]>28||cv::norm(pts[i]-back[i])>1.1) continue;
        if(to[i].x<0||to[i].x>=b.cols||to[i].y<0||to[i].y>=b.rows) continue;
        auto d=to[i]-pts[i];
        xs.push_back(d.x);ys.push_back(d.y);
        quadrants.push_back(int(pts[i].x>=a.cols*.5)+2*int(pts[i].y>=a.rows*.5));
    }
    if(xs.size()<8) return {};
    const float dx=median(xs),dy=median(ys);
    const float radius=1.2f+.28f*std::hypot(dx,dy);
    int mask=0,n=0;
    for(size_t i=0;i<xs.size();i++){
        if(std::hypot(xs[i]-dx,ys[i]-dy)>radius) continue;
        mask|=1<<quadrants[i];
        ++n;
    }
    if(n<8 || n<.55*xs.size() || __builtin_popcount(mask)<3) return {};
    return {n,dx,dy};
}
