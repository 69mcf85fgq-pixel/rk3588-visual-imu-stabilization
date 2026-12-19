#include "flow.hpp"
#include <cassert>
#include <cstdio>
int main(){
    cv::setNumThreads(1);
    cv::Mat a(90,160,CV_8U),b;
    cv::RNG rnd(141);
    rnd.fill(a,cv::RNG::UNIFORM,30,210);
    cv::GaussianBlur(a,a,{5,5},1);
    for(double x:{-5.,0.,3.5}){
        cv::Mat mat=(cv::Mat_<double>(2,3)<<1,0,x,0,1,2.);
        cv::warpAffine(a,b,mat,a.size(),cv::INTER_LINEAR,cv::BORDER_REFLECT);
        auto f=global_flow(a,b);
        std::printf("flow: dx=%.2f dy=%.2f n=%d\n",f.dx,f.dy,f.count);
        assert(f.count>=8 && std::abs(f.dx-x)<.25 && std::abs(f.dy-2)<.25);
    }
    b=a+12;
    auto f=global_flow(a,b);
    assert(f.count==0 || std::hypot(f.dx,f.dy)<.3);
    cv::Mat flat(90,160,CV_8U,cv::Scalar(60));
    assert(global_flow(flat,flat).count==0);
    cv::Mat patch=flat.clone();
    a(cv::Rect(0,0,60,36)).copyTo(patch(cv::Rect(0,0,60,36)));
    assert(global_flow(patch,patch).count==0);
}
