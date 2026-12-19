#include "v4l2_capture.hpp"
#include "frame_luma.hpp"

int main(int argc,char **argv) {
    if (argc!=4) return 2;
    int seconds=std::atoi(argv[2]);
    const bool live=std::strcmp(argv[2],"live")==0;
    if (!live && (seconds<2 || seconds>60)) return 2;
    cam::V4L2Capture camera;
    int height=std::atoi(argv[3]);
    if (height!=480 && height!=720) return 2;
    if (!camera.start(argv[1],height==480?640:1280,height,30)) return 3;
    std::printf("MODE,%u,%u,%u\n",camera.negotiated_width(),camera.negotiated_height(),camera.negotiated_fps());
    std::vector<uint8_t> jpeg;
    cv::setNumThreads(1);
    std::vector<uint8_t> prev;
    int64_t last_dq=0;
    cam::FrameMeta meta{};
    auto end=cam::now_monotonic_us()+seconds*1000000LL;
    unsigned valid=0;
    bool first=true;
    uint32_t previous=0;
    while(live || cam::now_monotonic_us()<end) {
        const int rc=camera.grab_frame(500,jpeg,meta);
        if (rc<0) return 4;
        if (rc!=1) continue;
        if (first) {
            first=false;
            end=cam::now_monotonic_us()+seconds*1000000LL;
        }
        const bool stale=meta.dequeue_ts_us-meta.driver_ts_us>100000;
        if (stale || meta.sequence!=previous+1) prev.clear();
        previous=meta.sequence;
        Flow flow;
        const auto dt=meta.dequeue_ts_us-last_dq;
        if (live && (dt<10000 || dt>160000)) prev.clear();
        double diff=difference(jpeg,prev,live?&flow:nullptr);
        last_dq=meta.dequeue_ts_us;
        if (stale) prev.clear();
        if (diff>=-1) ++valid;
        std::printf("FRAME,%u,%lld,%lld,%u,%.4f",meta.sequence,
                    (long long)meta.dequeue_ts_us,(long long)meta.driver_ts_us,meta.bytes_used,diff);
        if(live) std::printf(",%lld,%d,%.5f,%.5f",(long long)dt,flow.count,flow.dx,flow.dy);
        std::putchar('\n');
        if (live && std::fwrite(jpeg.data(),1,jpeg.size(),stdout)!=jpeg.size()) return 6;
        if (std::fflush(stdout)!=0) return 6;
    }
    return valid>=2 ? 0:5;
}
