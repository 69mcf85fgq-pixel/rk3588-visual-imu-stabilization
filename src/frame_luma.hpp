#pragma once
#include "flow.hpp"
#include <gdk-pixbuf/gdk-pixbuf.h>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

// Decode in memory, keep only the reduced luma plane for the next difference.
static double difference(const std::vector<uint8_t>& jpg, std::vector<uint8_t>& prev, Flow *flow) {
    auto *in = g_memory_input_stream_new_from_data(jpg.data(), jpg.size(), nullptr);
    auto *p = gdk_pixbuf_new_from_stream_at_scale(in,160,90,false,nullptr,nullptr);
    g_object_unref(in);
    if (!p) { prev.clear(); return -2; }
    std::vector<uint8_t> gray;
    gray.reserve(160*90);
    const int stride = gdk_pixbuf_get_rowstride(p), channels = gdk_pixbuf_get_n_channels(p);
    for (int y=0; y<gdk_pixbuf_get_height(p); ++y) {
        auto row = gdk_pixbuf_get_pixels(p) + stride*y;
        for (int x=0; x<gdk_pixbuf_get_width(p); ++x) {
            auto rgb = row + x*channels;
            gray.push_back((77*rgb[0]+150*rgb[1]+29*rgb[2]) >> 8);
        }
    }
    g_object_unref(p);
    double value = -1;
    if (gray.size()==prev.size() && !gray.empty()) {
        if (flow && gray.size()==160*90) {
            try {
                *flow=global_flow(cv::Mat(90,160,CV_8U,prev.data()),cv::Mat(90,160,CV_8U,gray.data()));
            } catch(const cv::Exception&) { *flow={}; }
        }
        double sum=0;
        for (size_t i=0;i<gray.size();++i) sum+=std::abs(gray[i]-prev[i]);
        value=sum/gray.size();
    }
    gray.swap(prev);
    return value;
}
