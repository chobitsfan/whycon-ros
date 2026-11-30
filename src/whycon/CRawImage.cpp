#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <algorithm>
#include <string>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "whycon/CRawImage.h"

namespace whycon
{

static const int FONT_FACE = cv::FONT_HERSHEY_SIMPLEX;
static const double FONT_SCALE = 0.5;

// white text with a black outline, so that it is readable on any background
static void drawText(cv::Mat &img, const std::string &text, cv::Point pos)
{
    cv::putText(img, text, pos, FONT_FACE, FONT_SCALE, cv::Scalar(0), 3, cv::LINE_AA);
    cv::putText(img, text, pos, FONT_FACE, FONT_SCALE, cv::Scalar(255), 1, cv::LINE_AA);
}

CRawImage::CRawImage(int width, int height) :
    width_(width),
    height_(height),
    size_(width * height)
{
    data_ = (unsigned char*) std::malloc(sizeof(unsigned char) * size_);
}

CRawImage::~CRawImage()
{
    std::free(data_);
}

void CRawImage::updateImage(const unsigned char* new_data, int width, int height)
{
    if(width_ != width || height_ != height)
    {
        std::fprintf(stderr, "Readjusting image format from %ix%i to %ix%i.\n", width_, height_, width, height);
        width_ = width;
        height_ = height;
        size_ = width * height;
        data_ = (unsigned char*) std::realloc(data_, sizeof(unsigned char) * size_);
    }
    std::memcpy(data_, new_data, size_);
}

void CRawImage::drawTimeStats(int eval_time, int num_markers)
{
    cv::Mat img(height_, width_, CV_8UC1, (void*)data_);
    char text[100];
    std::snprintf(text, sizeof(text), "Found %i markers in %.3f ms", num_markers, eval_time / 1000.0);

    int baseline = 0;
    cv::Size text_size = cv::getTextSize(text, FONT_FACE, FONT_SCALE, 1, &baseline);

    cv::rectangle(img, cv::Point(0, text_size.height + baseline), cv::Point(text_size.width, 0), cv::Scalar(0), cv::FILLED);
    drawText(img, text, cv::Point(0, text_size.height + 1));
}

void CRawImage::drawStats(SMarker &marker)
{
    cv::Mat img(height_, width_, CV_8UC1, (void*)data_);
    char text[2][100];
    std::snprintf(text[0], sizeof(text[0]), "%.3f %.3f %.3f", marker.obj.x, marker.obj.y, marker.obj.z);
    std::snprintf(text[1], sizeof(text[1]), "%02i %.3f %.3f %.3f", marker.seg.ID, marker.obj.roll, marker.obj.pitch, marker.obj.yaw);

    int baseline = 0;
    cv::Size size0 = cv::getTextSize(text[0], FONT_FACE, FONT_SCALE, 1, &baseline);
    cv::Size size1 = cv::getTextSize(text[1], FONT_FACE, FONT_SCALE, 1, &baseline);

    // two lines below the marker, shifted to stay inside of the image
    int x = std::max(0, std::min(marker.seg.minx - 30, width_ - std::max(size0.width, size1.width)));
    int y = std::min(marker.seg.maxy + size0.height + 2, height_ - size1.height - 5 - baseline);

    drawText(img, text[0], cv::Point(x, y));
    drawText(img, text[1], cv::Point(x, y + size1.height + 5));
}

}
