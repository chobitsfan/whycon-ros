#include <cstdlib>
#include <cstdio>
#include <cstring>

#include "whycon/CRawImage.h"

namespace whycon
{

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

}
