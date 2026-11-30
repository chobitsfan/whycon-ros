#ifndef WHYCON__CRAWIMAGE_H
#define WHYCON__CRAWIMAGE_H

#include "whycon/SStructDefs.h"

/**
@author Tom Krajnik
*/

namespace whycon
{

/* 8-bit single channel (mono8) image with tightly packed rows */
class CRawImage
{

public:

  CRawImage(int width, int height);

  ~CRawImage();

  void updateImage(const unsigned char* new_data, int width, int height);

  void drawTimeStats(int eval_time, int num_markers);

  void drawStats(SMarker &marker);

  int width_;      // image width
  int height_;     // image height
  int size_;       // image size = width * height

  unsigned char* data_;  // image buffer

private:

  // owns data_, not copyable
  CRawImage(const CRawImage&);
  CRawImage& operator=(const CRawImage&);
};

}

#endif
