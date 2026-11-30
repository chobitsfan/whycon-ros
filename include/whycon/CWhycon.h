#ifndef WHYCON__CWHYCON_H
#define WHYCON__CWHYCON_H

#include <vector>
#include <deque>
#include <stdlib.h>
#include <string>
#include <cmath>

// WhyCon/WhyCode libs
#include "whycon/CTimer.h"
#include "whycon/CCircleDetect.h"
#include "whycon/CTransformation.h"
#include "whycon/CNecklace.h"
#include "whycon/CRawImage.h"

namespace whycon
{

class CWhycon {

    public:

        int image_width_ = 640;         // default camera resolution
        int image_height_ = 480;        // default camera resolution
        float circle_diameter_;         // default black circle diameter [m];

        // marker detection variables
        bool identify_ = false;     // whether to identify ID
        int num_markers_;           // num of markers to track
        int num_found_ = 0;         // num of markers detected in the last step
        int num_static_ = 0;        // num of non-moving markers

        // marker identification
        int id_bits_;       // num of ID bits
        int id_samples_;    // num of samples to identify ID
        int hamming_dist_;  // hamming distance of ID code

        CWhycon();
        ~CWhycon();
        
        void init(float circle_diam, bool use_gui, int id_b, int id_s, int ham_dist, int markers, int img_w, int img_h);
        void setDrawing(bool draw_coords, bool draw_segments);
        void updateConfiguration(bool id, float diam, int markers, int size, double ict, double fct, double art, double cdtr, double cdta);
        void updateCameraInfo(std::vector<float> &intrinsic_mat, std::vector<float> &distortion_coeffs);
        void processImage(CRawImage *image, std::vector<SMarker> &whycon_detections);
        bool getDrawCoords();
        bool getDrawSegments();

    private:

        // GUI-related stuff
        bool use_gui_;          // whether use graphic interface
        bool draw_coords_;      // draw coordinates at the marker's positions
        bool draw_segments_;    // draw segmentation outcome
        int eval_time_;         // time required to detect the patterns

        CTransformation *trans_;    // transformation instance
        CNecklace *decoder_;        // instance to decode marker's ID

        std::deque<SMarker> current_marker_array_;      // array of currently detected markers
        std::deque<SMarker> last_marker_array_;         // array of previously detected markers
        std::deque<CCircleDetect*> detector_array_;     // array of detector instances for each marker
};

}

#endif
