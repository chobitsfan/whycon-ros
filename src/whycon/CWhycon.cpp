#include "whycon/CWhycon.h"

namespace whycon
{

bool CWhycon::getDrawCoords()
{
    return draw_coords_;
}

bool CWhycon::getDrawSegments()
{
    return draw_segments_;
}

void CWhycon::setDrawing(bool draw_coords, bool draw_segments)
{
    draw_coords_ = draw_coords;
    draw_segments_ = draw_segments;

    for(int i = 0; i < num_markers_; i++)
    {
        detector_array_[i]->setDraw(draw_segments_);
    }
}

void CWhycon::processImage(CRawImage *image, std::vector<SMarker> &whycon_detections)
{
    if(image_height_ != image->height_ || image_width_ != image->width_)
    {
        image_height_ = image->height_;
        image_width_ = image->width_;
    }

    // setup timers to assess system performance
    CTimer timer;
    num_found_ = num_static_ = 0;
    timer.reset();
    timer.start();

    // track the markers found in the last attempt
    for(int i = 0; i < num_markers_; i++)
    {
        if(current_marker_array_[i].valid)
        {
            last_marker_array_[i] = current_marker_array_[i];
            current_marker_array_[i] = detector_array_[i]->findSegment(image, last_marker_array_[i].seg);
        }
    }

    // search for untracked (not detected in the last frame) markers
    for(int i = 0; i < num_markers_; i++)
    {
        if(current_marker_array_[i].valid == false)
        {
            last_marker_array_[i].valid = false;
            last_marker_array_[i].seg.valid = false;
            current_marker_array_[i] = detector_array_[i]->findSegment(image, last_marker_array_[i].seg);
        }
        if(current_marker_array_[i].seg.valid == false) break;  //does not make sense to search for more patterns if the last one was not found
    }

    for(int i = 0; i < num_markers_; i++)
    {
        if(current_marker_array_[i].valid)
        {
            if(identify_ && current_marker_array_[i].seg.ID <= -1)
            {
                current_marker_array_[i].seg.angle = last_marker_array_[i].seg.angle;
                current_marker_array_[i].seg.ID = last_marker_array_[i].seg.ID;
            }
            num_found_++;
            if(current_marker_array_[i].seg.x == last_marker_array_[i].seg.x) num_static_++;
        }
    }

    eval_time_ = timer.getTime();

    for(int i = 0; i < num_markers_; i++)
    {
        if(current_marker_array_[i].valid)
        {
            whycon_detections.push_back(current_marker_array_[i]);
        }
    }

    // draw stuff on the GUI
    if(use_gui_)
    {
        image->drawTimeStats(eval_time_, num_found_);

        for(int i = 0; i < num_markers_ && draw_coords_; i++)
        {
            if(current_marker_array_[i].valid)
            {
                image->drawStats(current_marker_array_[i]);
            }
        }
    }
}

// cleaning up
CWhycon::~CWhycon()
{
    delete trans_;
    delete decoder_;
    for(int i = 0; i < num_markers_; i++) delete detector_array_[i];
}

CWhycon::CWhycon() :
    draw_coords_(true)
    , draw_segments_(false)
{
}

void CWhycon::updateConfiguration(bool id, float diam, int markers, int size, double ict, double fct, double art, double cdtr, double cdta)
{
    identify_ = id;

    trans_->setCircleDiameter(diam);

    if(num_markers_ != markers)
    {
        current_marker_array_.resize(markers);
        last_marker_array_.resize(markers);

        if(num_markers_ < markers)
        {
            for(int i = num_markers_; i < markers; i++)
                detector_array_.push_back(new CCircleDetect(image_width_, image_height_, identify_, id_bits_, id_samples_, draw_segments_, trans_, decoder_));
        }
        else
        {
            for(int i = num_markers_; i > markers; i--) delete detector_array_[i - 1];
            detector_array_.resize(markers);
        }
    }

    num_markers_ = markers;

    for(int i = 0; i < num_markers_; i++) detector_array_[i]->reconfigure(ict, fct, art, cdtr, cdta, id, size);
}

void CWhycon::updateCameraInfo(std::vector<float> &intrinsic_mat, std::vector<float> &distortion_coeffs)
{
    trans_->updateCameraParams(intrinsic_mat, distortion_coeffs);
}

void CWhycon::init(float circle_diam, bool use_gui, int id_b, int id_s, int ham_dist, int markers, int img_w, int img_h)
{
    circle_diameter_ = circle_diam;
    use_gui_ = use_gui;
    id_bits_ = id_b;
    id_samples_ = id_s;
    hamming_dist_ = ham_dist;
    num_markers_ = markers;
    image_width_ = img_w;
    image_height_ = img_h;

    current_marker_array_.resize(num_markers_);
    last_marker_array_.resize(num_markers_);

    trans_ = new CTransformation(circle_diameter_);
    decoder_ = new CNecklace(id_bits_, id_samples_, hamming_dist_);

    // initialize the circle detectors - each circle has its own detector instance
    detector_array_.resize(num_markers_);
    for(int i = 0; i < num_markers_; i++)
        detector_array_[i] = new CCircleDetect(image_width_, image_height_, identify_, id_bits_, id_samples_, draw_segments_, trans_, decoder_);

}

}
