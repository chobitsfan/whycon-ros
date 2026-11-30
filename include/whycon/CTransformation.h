/*
 * File name: CTransformation.h
 * Date:      2014
 * Author:   Tom Krajnik, Matias Nitsche
 * Description: Transforms detected ellipse position and dimensions to the camera-centric 3D coordinate frame. The method is described in Chapter 4 of the article [1]. 
 * Licence: if you use this class for your research, please cite [1]. 
 * References: [1] Krajnik, Nitsche et al.: A practical multirobot localization system. Journal of Intelligent and Robotic Systems, 2014.
 */

#ifndef WHYCON__CTRANSFORMATION_H
#define WHYCON__CTRANSFORMATION_H

#include <vector>
#include <opencv2/core.hpp>

#include "whycon/SStructDefs.h"

namespace whycon
{

class CTransformation
{
    public:
        /* circle diameter of the pattern */
        CTransformation(float circle_diam);

        ~CTransformation();

        /* update of intrinsic and distortion camera params */
        void updateCameraParams(const std::vector<float> &intri, const std::vector<float> &dist);

        /* calculate marker 3D coordinates in the camera coordinate system from the segment description provided by the CCircleDetector class, see 4.1-4.3 of [1] */
        SEllipseCenters calcSolutions(const SSegment segment);

        /* calculate orientation of marker */
        void calcOrientation(STrackedObject &obj);

        /* update circle diameter */
        void setCircleDiameter(const float circle_diam);

    private:
        /* image to canonical coords (unbarrel + focal center and length) */
        void transformXY(float &x,float &y);

        /* get back image coords from canonical coords */
        void reTransformXY(float &x, float &y, float &z);

        /* calculate quaternion from axis angle */
        void calcQuaternion(STrackedObject &obj);

        /* calculate RPY from quaternion */
        void calcEulerFromQuat(STrackedObject &obj);

        void normalize_quaternion(float &qx1, float &qy1, float &qz1, float &qw1);
        float quaternion_norm(float qx1, float qy1, float qz1, float qw1);
        void conjugate_quaternion(float qx1, float qy1, float qz1, float qw1, float &qx2, float &qy2, float &qz2, float &qw2);
        void hamilton_product(float qx1, float qy1, float qz1, float qw1, float qx2, float qy2, float qz2, float qw2, float &qx3, float &qy3, float &qz3, float &qw3);
        /* calculate the pattern 3D position from its ellipse characteristic equation, see 4.3 of [1] */
        SEllipseCenters calcEigen(const float *data);

        float circle_diameter_;     // outer circle diameter [m]

        cv::Mat intrinsic_mat_;         // camera intrinsic matrix
        cv::Mat distortion_coeffs_;     // camera distortion parameters
};

} // namespace whycon

#endif  // WHYCON__CTRANSFORMATION_H
