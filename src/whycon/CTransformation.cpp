/*
 * File name: CTransformation.h
 * Date:      2014
 * Author:   Tom Krajnik, Matias Nitsche
 * Description: Transforms detected ellipse position and dimensions to the camera-centric 3D coordinate frame. The method is described in Chapter 4 of the article [1].
 * Licence: if you use this class for your research, please cite [1].
 * References: [1] Krajnik, Nitsche et al.: A practical multirobot localization system. Journal of Intelligent and Robotic Systems, 2014.
 */

#include <cstdio>
#include <cmath>
#include <algorithm>

#include "whycon/CTransformation.h"

namespace whycon
{

/* scale the vector to unit length, zero vector stays zero */
static void normalizeVec(float v[3])
{
    const double norm = std::sqrt((double)v[0] * v[0] + (double)v[1] * v[1] + (double)v[2] * v[2]);
    for(int i = 0; i < 3; i++)
        v[i] = norm > 1e-15 ? v[i] / norm : 0;
}

/* eigenvalues (descending) and eigenvectors (rows of vec) of a symmetric 3x3 matrix, Jacobi method */
static void eigenSymmetric(const float *data, float val[3], float vec[3][3])
{
    double a[3][3];
    double v[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};     // eigenvectors in columns
    for(int i = 0; i < 9; i++)
        a[i / 3][i % 3] = data[i];

    for(int sweep = 0; sweep < 30; sweep++)
    {
        const double off = a[0][1] * a[0][1] + a[0][2] * a[0][2] + a[1][2] * a[1][2];
        const double diag = a[0][0] * a[0][0] + a[1][1] * a[1][1] + a[2][2] * a[2][2];
        if(off <= 1e-32 * diag)
            break;

        for(int p = 0; p < 2; p++)
        {
            for(int q = p + 1; q < 3; q++)
            {
                if(a[p][q] == 0)
                    continue;

                // rotation which zeroes a[p][q]
                const double theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
                const double t = (theta >= 0 ? 1.0 : -1.0) / (std::fabs(theta) + std::sqrt(theta * theta + 1.0));
                const double c = 1.0 / std::sqrt(t * t + 1.0);
                const double s = t * c;

                for(int k = 0; k < 3; k++)
                {
                    const double akp = a[k][p], akq = a[k][q];
                    a[k][p] = c * akp - s * akq;
                    a[k][q] = s * akp + c * akq;
                }
                for(int k = 0; k < 3; k++)
                {
                    const double apk = a[p][k], aqk = a[q][k];
                    a[p][k] = c * apk - s * aqk;
                    a[q][k] = s * apk + c * aqk;
                }
                for(int k = 0; k < 3; k++)
                {
                    const double vkp = v[k][p], vkq = v[k][q];
                    v[k][p] = c * vkp - s * vkq;
                    v[k][q] = s * vkp + c * vkq;
                }
            }
        }
    }

    int order[3] = {0, 1, 2};
    if(a[order[0]][order[0]] < a[order[1]][order[1]]) std::swap(order[0], order[1]);
    if(a[order[1]][order[1]] < a[order[2]][order[2]]) std::swap(order[1], order[2]);
    if(a[order[0]][order[0]] < a[order[1]][order[1]]) std::swap(order[0], order[1]);

    for(int i = 0; i < 3; i++)
    {
        val[i] = a[order[i]][order[i]];
        for(int k = 0; k < 3; k++)
            vec[i][k] = v[k][order[i]];
    }
}

CTransformation::CTransformation(float circle_diam) :
    circle_diameter_(circle_diam)
    , fx_(1), fy_(1), cx_(0), cy_(0)
    , dist_()
{
}

CTransformation::~CTransformation()
{
}

void CTransformation::setCircleDiameter(const float circle_diam)
{
    circle_diameter_ = circle_diam;
}

void CTransformation::updateCameraParams(const std::vector<float> &intri, const std::vector<float> &dist)
{
    for(int i = 0; i < 5; i++)
        dist_[i] = dist[i];

    fx_ = intri[0];
    cx_ = intri[2];
    fy_ = intri[4];
    cy_ = intri[5];
}

void CTransformation::reTransformXY(float &x, float &y, float &z)
{
    const double iz = z != 0 ? 1.0 / z : 1.0;
    const double xn = x * iz;
    const double yn = y * iz;

    // "plumb bob" distortion model
    const double k1 = dist_[0], k2 = dist_[1], p1 = dist_[2], p2 = dist_[3], k3 = dist_[4];
    const double r2 = xn * xn + yn * yn;
    const double radial = 1.0 + ((k3 * r2 + k2) * r2 + k1) * r2;
    const double xd = xn * radial + 2.0 * p1 * xn * yn + p2 * (r2 + 2.0 * xn * xn);
    const double yd = yn * radial + p1 * (r2 + 2.0 * yn * yn) + 2.0 * p2 * xn * yn;

    x = xd * fx_ + cx_;
    y = yd * fy_ + cy_;
    z = 0;
}

void CTransformation::transformXY(float &x, float &y)
{
    const double k1 = dist_[0], k2 = dist_[1], p1 = dist_[2], p2 = dist_[3], k3 = dist_[4];
    const double xd = (x - (double)cx_) / fx_;
    const double yd = (y - (double)cy_) / fy_;
    double xn = xd;
    double yn = yd;

    // inverse of the distortion by fixed-point iteration
    for(int i = 0; i < 5; i++)
    {
        const double r2 = xn * xn + yn * yn;
        const double inv_radial = 1.0 / (1.0 + ((k3 * r2 + k2) * r2 + k1) * r2);
        if(inv_radial < 0)
        {
            // too far from the image centre for the model, leave the point distorted
            xn = xd;
            yn = yd;
            break;
        }
        const double dx = 2.0 * p1 * xn * yn + p2 * (r2 + 2.0 * xn * xn);
        const double dy = p1 * (r2 + 2.0 * yn * yn) + 2.0 * p2 * xn * yn;
        xn = (xd - dx) * inv_radial;
        yn = (yd - dy) * inv_radial;
    }

    x = xn;
    y = yn;
}

SEllipseCenters CTransformation::calcEigen(const float *data)
{
    SEllipseCenters result = SEllipseCenters();
    float val[3];
    float vec[3][3];

    eigenSymmetric(data, val, vec);

    // eigenvalues
    float L0 = val[0];
    float L1 = val[1];
    float L2 = val[2];

    // eigenvectors
    int V0 = 0;
    int V2 = 2;

    // partial calculation
    float c0 = std::sqrt((L0 - L1) / (L0 - L2));
    float c0x = c0 * vec[V0][0];
    float c0y = c0 * vec[V0][1];
    float c0z = c0 * vec[V0][2];
    float c1 = std::sqrt((L1 - L2) / (L0 - L2));
    float c1x = c1 * vec[V2][0];
    float c1y = c1 * vec[V2][1];
    float c1z = c1 * vec[V2][2];
    float c2 = circle_diameter_ / std::sqrt(-L0 * L2) / 2.0;

    // sign arrays
    static float s0[8] = {1.0, 1.0, 1.0, 1.0, -1.0, -1.0, -1.0, -1.0};
    static float s1[8] = {1.0, 1.0, -1.0, -1.0, 1.0, 1.0, -1.0, -1.0};
    static float s2[8] = {1.0, -1.0, 1.0, -1.0, 1.0, -1.0, 1.0, -1.0};

    float n0, n1, n2, t0, t1, t2;
    int idx = 0;

    // solving for all solutions
    for(int i = 0; i < 8; i++)
    {
        n2 = s0[i] * c0z + s1[i] * c1z;
        t2 = s2[i] * c2 * (s0[i] * L2 * c0z + s1[i] * L0 * c1z);

        // restrictions on orientations
        if(n2 > 0 && t2 > 0 && idx < 2)
        {
            n0 = s0[i] * c0x + s1[i] * c1x;
            n1 = s0[i] * c0y + s1[i] * c1y;

            t0 = s2[i] * c2 * (s0[i] * L2 * c0x + s1[i] * L0 * c1x);
            t1 = s2[i] * c2 * (s0[i] * L2 * c0y + s1[i] * L0 * c1y);

            result.n[idx][0] = n0;
            result.n[idx][1] = n1;
            result.n[idx][2] = n2;

            /* image coords -> camera coords
                   t2  ~  z -> x
                  -t0  ~ -x -> y
                  -t1  ~ -y -> z */
            result.t[idx][0] = t2;
            result.t[idx][1] = -t0;
            result.t[idx][2] = -t1;

            reTransformXY(t0, t1, t2);
            result.u[idx] = t0;
            result.v[idx] = t1;

            idx++;

            // std::printf("calcEigen %d %.3f %.3f %.3f \t %.3f %.3f %.3f\n", idx - 1, t0, t1, t2, n0, n1, n2);
        }
    }

    return result;
}

SEllipseCenters CTransformation::calcSolutions(const SSegment segment)
{
    float x, y, x1, x2, y1, y2, major, minor, v0, v1;

    /* transformation to the canonical camera coordinates, see 4.1 of [1] */
    x = segment.x;
    y = segment.y;
    transformXY(x, y);

    // major axis
    // vertices in image coords
    x1 = segment.x + segment.v0 * segment.m0 * 2.0;
    x2 = segment.x - segment.v0 * segment.m0 * 2.0;
    y1 = segment.y + segment.v1 * segment.m0 * 2.0;
    y2 = segment.y - segment.v1 * segment.m0 * 2.0;
    // vertices in canonical camera coords
    transformXY(x1, y1);
    transformXY(x2, y2);
    // semiaxes length
    major = std::sqrt((x1 - x2) * (x1 - x2) + (y1 - y2) * (y1 - y2)) / 2.0;
    v0 = (x2 - x1) / major / 2.0;
    v1 = (y2 - y1) / major / 2.0;
    // std::printf("AAA: %f %f\n", std::sqrt((x - x1) * (x - x1) + (y - y1) * (y - y1)) - sqrt((x - x2) * (x - x2) + (y - y2) * (y - y2)), major);

    // the minor axis
    // vertices in image coords
    x1 = segment.x + segment.v1 * segment.m1 * 2.0;
    x2 = segment.x - segment.v1 * segment.m1 * 2.0;
    y1 = segment.y - segment.v0 * segment.m1 * 2.0;
    y2 = segment.y + segment.v0 * segment.m1 * 2.0;
    // vertices in canonical camera coords
    transformXY(x1, y1);
    transformXY(x2, y2);
    // minor axis length
    minor = std::sqrt((x1 - x2) * (x1 - x2) + (y1 - y2) * (y1 - y2)) / 2.0;
    // std::printf("BBB: %f %f\n", std::sqrt((x - x1) * (x - x1) + (y - y1) * (y - y1)) - sqrt((x - x2) * (x - x2) + (y - y2) * (y - y2)), minor);

    /* construct the ellipse characteristic equation, see 4.2 of [1], prepare coefs for Eq */
    float a, b, c, d, e, f;
    a = v0 * v0 / (major * major) + v1 * v1 / (minor * minor);
    b = v0 * v1 * (1.0 / (major * major) - 1.0 / (minor * minor));
    c = v0 * v0 / (minor * minor) + v1 * v1 / (major * major);
    d = (-x * a - b * y);
    e = (-y * c - b * x);
    f = (a * x * x + c * y * y + 2.0 * b * x * y - 1.0);
    float data[9] = {a, b, d, b, c, e, d, e, f};  // matrix conic coefficients, see 4.2 of [1]

    return calcEigen(data);
}

void CTransformation::calcOrientation(STrackedObject &obj)
{
    calcQuaternion(obj);
    calcEulerFromQuat(obj);
}

// http://www.euclideanspace.com/maths/geometry/rotations/conversions/angleToQuaternion/index.htm
// https://en.wikipedia.org/wiki/Quaternion#Hamilton_product
void CTransformation::calcQuaternion(STrackedObject &obj)
{
    // rotation from the initial normal (1, 0, 0) to the final one
    float final_norm[3] = {obj.n2, -obj.n0, -obj.n1};
    normalizeVec(final_norm);

    // final_norm x initial_norm
    float axis_vec[3] = {0, final_norm[2], -final_norm[1]};
    normalizeVec(axis_vec);

    // std::printf("final_norm %f %f %f\n", final_norm[0], final_norm[1], final_norm[2]);
    // std::printf("axis_vec %f %f %f\n", axis_vec[0], axis_vec[1], axis_vec[2]);

    float dot_pro = std::max(-1.0f, std::min(1.0f, final_norm[0]));
    float rot_angle = -std::acos(dot_pro);
    // std::printf("rot_angle %f\n", rot_angle);

    float s = std::sin(rot_angle / 2.0);
    float qx1 = axis_vec[0] * s;
    float qy1 = axis_vec[1] * s;
    float qz1 = axis_vec[2] * s;
    float qw1 = std::cos(rot_angle / 2.0);
    // std::printf("q1 %f %f %f %f norm %f\n", qx1, qy1, qz1, qw1, quaternion_norm(qx1, qy1, qz1, qw1));
    normalize_quaternion(qx1, qy1, qz1, qw1);

    // NOT USED
    // float qx1c, qy1c, qz1c, qw1c;
    // conjugate_quaternion(qx1, qy1, qz1, qw1, qx1c, qy1c, qz1c, qw1c);
    // float tmp_qx, tmp_qy, tmp_qz, tmp_qw;
    // hamilton_product(qx1, qy1, qz1, qw1, final_norm[0], final_norm[1], final_norm[2], 0.0, tmp_qx, tmp_qy, tmp_qz, tmp_qw);
    // std::printf("qt %f %f %f %f norm %f\n", tmp_qx, tmp_qy, tmp_qz, tmp_qw, quaternion_norm(tmp_qx, tmp_qy, tmp_qz, tmp_qw));
    // normalize_quaternion(tmp_qx, tmp_qy, tmp_qz, tmp_qw);
    // float rot_x, rot_y, rot_z, rot_w;
    // hamilton_product(tmp_qx, tmp_qy, tmp_qz, tmp_qw, qx1c, qy1c, qz1c, qw1c, rot_x, rot_y, rot_z, rot_w);
    // std::printf("norm_surf_q %f %f %f %f norm %f\n", rot_x, rot_y, rot_z, rot_w, quaternion_norm(rot_x, rot_y, rot_z, rot_w));
    // normalize_quaternion(rot_x, rot_y, rot_z, rot_w);
    // final_norm[0] = rot_x;
    // final_norm[1] = rot_y;
    // final_norm[2] = rot_z;

    float new_angle = obj.angle;
    if(new_angle > M_PI)
        new_angle = new_angle - 2 * M_PI;
    // std::printf("angle %f new angle %f\n", obj.angle, new_angle);
    s = std::sin(new_angle / 2.0);
    float qx2 = final_norm[0] * s;
    float qy2 = final_norm[1] * s;
    float qz2 = final_norm[2] * s;
    float qw2 = std::cos(new_angle / 2.0);
    // std::printf("q2 %f %f %f %f norm %f\n", qx2, qy2, qz2, qw2, quaternion_norm(qx2, qy2, qz2, qw2));
    normalize_quaternion(qx2, qy2, qz2, qw2);

    float qx3, qy3, qz3, qw3;
    hamilton_product(qx2, qy2, qz2, qw2, qx1, qy1, qz1, qw1, qx3, qy3, qz3, qw3);
    normalize_quaternion(qx3, qy3, qz3, qw3);

    hamilton_product(qx3, qy3, qz3, qw3, 0.0, 0.0, 1.0, 0.0, qx1, qy1, qz1, qw1);
    // std::printf("q3 %f %f %f %f norm %f\n", qx3, qy3, qz3, qw3, quaternion_norm(qx3, qy3, qz3, qw3));
    normalize_quaternion(qx1, qy1, qz1, qw1);

    // std::printf("\n");
    
    obj.qx = qx1;
    obj.qy = qy1;
    obj.qz = qz1;
    obj.qw = qw1;
}

/* Hamilton product of two quaternions. Q1 is then the resulting quaternion */
void CTransformation::hamilton_product(float qx1, float qy1, float qz1, float qw1, float qx2, float qy2, float qz2, float qw2, float &qx3, float &qy3, float &qz3, float &qw3)
{
    qx3 = qw1 * qx2 + qx1 * qw2 + qy1 * qz2 - qz1 * qy2;
    qy3 = qw1 * qy2 - qx1 * qz2 + qy1 * qw2 + qz1 * qx2;
    qz3 = qw1 * qz2 + qx1 * qy2 - qy1 * qx2 + qz1 * qw2;
    qw3 = qw1 * qw2 - qx1 * qx2 - qy1 * qy2 - qz1 * qz2;
}

/* Quaternion conjugation. Q2 is then the result */
void CTransformation::conjugate_quaternion(float qx1, float qy1, float qz1, float qw1, float &qx2, float &qy2, float &qz2, float &qw2)
{
    qx2 = -qx1;
    qy2 = -qy1;
    qz2 = -qz1;
    qw2 = qw1;
}

float CTransformation::quaternion_norm(float qx1, float qy1, float qz1, float qw1)
{
    float norm = std::sqrt(qx1 * qx1 + qy1 * qy1 + qz1 * qz1 + qw1 * qw1);
    return norm;
}

void CTransformation::normalize_quaternion(float &qx1, float &qy1, float &qz1, float &qw1)
{
    float norm = quaternion_norm(qx1, qy1, qz1, qw1);
    if(std::fabs(norm - 1.0) > 1e-8)
    {
        qx1 /= norm;
        qy1 /= norm;
        qz1 /= norm;
        qw1 /= norm;
    }
}

// https://en.wikipedia.org/wiki/Conversion_between_quaternions_and_Euler_angles
void CTransformation::calcEulerFromQuat(STrackedObject &obj)
{
    // roll (x-axis rotation)
    obj.roll = std::atan2(2.0 * (obj.qw * obj.qx + obj.qy * obj.qz), 1.0 - 2.0 * (obj.qx * obj.qx + obj.qy * obj.qy));

    // pitch (y-axis rotation)
    float sinp = 2.0 * (obj.qw * obj.qy - obj.qz * obj.qx);
    if (std::fabs(sinp) >= 1)
        obj.pitch = std::copysign(M_PI / 2, sinp); // use 90 degrees if out of range
    else
        obj.pitch = std::asin(sinp);

    // yaw (z-axis rotation)
    obj.yaw = std::atan2(2.0 * (obj.qw * obj.qz + obj.qx * obj.qy), 1.0 - 2.0 * (obj.qy * obj.qy + obj.qz * obj.qz));

    // std::printf("roll %.3f pitch %.3f yaw %.3f\n", obj.roll, obj.pitch, obj.yaw);
}

}