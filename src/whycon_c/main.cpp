/*
 * Detects WhyCon/WhyCode markers in one mono8 PGM image.
 *
 * Camera intrinsics and distortion coefficients are read from a CSV file, detections are
 * printed to the standard output as CSV and the image with drawn detections is written
 * as a mono8 PGM.
 */

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "whycon/whycon.h"

namespace
{

// the detector tries one brightness threshold per pass, this many passes covers all of them
const int THRESHOLD_PASSES = 17;
// passes over an image with all markers found, lets the thresholds and poses settle
const int REFINE_PASSES = 5;

const int MAX_IMAGE_DIM = 16384;

struct SOptions
{
    double circle_diameter = 0.122;
    int id_bits = 4;
    int id_samples = 360;
    int hamming_dist = 1;
    int num_markers = 5;
    int min_size = 30;
    double initial_circularity_tolerance = 100.0;
    double final_circularity_tolerance = 2.0;
    double area_ratio_tolerance = 40.0;
    double center_distance_tolerance_ratio = 10.0;
    double center_distance_tolerance_abs = 5.0;
    bool identify = true;
    bool draw_segments = false;
    std::vector<std::string> paths;     // camera CSV, input PGM, output PGM
};

struct SImage
{
    int width;
    int height;
    std::vector<unsigned char> data;
};

void printUsage(const char *name)
{
    std::fprintf(stderr,
        "Usage: %s [options] <camera.csv> <input.pgm> <output.pgm>\n"
        "\n"
        "  camera.csv   line 1: fx, fy, cx, cy\n"
        "               line 2: k1, k2, p1, p2, k3\n"
        "  input.pgm    mono8 image (binary PGM)\n"
        "  output.pgm   mono8 image with drawn detections\n"
        "\n"
        "Options:\n"
        "  --circle_diameter <m>                  outer diameter of the black circle (0.122)\n"
        "  --id_bits <n>                          number of ID bits (4)\n"
        "  --id_samples <n>                       number of samples to identify ID (360)\n"
        "  --hamming_dist <n>                     Hamming distance of ID code (1)\n"
        "  --num_markers <n>                      max number of markers to detect (5)\n"
        "  --min_size <px>                        min size of marker (30)\n"
        "  --initial_circularity_tolerance <%%>    (100)\n"
        "  --final_circularity_tolerance <%%>      (2)\n"
        "  --area_ratio_tolerance <%%>             (40)\n"
        "  --center_distance_tolerance_ratio <%%>  (10)\n"
        "  --center_distance_tolerance_abs <px>   (5)\n"
        "  --no_identify                          markers without ID\n"
        "  --draw_segments                        paint detected rings white in the output\n",
        name);
}

double parseNumber(const std::string &name, const std::string &text, double min, double max)
{
    char *end = NULL;
    double value = std::strtod(text.c_str(), &end);
    if(text.empty() || *end != '\0' || !(value >= min && value <= max))
    {
        std::ostringstream msg;
        msg << "option " << name << " must be a number from " << min << " to " << max << ", got '" << text << "'";
        throw std::runtime_error(msg.str());
    }
    return value;
}

int parseInteger(const std::string &name, const std::string &text, int min, int max)
{
    double value = parseNumber(name, text, min, max);
    if(value != static_cast<int>(value))
        throw std::runtime_error("option " + name + " must be an integer, got '" + text + "'");
    return static_cast<int>(value);
}

SOptions parseOptions(int argc, char *argv[])
{
    SOptions opt;
    for(int i = 1; i < argc; i++)
    {
        const std::string name = argv[i];
        if(name.compare(0, 2, "--") != 0)
        {
            opt.paths.push_back(name);
            continue;
        }

        if(name == "--no_identify")
        {
            opt.identify = false;
            continue;
        }
        if(name == "--draw_segments")
        {
            opt.draw_segments = true;
            continue;
        }

        const std::string value = (i + 1 < argc) ? argv[++i] : "";
        if(name == "--circle_diameter")
            opt.circle_diameter = parseNumber(name, value, 1e-6, 100.0);
        else if(name == "--id_bits")
            opt.id_bits = parseInteger(name, value, 2, 12);
        else if(name == "--id_samples")
            opt.id_samples = parseInteger(name, value, 4, 10000);
        else if(name == "--hamming_dist")
            opt.hamming_dist = parseInteger(name, value, 1, 12);
        else if(name == "--num_markers")
            opt.num_markers = parseInteger(name, value, 1, 1000);
        else if(name == "--min_size")
            opt.min_size = parseInteger(name, value, 10, 1000);
        else if(name == "--initial_circularity_tolerance")
            opt.initial_circularity_tolerance = parseNumber(name, value, 0.0, 100.0);
        else if(name == "--final_circularity_tolerance")
            opt.final_circularity_tolerance = parseNumber(name, value, 0.0, 100.0);
        else if(name == "--area_ratio_tolerance")
            opt.area_ratio_tolerance = parseNumber(name, value, 0.0, 200.0);
        else if(name == "--center_distance_tolerance_ratio")
            opt.center_distance_tolerance_ratio = parseNumber(name, value, 0.0, 100.0);
        else if(name == "--center_distance_tolerance_abs")
            opt.center_distance_tolerance_abs = parseNumber(name, value, 0.0, 25.0);
        else
            throw std::runtime_error("unknown option " + name);
    }

    if(opt.paths.size() != 3)
        throw std::runtime_error("expected 3 arguments: <camera.csv> <input.pgm> <output.pgm>");
    if(opt.id_samples < 2 * opt.id_bits)
        throw std::runtime_error("option --id_samples must be at least 2 * id_bits");

    return opt;
}

void loadCamera(const std::string &path, std::vector<float> &intrinsic_mat, std::vector<float> &distortion_coeffs)
{
    std::ifstream file(path.c_str());
    if(!file)
        throw std::runtime_error("cannot open camera file '" + path + "'");

    std::vector<std::vector<float> > rows;
    std::string line;
    while(std::getline(file, line))
    {
        std::replace(line.begin(), line.end(), ',', ' ');
        std::istringstream ss(line);
        std::vector<float> row;
        float value;
        while(ss >> value)
            row.push_back(value);
        if(!ss.eof())
            throw std::runtime_error("invalid number in camera file '" + path + "': " + line);
        if(!row.empty())
            rows.push_back(row);
    }

    if(rows.size() != 2 || rows[0].size() != 4 || rows[1].size() != 5)
        throw std::runtime_error("camera file '" + path + "' must have 2 lines: 'fx, fy, cx, cy' and 'k1, k2, p1, p2, k3'");

    const float fx = rows[0][0], fy = rows[0][1], cx = rows[0][2], cy = rows[0][3];
    if(!(fx > 0 && fy > 0))
        throw std::runtime_error("camera file '" + path + "' must have positive fx and fy");

    const float mat[9] = {fx, 0, cx,
                          0, fy, cy,
                          0, 0, 1};
    intrinsic_mat.assign(mat, mat + 9);
    distortion_coeffs = rows[1];
}

// reads next number of a PGM header, skips whitespace and comments
int readPgmNumber(std::istream &in, const std::string &path)
{
    int value = 0;
    while((in >> std::ws) && in.peek() == '#')
    {
        std::string comment;
        std::getline(in, comment);
    }
    if(!(in >> value))
        throw std::runtime_error("invalid PGM header in '" + path + "'");
    return value;
}

SImage loadPgm(const std::string &path)
{
    std::ifstream file(path.c_str(), std::ios::binary);
    if(!file)
        throw std::runtime_error("cannot open image '" + path + "'");

    char magic[2] = {0, 0};
    file.read(magic, 2);
    if(!file || magic[0] != 'P' || magic[1] != '5')
        throw std::runtime_error("image '" + path + "' is not a binary PGM (P5)");

    SImage image;
    image.width = readPgmNumber(file, path);
    image.height = readPgmNumber(file, path);
    const int max_value = readPgmNumber(file, path);
    file.get();     // single whitespace between the header and the data

    if(image.width < 1 || image.height < 1 || image.width > MAX_IMAGE_DIM || image.height > MAX_IMAGE_DIM)
        throw std::runtime_error("unsupported image size in '" + path + "'");
    if(max_value != 255)
        throw std::runtime_error("image '" + path + "' is not mono8 (max value must be 255)");

    image.data.resize(static_cast<size_t>(image.width) * image.height);
    file.read(reinterpret_cast<char*>(image.data.data()), image.data.size());
    if(static_cast<size_t>(file.gcount()) != image.data.size())
        throw std::runtime_error("image '" + path + "' is truncated");

    return image;
}

void savePgm(const std::string &path, const SImage &image)
{
    std::ofstream file(path.c_str(), std::ios::binary);
    file << "P5\n" << image.width << " " << image.height << "\n255\n";
    file.write(reinterpret_cast<const char*>(image.data.data()), image.data.size());
    file.close();
    if(!file)
        throw std::runtime_error("cannot write image '" + path + "'");
}

/*
 * Drawing slots
 *
 * Empty on purpose, fill in the bodies to draw into the mono8 image. The pixel at column x and
 * row y is image.data[y * image.width + x]. Coordinates may lie outside of the image, so clip them.
 */

// size of the text in pixels, it is used to place the text
void getTextSize(const std::string &text, int &width, int &height)
{
    (void)text;
    width = 0;
    height = 0;
}

// draw the text, x and y is its top left corner
void drawText(SImage &image, const std::string &text, int x, int y)
{
    (void)image; (void)text; (void)x; (void)y;
}

// draw a rectangle filled with the value, x and y is its top left corner
void drawRectangle(SImage &image, int x, int y, int width, int height, unsigned char value)
{
    (void)image; (void)x; (void)y; (void)width; (void)height; (void)value;
}

// number of markers and time of detection in the top left corner
void drawTimeStats(SImage &image, int eval_time, size_t num_markers)
{
    char text[100];
    std::snprintf(text, sizeof(text), "Found %i markers in %.3f ms", static_cast<int>(num_markers), eval_time / 1000.0);

    int width, height;
    getTextSize(text, width, height);
    drawRectangle(image, 0, 0, width, height, 0);
    drawText(image, text, 0, 0);
}

// position, ID and orientation in two lines below the marker, shifted to stay inside of the image
void drawStats(SImage &image, const whycon::SMarker &marker)
{
    char text[2][100];
    std::snprintf(text[0], sizeof(text[0]), "%.3f %.3f %.3f", marker.obj.x, marker.obj.y, marker.obj.z);
    std::snprintf(text[1], sizeof(text[1]), "%02i %.3f %.3f %.3f", marker.seg.ID, marker.obj.roll, marker.obj.pitch, marker.obj.yaw);

    const int gap = 5;
    int width[2], height[2];
    getTextSize(text[0], width[0], height[0]);
    getTextSize(text[1], width[1], height[1]);

    const int x = std::max(0, std::min(marker.seg.minx - 30, image.width - std::max(width[0], width[1])));
    const int y = std::max(0, std::min(marker.seg.maxy + 2, image.height - height[0] - gap - height[1]));
    drawText(image, text[0], x, y);
    drawText(image, text[1], x, y + height[0] + gap);
}

void detect(const SOptions &opt, const std::vector<float> &intrinsic_mat, const std::vector<float> &distortion_coeffs,
            const SImage &input, SImage &output, std::vector<whycon::SMarker> &markers)
{
    std::vector<float> intri = intrinsic_mat;
    std::vector<float> dist = distortion_coeffs;

    whycon::CWhycon whycon;
    whycon.init(opt.circle_diameter, opt.id_bits, opt.id_samples, opt.hamming_dist,
                opt.num_markers, input.width, input.height);
    whycon.updateCameraInfo(intri, dist);
    whycon.updateConfiguration(opt.identify, opt.circle_diameter, opt.num_markers, opt.min_size,
                               opt.initial_circularity_tolerance, opt.final_circularity_tolerance,
                               opt.area_ratio_tolerance, opt.center_distance_tolerance_ratio,
                               opt.center_distance_tolerance_abs);
    whycon.setDrawing(opt.draw_segments);

    // WhyCon tracks markers in a video and adapts its thresholds from frame to frame, so a single
    // image is processed repeatedly and the last of the passes with the most markers is the result
    int eval_time = 0;
    output.data.clear();
    markers.clear();
    whycon::CRawImage image(input.width, input.height);
    const size_t num_markers = opt.num_markers;
    for(int idle = 0; idle < (markers.size() < num_markers ? THRESHOLD_PASSES : REFINE_PASSES); idle++)
    {
        std::vector<whycon::SMarker> found;
        image.updateImage(input.data.data(), input.width, input.height);
        whycon.processImage(&image, found);

        if(found.size() > markers.size())
            idle = 0;
        if(found.size() >= markers.size())
        {
            markers = found;
            eval_time = whycon.getEvalTime();
            output.width = image.width_;
            output.height = image.height_;
            output.data.assign(image.data_, image.data_ + image.size_);
        }
    }

    drawTimeStats(output, eval_time, markers.size());
    for(size_t i = 0; i < markers.size(); i++)
        drawStats(output, markers[i]);
}

void printMarkers(const std::vector<whycon::SMarker> &markers)
{
    std::printf("id,u,v,size,x,y,z,qx,qy,qz,qw,roll,pitch,yaw,angle\n");
    for(size_t i = 0; i < markers.size(); i++)
    {
        const whycon::SSegment &seg = markers[i].seg;
        const whycon::STrackedObject &obj = markers[i].obj;
        std::printf("%d,%.3f,%.3f,%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n",
            seg.ID, seg.x, seg.y, seg.size, obj.x, obj.y, obj.z,
            obj.qx, obj.qy, obj.qz, obj.qw, obj.roll, obj.pitch, obj.yaw, obj.angle);
    }
}

}

int main(int argc, char *argv[])
{
    SOptions opt;
    try
    {
        opt = parseOptions(argc, argv);
    }
    catch(const std::exception &e)
    {
        std::fprintf(stderr, "ERROR: %s\n\n", e.what());
        printUsage(argv[0]);
        return 2;
    }

    try
    {
        std::vector<float> intrinsic_mat;
        std::vector<float> distortion_coeffs;
        loadCamera(opt.paths[0], intrinsic_mat, distortion_coeffs);
        const SImage input = loadPgm(opt.paths[1]);

        SImage output;
        std::vector<whycon::SMarker> markers;
        detect(opt, intrinsic_mat, distortion_coeffs, input, output, markers);

        savePgm(opt.paths[2], output);
        printMarkers(markers);
    }
    catch(const std::exception &e)
    {
        std::fprintf(stderr, "ERROR: %s\n", e.what());
        return 1;
    }

    return 0;
}
