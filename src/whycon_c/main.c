/*
 * Detects WhyCon/WhyCode markers in one mono8 PGM image.
 *
 * Camera intrinsics and distortion coefficients are read from a CSV file, detections are
 * printed to the standard output as CSV and the image with drawn detections is written
 * as a mono8 PGM.
 */

#include <ctype.h>
#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "whycon/whycon.h"

// the detector tries one brightness threshold per pass, this many passes covers all of them
#define THRESHOLD_PASSES 17
// passes over an image with all markers found, lets the thresholds and poses settle
#define REFINE_PASSES 5

typedef struct {
    int width;
    int height;
    unsigned char *data;
} image_t;

typedef struct {
    whycon_config_t cfg;
    bool draw_segments;
    const char *paths[3];   // camera CSV, input PGM, output PGM
} options_t;

static bool error(const char *format, ...)
{
    va_list args;
    va_start(args, format);
    fprintf(stderr, "ERROR: ");
    vfprintf(stderr, format, args);
    fprintf(stderr, "\n");
    va_end(args);
    return false;
}

static void print_usage(const char *name)
{
    fprintf(stderr,
        "\n"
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
        "  --max_diameter <px>                    max width and height of marker, 0 is no limit (0)\n"
        "  --initial_circularity_tolerance <%%>    (100), no effect, the test is disabled\n"
        "  --final_circularity_tolerance <%%>      (2)\n"
        "  --area_ratio_tolerance <%%>             (40)\n"
        "  --center_distance_tolerance_ratio <%%>  (10)\n"
        "  --center_distance_tolerance_abs <px>   (5)\n"
        "  --no_identify                          markers without ID\n"
        "  --draw_segments                        paint detected rings white in the output\n",
        name);
}

static bool parse_number(const char *name, const char *text, double min, double max, double *value)
{
    char *end = NULL;
    *value = strtod(text, &end);
    if (*text == '\0' || *end != '\0' || !(*value >= min && *value <= max))
        return error("option %s must be a number from %g to %g, got '%s'", name, min, max, text);
    return true;
}

static bool parse_options(int argc, char *argv[], options_t *opt)
{
    whycon_config_t *cfg = &opt->cfg;
    float ignored = 100;

    const struct {
        const char *name;
        double min, max;
        int *int_value;
        float *float_value;
    } numbers[] = {
        {"--circle_diameter", 1e-6, 100, NULL, &cfg->circle_diameter},
        {"--id_bits", WHYCON_MIN_ID_BITS, WHYCON_MAX_ID_BITS, &cfg->id_bits, NULL},
        {"--id_samples", 4, WHYCON_MAX_ID_SAMPLES, &cfg->id_samples, NULL},
        {"--hamming_dist", 1, 12, &cfg->hamming_dist, NULL},
        {"--num_markers", 1, WHYCON_MAX_MARKERS, &cfg->num_markers, NULL},
        {"--min_size", 10, 1000, &cfg->min_size, NULL},
        {"--max_diameter", 0, WHYCON_MAX_IMAGE_DIM, &cfg->max_diameter, NULL},
        {"--initial_circularity_tolerance", 0, 100, NULL, &ignored},
        {"--final_circularity_tolerance", 0, 100, NULL, &cfg->final_circularity_tolerance},
        {"--area_ratio_tolerance", 0, 200, NULL, &cfg->area_ratio_tolerance},
        {"--center_distance_tolerance_ratio", 0, 100, NULL, &cfg->center_distance_tolerance_ratio},
        {"--center_distance_tolerance_abs", 0, 25, NULL, &cfg->center_distance_tolerance_abs},
    };
    const size_t num_numbers = sizeof(numbers) / sizeof(numbers[0]);

    int num_paths = 0;
    for (int i = 1; i < argc; i++)
    {
        const char *name = argv[i];
        if (strncmp(name, "--", 2) != 0)
        {
            if (num_paths < 3)
                opt->paths[num_paths] = name;
            num_paths++;
            continue;
        }
        if (strcmp(name, "--no_identify") == 0)
        {
            cfg->identify = false;
            continue;
        }
        if (strcmp(name, "--draw_segments") == 0)
        {
            opt->draw_segments = true;
            continue;
        }

        size_t k = 0;
        while (k < num_numbers && strcmp(name, numbers[k].name) != 0)
            k++;
        if (k == num_numbers)
            return error("unknown option %s", name);

        double value;
        const char *text = (i + 1 < argc) ? argv[++i] : "";
        if (!parse_number(name, text, numbers[k].min, numbers[k].max, &value))
            return false;
        if (numbers[k].int_value != NULL)
        {
            if (value != floor(value))
                return error("option %s must be an integer, got '%s'", name, text);
            *numbers[k].int_value = (int)value;
        }
        else
        {
            *numbers[k].float_value = (float)value;
        }
    }

    if (num_paths != 3)
        return error("expected 3 arguments: <camera.csv> <input.pgm> <output.pgm>");
    if (cfg->id_samples < 2 * cfg->id_bits)
        return error("option --id_samples must be at least 2 * id_bits");
    return true;
}

/* reads numbers separated by commas or spaces, returns their count, -1 on error */
static int parse_row(const char *line, float *values, int max_values)
{
    int count = 0;
    for (;;)
    {
        while (isspace((unsigned char)*line) || *line == ',')
            line++;
        if (*line == '\0')
            return count;

        char *end = NULL;
        const float value = strtof(line, &end);
        if (end == line || !isfinite(value))
            return -1;
        if (count < max_values)
            values[count] = value;
        count++;
        line = end;
    }
}

static bool load_camera(const char *path, whycon_config_t *cfg)
{
    FILE *file = fopen(path, "r");
    if (file == NULL)
        return error("cannot open camera file '%s'", path);

    float rows[2][5];
    int counts[2] = {0, 0};
    int num_rows = 0;
    bool ok = true;
    char line[1024];
    while (ok && fgets(line, sizeof(line), file) != NULL)
    {
        float row[5];
        const int count = parse_row(line, row, 5);
        if (count < 0)
            ok = error("invalid number in camera file '%s': %s", path, line);
        if (count <= 0)
            continue;
        if (num_rows < 2)
        {
            memcpy(rows[num_rows], row, sizeof(row));
            counts[num_rows] = count;
        }
        num_rows++;
    }
    fclose(file);
    if (!ok)
        return false;

    if (num_rows != 2 || counts[0] != 4 || counts[1] != 5)
        return error("camera file '%s' must have 2 lines: 'fx, fy, cx, cy' and 'k1, k2, p1, p2, k3'", path);

    cfg->fx = rows[0][0];
    cfg->fy = rows[0][1];
    cfg->cx = rows[0][2];
    cfg->cy = rows[0][3];
    memcpy(cfg->dist, rows[1], sizeof(cfg->dist));
    if (!(cfg->fx > 0 && cfg->fy > 0))
        return error("camera file '%s' must have positive fx and fy", path);
    return true;
}

static bool alloc_image(image_t *image, int width, int height)
{
    image->width = width;
    image->height = height;
    image->data = malloc((size_t)width * (size_t)height);
    return image->data != NULL;
}

/* reads next number of a PGM header, skips whitespace and comments */
static bool read_pgm_number(FILE *file, int *value)
{
    int c = fgetc(file);
    while (isspace(c) || c == '#')
    {
        if (c == '#')
        {
            while (c != '\n' && c != EOF)
                c = fgetc(file);
        }
        c = fgetc(file);
    }
    ungetc(c, file);
    return fscanf(file, "%9d", value) == 1;
}

static bool read_pgm(FILE *file, const char *path, image_t *image)
{
    if (fgetc(file) != 'P' || fgetc(file) != '5')
        return error("image '%s' is not a binary PGM (P5)", path);

    int width, height, max_value;
    if (!read_pgm_number(file, &width) || !read_pgm_number(file, &height) || !read_pgm_number(file, &max_value))
        return error("invalid PGM header in '%s'", path);
    fgetc(file);    // single whitespace between the header and the data

    if (width < 1 || height < 1 || width > WHYCON_MAX_IMAGE_DIM || height > WHYCON_MAX_IMAGE_DIM)
        return error("unsupported image size in '%s'", path);
    if (max_value != 255)
        return error("image '%s' is not mono8 (max value must be 255)", path);
    if (!alloc_image(image, width, height))
        return error("not enough memory");

    const size_t size = (size_t)width * (size_t)height;
    if (fread(image->data, 1, size, file) != size)
        return error("image '%s' is truncated", path);
    return true;
}

static bool load_pgm(const char *path, image_t *image)
{
    FILE *file = fopen(path, "rb");
    if (file == NULL)
        return error("cannot open image '%s'", path);
    const bool ok = read_pgm(file, path, image);
    fclose(file);
    return ok;
}

static bool save_pgm(const char *path, const image_t *image)
{
    FILE *file = fopen(path, "wb");
    if (file == NULL)
        return error("cannot write image '%s'", path);

    const size_t size = (size_t)image->width * (size_t)image->height;
    fprintf(file, "P5\n%d %d\n255\n", image->width, image->height);
    bool ok = fwrite(image->data, 1, size, file) == size;
    ok = (fclose(file) == 0) && ok;
    return ok || error("cannot write image '%s'", path);
}

/*
 * Drawing slots
 *
 * Empty on purpose, fill in the bodies to draw into the mono8 image. The pixel at column x and
 * row y is image->data[y * image->width + x]. Coordinates may lie outside of the image, so clip them.
 */

// size of the text in pixels, it is used to place the text
static void get_text_size(const char *text, int *width, int *height)
{
    (void)text;
    *width = 0;
    *height = 0;
}

// draw the text, x and y is its top left corner
static void draw_text(image_t *image, const char *text, int x, int y)
{
    (void)image; (void)text; (void)x; (void)y;
}

// draw a rectangle filled with the value, x and y is its top left corner
static void draw_rectangle(image_t *image, int x, int y, int width, int height, unsigned char value)
{
    (void)image; (void)x; (void)y; (void)width; (void)height; (void)value;
}

static int min_int(int a, int b) { return a < b ? a : b; }
static int max_int(int a, int b) { return a > b ? a : b; }

// number of markers and time of detection in the top left corner
static void draw_time_stats(image_t *image, double eval_time_ms, int num_markers)
{
    char text[100];
    snprintf(text, sizeof(text), "Found %i markers in %.3f ms", num_markers, eval_time_ms);

    int width, height;
    get_text_size(text, &width, &height);
    draw_rectangle(image, 0, 0, width, height, 0);
    draw_text(image, text, 0, 0);
}

// position, ID and orientation in two lines below the marker, shifted to stay inside of the image
static void draw_stats(image_t *image, const whycon_marker_t *m)
{
    char text[2][100];
    snprintf(text[0], sizeof(text[0]), "%.3f %.3f %.3f", m->x, m->y, m->z);
    snprintf(text[1], sizeof(text[1]), "%02i %.3f %.3f %.3f", m->id, m->roll, m->pitch, m->yaw);

    const int gap = 5;
    int width[2], height[2];
    get_text_size(text[0], &width[0], &height[0]);
    get_text_size(text[1], &width[1], &height[1]);

    const int x = max_int(0, min_int(m->minx - 30, image->width - max_int(width[0], width[1])));
    const int y = max_int(0, min_int(m->maxy + 2, image->height - height[0] - gap - height[1]));
    draw_text(image, text[0], x, y);
    draw_text(image, text[1], x, y + height[0] + gap);
}

static double now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1e3 + (double)ts.tv_nsec * 1e-6;
}

/* markers has to have cfg->num_markers items */
static int detect(whycon_t *w, const whycon_config_t *cfg, bool draw_segments, const image_t *input,
                  image_t *overlay, image_t *output, whycon_marker_t *markers)
{
    const size_t size = (size_t)input->width * (size_t)input->height;
    double eval_time = 0;
    int num_markers = 0;

    // WhyCon tracks markers in a video and adapts its thresholds from frame to frame, so a single
    // image is processed repeatedly and the last of the passes with the most markers is the result
    for (int idle = 0; idle < (num_markers < cfg->num_markers ? THRESHOLD_PASSES : REFINE_PASSES); idle++)
    {
        memcpy(overlay->data, input->data, size);
        const double start = now_ms();
        const int found = whycon_process(w, input->data, overlay->data, draw_segments);
        const double elapsed = now_ms() - start;

        if (found > num_markers)
            idle = 0;
        if (found >= num_markers)
        {
            num_markers = found;
            eval_time = elapsed;
            for (int i = 0; i < found; i++)
                markers[i] = *whycon_get_marker(w, i);
            memcpy(output->data, overlay->data, size);
        }
    }

    draw_time_stats(output, eval_time, num_markers);
    for (int i = 0; i < num_markers; i++)
        draw_stats(output, &markers[i]);

    return num_markers;
}

static void print_markers(const whycon_marker_t *markers, int num_markers)
{
    printf("id,u,v,size,x,y,z,qx,qy,qz,qw,roll,pitch,yaw,angle\n");
    for (int i = 0; i < num_markers; i++)
    {
        const whycon_marker_t *m = &markers[i];
        printf("%d,%.3f,%.3f,%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n",
            m->id, m->u, m->v, m->size, m->x, m->y, m->z,
            m->qx, m->qy, m->qz, m->qw, m->roll, m->pitch, m->yaw, m->angle);
    }
}

static bool run(options_t *opt)
{
    whycon_config_t *cfg = &opt->cfg;
    image_t input = {0}, overlay = {0}, output = {0};
    void *state = NULL, *work = NULL;
    whycon_marker_t *markers = NULL;

    bool ok = load_camera(opt->paths[0], cfg) && load_pgm(opt->paths[1], &input);
    if (ok)
    {
        cfg->width = input.width;
        cfg->height = input.height;
        state = malloc(whycon_state_size(cfg));
        work = malloc(whycon_work_size(cfg->width, cfg->height));
        markers = malloc((size_t)cfg->num_markers * sizeof(*markers));
        ok = alloc_image(&overlay, input.width, input.height) && alloc_image(&output, input.width, input.height)
            && work != NULL && markers != NULL;
        whycon_t *w = ok ? whycon_init(state, cfg) : NULL;
        if (w != NULL)
        {
            whycon_set_work(w, work);
            const int num_markers = detect(w, cfg, opt->draw_segments, &input, &overlay, &output, markers);
            ok = save_pgm(opt->paths[2], &output);
            if (ok)
                print_markers(markers, num_markers);
        }
        else
        {
            ok = error("not enough memory");
        }
    }

    free(markers);
    free(work);
    free(state);
    free(output.data);
    free(overlay.data);
    free(input.data);
    return ok;
}

int main(int argc, char *argv[])
{
    options_t opt = {0};
    whycon_config_default(&opt.cfg, 0, 0);

    if (!parse_options(argc, argv, &opt))
    {
        print_usage(argv[0]);
        return 2;
    }

    return run(&opt) ? 0 : 1;
}
