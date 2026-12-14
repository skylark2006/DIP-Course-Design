#include "course_project/digit_recognizer.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include "course_project/util.h"

namespace course {
namespace {

float contourHoles(const cv::Mat& binary, float digit_area) {
    std::vector<std::vector<cv::Point> > contours;
    std::vector<cv::Vec4i> hierarchy;
    cv::findContours(binary.clone(), contours, hierarchy, cv::RETR_CCOMP,
                     cv::CHAIN_APPROX_SIMPLE);
    int holes = 0;
    for (size_t i = 0; i < contours.size(); ++i) {
        if (hierarchy.empty() || i >= hierarchy.size()) break;
        if (hierarchy[i][3] >= 0 && cv::contourArea(contours[i]) > 0.02f * digit_area) {
            ++holes;
        }
    }
    return static_cast<float>(holes);
}

cv::Mat centeredResize(const cv::Mat& src, int out_size, int inner_size) {
    cv::Mat out = cv::Mat::zeros(out_size, out_size, CV_8UC1);
    if (src.empty()) return out;
    float s = std::min(static_cast<float>(inner_size) / src.cols,
                       static_cast<float>(inner_size) / src.rows);
    int nw = std::max(1, static_cast<int>(std::round(src.cols * s)));
    int nh = std::max(1, static_cast<int>(std::round(src.rows * s)));
    cv::Mat resized;
    cv::resize(src, resized, cv::Size(nw, nh), 0, 0, cv::INTER_NEAREST);
    int x = (out_size - nw) / 2;
    int y = (out_size - nh) / 2;
    resized.copyTo(out(cv::Rect(x, y, nw, nh)));
    return out;
}

}  // namespace

DigitRecognizer::DigitRecognizer(const DigitParams& params) : p_(params) {}

bool DigitRecognizer::loadTemplates(const std::string& dir, std::string* error) {
    for (int d = 0; d < 3; ++d) templates_[d].clear();
    if (dir.empty()) return true;

    for (int d = 0; d < 3; ++d) {
        std::vector<cv::String> files;
        cv::glob(dir + "/" + std::to_string(d) + "_*.png", files, false);
        std::vector<cv::String> exact;
        cv::glob(dir + "/" + std::to_string(d) + ".png", exact, false);
        files.insert(files.end(), exact.begin(), exact.end());

        for (size_t i = 0; i < files.size(); ++i) {
            cv::Mat img = cv::imread(files[i], cv::IMREAD_GRAYSCALE);
            if (img.empty()) continue;

            // Templates are stored as white digit on black. Accept the inverse too.
            double mean = cv::mean(img)[0];
            cv::Mat bin;
            if (mean > 127.0) {
                cv::threshold(img, bin, 0, 255, cv::THRESH_BINARY_INV | cv::THRESH_OTSU);
            } else {
                cv::threshold(img, bin, 0, 255, cv::THRESH_BINARY | cv::THRESH_OTSU);
            }

            std::vector<cv::Point> nz;
            cv::findNonZero(bin, nz);
            if (nz.empty()) continue;
            cv::Rect box = cv::boundingRect(nz);
            cv::Mat crop = bin(box);
            templates_[d].push_back(centeredResize(crop, 48, 40));
        }
    }

    if (templates_[0].empty() && templates_[1].empty() && templates_[2].empty()) {
        if (error) *error = "no digit templates found in " + dir;
        return false;
    }
    return true;
}

bool DigitRecognizer::findPaper(const cv::Mat& bgr, cv::Mat& paper, cv::Rect& paper_box) {
    const int W = bgr.cols;
    const int H = bgr.rows;

    cv::Mat hsv;
    cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);
    cv::Mat bright;
    cv::inRange(hsv, cv::Scalar(0, 0, 140), cv::Scalar(180, 95, 255), bright);

    cv::Mat k = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(7, 7));
    cv::morphologyEx(bright, bright, cv::MORPH_CLOSE, k);
    cv::morphologyEx(bright, bright, cv::MORPH_OPEN,
                     cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(3, 3)));

    // Bright noise at the image border can create a contour that wraps the
    // whole frame. Clear a thin border and ignore border-touching candidates.
    int border = std::max(2, W / 200);
    bright.rowRange(0, std::min(border, H)).setTo(0);
    bright.rowRange(std::max(0, H - border), H).setTo(0);
    bright.colRange(0, std::min(border, W)).setTo(0);
    bright.colRange(std::max(0, W - border), W).setTo(0);

    std::vector<std::vector<cv::Point> > contours;
    cv::findContours(bright.clone(), contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    std::vector<cv::Point2f> best_quad;
    double best_area = 0.0;
    double min_area = p_.paper_min_area_ratio * W * H;
    double max_area = p_.paper_max_area_ratio * W * H;

    for (size_t i = 0; i < contours.size(); ++i) {
        double area = cv::contourArea(contours[i]);
        if (area < min_area || area > max_area) continue;

        double peri = cv::arcLength(contours[i], true);
        std::vector<cv::Point> approx;
        cv::approxPolyDP(contours[i], approx, 0.02 * peri, true);
        if (std::getenv("COURSE_DEBUG_DIGIT")) {
            cv::Rect dbg = cv::boundingRect(contours[i]);
            std::printf("paper cand area=%.0f box=%d,%d,%d,%d approx=%d\n", area,
                        dbg.x, dbg.y, dbg.width, dbg.height, static_cast<int>(approx.size()));
        }
        if (approx.size() == 4 && cv::isContourConvex(cv::Mat(approx))) {
            double a = std::fabs(cv::contourArea(approx));
            cv::Rect br = cv::boundingRect(approx);
            if (br.x <= 1 || br.y <= 1 || br.x + br.width >= W - 2 ||
                br.y + br.height >= H - 2) {
                continue;
            }
            double aspect = static_cast<double>(br.width) / std::max(1, br.height);
            if (aspect < p_.paper_min_aspect || aspect > p_.paper_max_aspect) continue;
            if (a / std::max(1.0, static_cast<double>(br.area())) < 0.55) continue;
            if (a > best_area) {
                best_area = a;
                best_quad.clear();
                for (size_t j = 0; j < approx.size(); ++j) {
                    best_quad.push_back(cv::Point2f(approx[j].x, approx[j].y));
                }
            }
        }
    }

    // Fallback: minimum-area rectangle around a large bright blob.
    if (best_quad.empty()) {
        double best_rect_area = 0.0;
        for (size_t i = 0; i < contours.size(); ++i) {
            double area = cv::contourArea(contours[i]);
            if (area < min_area || area > max_area) continue;
            cv::RotatedRect rr = cv::minAreaRect(contours[i]);
            double aspect = std::max(rr.size.width, rr.size.height) /
                            std::max(1.0, static_cast<double>(std::min(rr.size.width, rr.size.height)));
            if (aspect > p_.paper_max_aspect) continue;
            double rect_area = rr.size.width * rr.size.height;
            if (rect_area > best_rect_area && area / std::max(1.0, rect_area) > 0.55) {
                best_rect_area = rect_area;
                cv::Point2f pts[4];
                rr.points(pts);
                best_quad.assign(pts, pts + 4);
            }
        }
    }

    if (best_quad.size() != 4) return false;

    std::vector<cv::Point2f> ordered;
    orderQuad(best_quad, ordered);

    if (std::getenv("COURSE_DEBUG_DIGIT")) {
        cv::imwrite("/tmp/course_input_debug.png", bgr);
        for (size_t i = 0; i < ordered.size(); ++i) {
            std::printf("quad[%zu] = %.1f,%.1f\n", i, ordered[i].x, ordered[i].y);
        }
    }

    float top = static_cast<float>(cv::norm(ordered[1] - ordered[0]));
    float left = static_cast<float>(cv::norm(ordered[3] - ordered[0]));
    if (top < 10.f || left < 10.f) return false;

    int dst_w = 280;
    int dst_h = static_cast<int>(std::round(280.f * left / top));
    dst_h = static_cast<int>(clampValue(dst_h, 160, 520));

    std::vector<cv::Point2f> dst;
    dst.push_back(cv::Point2f(0.f, 0.f));
    dst.push_back(cv::Point2f(static_cast<float>(dst_w - 1), 0.f));
    dst.push_back(cv::Point2f(static_cast<float>(dst_w - 1), static_cast<float>(dst_h - 1)));
    dst.push_back(cv::Point2f(0.f, static_cast<float>(dst_h - 1)));

    cv::Mat M = cv::getPerspectiveTransform(ordered, dst);
    cv::warpPerspective(bgr, paper, M, cv::Size(dst_w, dst_h));

    // A sheet of paper is almost neutral; a traffic cone's white band is
    // surrounded by saturated orange. Reject a warp that is mostly coloured.
    if (!paper.empty() && paper.channels() == 3) {
        cv::Mat hsv_paper;
        cv::cvtColor(paper, hsv_paper, cv::COLOR_BGR2HSV);
        cv::Scalar mean_s = cv::mean(hsv_paper);
        if (mean_s[1] > 105.0) return false;
    }

    std::vector<cv::Point> ints;
    for (size_t i = 0; i < ordered.size(); ++i) {
        ints.push_back(cv::Point(static_cast<int>(ordered[i].x), static_cast<int>(ordered[i].y)));
    }
    paper_box = cv::boundingRect(ints);
    return true;
}

bool DigitRecognizer::findDigitInside(const cv::Mat& paper, cv::Mat& binary, cv::Rect& digit_box) {
    if (paper.empty()) return false;

    cv::Mat gray;
    if (paper.channels() == 3) cv::cvtColor(paper, gray, cv::COLOR_BGR2GRAY);
    else gray = paper;

    cv::Mat bin;
    cv::threshold(gray, bin, 0, 255, cv::THRESH_BINARY_INV | cv::THRESH_OTSU);

    if (std::getenv("COURSE_DEBUG_DIGIT")) {
        static int dbg_count = 0;
        if (dbg_count < 4) {
            cv::imwrite("/tmp/course_paper_debug.png", paper);
            cv::imwrite("/tmp/course_paper_bin_debug.png", bin);
            ++dbg_count;
        }
        std::printf("paper %dx%d\n", paper.cols, paper.rows);
    }

    // Ignore the paper border: a hand or shadow often touches it.
    int mx = std::max(3, bin.cols / 30);
    int my = std::max(3, bin.rows / 30);
    bin.rowRange(0, my).setTo(0);
    bin.rowRange(bin.rows - my, bin.rows).setTo(0);
    bin.colRange(0, mx).setTo(0);
    bin.colRange(bin.cols - mx, bin.cols).setTo(0);

    // Do not erode: thin printed strokes (e.g. a slim "1") must stay connected.
    cv::morphologyEx(bin, bin, cv::MORPH_CLOSE,
                     cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(3, 3)));

    std::vector<std::vector<cv::Point> > contours;
    cv::findContours(bin.clone(), contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    double min_area = p_.digit_min_area_ratio * paper.cols * paper.rows;
    double min_height = p_.digit_min_height_ratio * paper.rows;
    double best = 0.0;
    cv::Rect best_box;

    for (size_t i = 0; i < contours.size(); ++i) {
        double area = cv::contourArea(contours[i]);
        cv::Rect box = cv::boundingRect(contours[i]);
        if (std::getenv("COURSE_DEBUG_DIGIT")) {
            std::printf("  digit cand area=%.0f box=%d,%d,%d,%d\n", area, box.x, box.y,
                        box.width, box.height);
        }
        if (area < min_area) continue;
        if (box.height < min_height) continue;
        if (box.width < 6 || box.width > box.height * 1.3) continue;
        if (area > best) {
            best = area;
            best_box = box;
        }
    }
    if (best <= 0.0) return false;

    digit_box = best_box;
    binary = bin(best_box).clone();
    return true;
}

bool DigitRecognizer::findDigitDirect(const cv::Mat& bgr, cv::Mat& binary, cv::Rect& digit_box,
                                      float& size_norm) {
    const int W = bgr.cols;
    const int H = bgr.rows;
    cv::Mat gray;
    cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
    cv::GaussianBlur(gray, gray, cv::Size(5, 5), 0);

    cv::Mat dark;
    cv::threshold(gray, dark, 105, 255, cv::THRESH_BINARY_INV);
    cv::morphologyEx(dark, dark, cv::MORPH_OPEN,
                     cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(2, 2)));
    int border = std::max(2, W / 200);
    dark.rowRange(0, std::min(border, H)).setTo(0);
    dark.rowRange(std::max(0, H - border), H).setTo(0);
    dark.colRange(0, std::min(border, W)).setTo(0);
    dark.colRange(std::max(0, W - border), W).setTo(0);

    std::vector<std::vector<cv::Point> > contours;
    cv::findContours(dark.clone(), contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    double min_area = 0.004 * W * H;
    double min_height = 0.10 * H;
    double best_score = 0.0;
    cv::Rect best_box;

    for (size_t i = 0; i < contours.size(); ++i) {
        double area = cv::contourArea(contours[i]);
        if (area < min_area) continue;
        cv::Rect box = cv::boundingRect(contours[i]);
        if (box.height < min_height) continue;
        if (box.width < 8 || box.width > box.height * 1.25) continue;

        // A printed digit is black surrounded by white paper.
        int ex = std::max(4, static_cast<int>(box.width * 0.35f));
        int ey = std::max(4, static_cast<int>(box.height * 0.20f));
        cv::Rect outer(std::max(0, box.x - ex), std::max(0, box.y - ey),
                       std::min(W, box.x + box.width + ex) - std::max(0, box.x - ex),
                       std::min(H, box.y + box.height + ey) - std::max(0, box.y - ey));
        if (outer.area() <= box.area()) continue;

        cv::Mat inside = gray(box);
        cv::Mat outside = gray(outer);
        double inside_mean = cv::mean(inside)[0];
        cv::Mat outside_mask = cv::Mat::ones(outside.size(), CV_8UC1) * 255;
        cv::rectangle(outside_mask,
                      cv::Rect(box.x - outer.x, box.y - outer.y, box.width, box.height),
                      cv::Scalar(0), cv::FILLED);
        double outside_mean = cv::mean(outside, outside_mask)[0];
        if (outside_mean - inside_mean < 30.0) continue;

        // The ring around a printed digit is white/grey paper, not orange.
        cv::Mat hsv;
        cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);
        cv::Mat outside_hsv = hsv(outer);
        double outside_sat = cv::mean(outside_hsv, outside_mask)[1];
        if (outside_sat > 100.0) continue;

        double score = area;
        if (score > best_score) {
            best_score = score;
            best_box = box;
        }
    }
    if (best_score <= 0.0) return false;

    digit_box = best_box;

    cv::Mat bin;
    cv::threshold(gray, bin, 105, 255, cv::THRESH_BINARY_INV);
    binary = bin(best_box).clone();
    // Direct digit: use the glyph height itself as the distance proxy.
    size_norm = best_box.height / static_cast<float>(H);
    return true;
}

DigitRecognizer::Features DigitRecognizer::computeFeatures(const cv::Mat& binary,
                                                           const cv::Rect& box) const {
    Features f;
    if (binary.empty() || box.area() <= 0) return f;

    cv::Rect b = box & cv::Rect(0, 0, binary.cols, binary.rows);
    if (b.area() <= 0) return f;

    cv::Mat crop = binary(b);
    cv::Mat nz_mask;
    cv::compare(crop, 0, nz_mask, cv::CMP_GT);
    int nz = cv::countNonZero(nz_mask);
    if (nz <= 0) return f;

    f.width = b.width;
    f.height = b.height;
    f.aspect = static_cast<float>(b.width) / std::max(1, b.height);
    f.fill = static_cast<float>(nz) / std::max(1, b.area());
    f.holes = static_cast<int>(contourHoles(crop, static_cast<float>(nz)));

    int bottom_y = b.height - std::max(2, b.height / 4);
    int top_y = std::max(2, b.height / 4);
    int mid1 = b.height / 3;
    int mid2 = b.height * 2 / 3;
    int bottom = 0, top = 0, mid = 0;
    for (int y = 0; y < b.height; ++y) {
        const uchar* row = crop.ptr<uchar>(y);
        for (int x = 0; x < b.width; ++x) {
            if (!row[x]) continue;
            if (y >= bottom_y) ++bottom;
            if (y < top_y) ++top;
            if (y >= mid1 && y < mid2) ++mid;
        }
    }
    f.bottom_density = static_cast<float>(bottom) / nz;
    f.top_density = static_cast<float>(top) / nz;
    f.mid_density = static_cast<float>(mid) / nz;

    // Longest horizontal white run in the top 20% / middle of the glyph.
    // A printed "1" has a narrow flag/stem (top_span ~0.6–0.7); a "2" has a
    // wide curved top (top_span ~0.9).
    int top_span_y = std::max(2, static_cast<int>(b.height * 0.20f));
    int top_max_run = 0;
    for (int y = 0; y < top_span_y; ++y) {
        const uchar* row = crop.ptr<uchar>(y);
        int run = 0;
        for (int x = 0; x < b.width; ++x) {
            if (row[x]) {
                ++run;
                if (run > top_max_run) top_max_run = run;
            } else {
                run = 0;
            }
        }
    }
    f.top_span = static_cast<float>(top_max_run) / std::max(1, b.width);

    // Longest horizontal white run in the bottom 15% of the glyph, divided by
    // the glyph width. A "2" has a full-width bottom bar (~1.0); a "1" has a
    // narrow stem (<0.5); a "0" has two narrow vertical strokes.
    int bottom_span_y = static_cast<int>(b.height * 0.85f);
    int max_run = 0;
    for (int y = bottom_span_y; y < b.height; ++y) {
        const uchar* row = crop.ptr<uchar>(y);
        int run = 0;
        for (int x = 0; x < b.width; ++x) {
            if (row[x]) {
                ++run;
                if (run > max_run) max_run = run;
            } else {
                run = 0;
            }
        }
    }
    f.bottom_span = static_cast<float>(max_run) / std::max(1, b.width);

    cv::Mat flipped;
    cv::flip(crop, flipped, 1);
    cv::Mat inter;
    cv::bitwise_and(crop, flipped, inter);
    int inter_nz = cv::countNonZero(inter);
    f.symmetry = static_cast<float>(inter_nz) / std::max(1, nz);
    return f;
}

cv::Mat DigitRecognizer::normalizeDigit(const cv::Mat& binary, const cv::Rect& box) const {
    if (binary.empty()) return cv::Mat();
    cv::Rect b = box & cv::Rect(0, 0, binary.cols, binary.rows);
    if (b.area() <= 0) return cv::Mat();
    cv::Mat crop = binary(b);
    return centeredResize(crop, 48, 40);
}

int DigitRecognizer::classify(const Features& f, const cv::Mat& normalized,
                              float* confidence) const {
    float template_score[3] = {-1.f, -1.f, -1.f};
    if (normalized.rows == 48 && normalized.cols == 48) {
        for (int d = 0; d < 3; ++d) {
            for (size_t k = 0; k < templates_[d].size(); ++k) {
                cv::Mat res;
                cv::matchTemplate(normalized, templates_[d][k], res, cv::TM_CCOEFF_NORMED);
                float s = res.at<float>(0, 0);
                if (s > template_score[d]) template_score[d] = s;
            }
        }
    }

    int best_d = -1;
    float best_s = -1.f, second_s = -1.f;
    for (int d = 0; d < 3; ++d) {
        if (template_score[d] > best_s) {
            second_s = best_s;
            best_s = template_score[d];
            best_d = d;
        } else if (template_score[d] > second_s) {
            second_s = template_score[d];
        }
    }

    int rule_d = -1;
    float rule_conf = 0.f;
    if (f.holes >= 1 && f.aspect > 0.30f) {
        rule_d = 0;
        rule_conf = 0.94f;
    } else if (f.holes == 0 && f.bottom_span > 0.55f && f.top_span < 0.78f &&
               f.aspect < 0.78f) {
        // Printed "1" has a bottom bar too, but its top is a narrow flag/stem,
        // not the wide curved top of a "2".
        rule_d = 1;
        rule_conf = 0.88f;
    } else if (f.holes == 0 && f.bottom_span > 0.55f) {
        // A full-width bottom bar plus a wide top is the signature of "2".
        rule_d = 2;
        rule_conf = 0.90f;
    } else if (f.aspect < 0.55f && f.bottom_span < 0.50f) {
        // Narrow glyph without a bottom bar: "1".
        rule_d = 1;
        rule_conf = 0.88f;
    } else if (f.aspect < 0.45f) {
        rule_d = 1;
        rule_conf = 0.78f;
    }

    if (std::getenv("COURSE_DEBUG_FEATURES")) {
        std::printf("feat w=%d h=%d asp=%.2f fill=%.2f holes=%d bdens=%.2f bspan=%.2f tspan=%.2f sym=%.2f\n",
                    f.width, f.height, f.aspect, f.fill, f.holes, f.bottom_density,
                    f.bottom_span, f.top_span, f.symmetry);
    }

    int out_d = -1;
    float out_conf = 0.f;

    if (rule_d >= 0 && rule_d == best_d) {
        out_d = rule_d;
        out_conf = std::max(rule_conf, 0.5f * rule_conf + 0.5f * std::max(0.f, best_s));
    } else if (rule_d >= 0 && best_s < 0.35f) {
        // A strong geometric rule (hole / narrow "1" / bottom bar) with no
        // convincing template match: trust the geometry.
        out_d = rule_d;
        out_conf = rule_conf;
    } else if (rule_d >= 0 && best_d >= 0) {
        // Conflict: only override a strong geometric rule with a clearly
        // better template match.
        if (best_s > 0.55f && best_s - std::max(0.f, second_s) > 0.15f) {
            out_d = best_d;
            float margin = std::max(0.f, best_s - std::max(0.f, second_s));
            out_conf = clampValue(0.55f * best_s + 0.45f * margin * 3.f, 0.f, 1.f);
        } else {
            out_d = rule_d;
            out_conf = rule_conf * 0.90f;
        }
    } else if (best_d >= 0 && best_s > 0.20f) {
        out_d = best_d;
        float margin = std::max(0.f, best_s - std::max(0.f, second_s));
        out_conf = clampValue(0.55f * best_s + 0.45f * margin * 3.f, 0.f, 1.f);
    } else if (rule_d >= 0) {
        out_d = rule_d;
        out_conf = rule_conf * 0.70f;
    }

    if (confidence) *confidence = out_conf;
    return out_d;
}

int DigitRecognizer::classifyBinary(const cv::Mat& binary, float* confidence) const {
    if (binary.empty()) {
        if (confidence) *confidence = 0.f;
        return -1;
    }
    cv::Mat bin;
    if (binary.channels() == 3) cv::cvtColor(binary, bin, cv::COLOR_BGR2GRAY);
    else bin = binary;

    if (bin.type() != CV_8UC1) {
        bin.convertTo(bin, CV_8UC1);
    }

    std::vector<cv::Point> nz;
    cv::findNonZero(bin, nz);
    if (nz.empty()) {
        if (confidence) *confidence = 0.f;
        return -1;
    }
    cv::Rect box = cv::boundingRect(nz);
    Features f = computeFeatures(bin, box);
    cv::Mat normalized = normalizeDigit(bin, box);
    return classify(f, normalized, confidence);
}

bool DigitRecognizer::classifyPaperRotations(const cv::Mat& paper, cv::Mat& best_binary,
                                             cv::Rect& best_box, int& digit,
                                             float& confidence) {
    digit = -1;
    confidence = 0.f;
    bool found_any = false;

    // The person holds the paper roughly upright. Prefer the un-rotated warp;
    // rotating a "1" by 180 degrees turns its flag into a bottom bar and can
    // fool a geometry-only classifier into saying "2".
    bool portrait = paper.rows >= paper.cols;
    int order[4];
    if (portrait) {
        order[0] = 0; order[1] = 2; order[2] = 1; order[3] = 3;
    } else {
        order[0] = 1; order[1] = 3; order[2] = 0; order[3] = 2;
    }

    for (int k = 0; k < 4; ++k) {
        int r = order[k];
        cv::Mat rotated;
        if (r == 0) rotated = paper;
        else if (r == 1) cv::rotate(paper, rotated, cv::ROTATE_90_CLOCKWISE);
        else if (r == 2) cv::rotate(paper, rotated, cv::ROTATE_180);
        else cv::rotate(paper, rotated, cv::ROTATE_90_COUNTERCLOCKWISE);

        cv::Mat bin;
        cv::Rect box;
        if (!findDigitInside(rotated, bin, box)) continue;
        found_any = true;

        Features f = computeFeatures(bin, cv::Rect(0, 0, bin.cols, bin.rows));
        cv::Mat normalized = normalizeDigit(bin, cv::Rect(0, 0, bin.cols, bin.rows));
        float conf = 0.f;
        int d = classify(f, normalized, &conf);

        if (k == 0 && d >= 0 && conf >= 0.55f) {
            digit = d;
            confidence = conf;
            best_binary = bin;
            best_box = box;
            return true;
        }
        if (conf > confidence) {
            confidence = conf;
            digit = d;
            best_binary = bin;
            best_box = box;
        }
    }
    return found_any;
}

DigitObservation DigitRecognizer::detect(const cv::Mat& bgr) {
    DigitObservation obs;
    if (bgr.empty()) return obs;

    const int W = bgr.cols;
    const int H = bgr.rows;

    // The target is usually held close to the camera. Try the large dark
    // digit itself first: this avoids a false "paper" quad on the bright wall
    // or a paper edge stealing the detection.
    cv::Mat bin;
    cv::Rect box;
    float size_norm = 0.f;
    if (findDigitDirect(bgr, bin, box, size_norm)) {
        Features f = computeFeatures(bin, cv::Rect(0, 0, bin.cols, bin.rows));
        cv::Mat normalized = normalizeDigit(bin, cv::Rect(0, 0, bin.cols, bin.rows));
        float conf = 0.f;
        int d = classify(f, normalized, &conf);
        if (d >= 0) {
            obs.found = true;
            obs.digit = d;
            obs.confidence = conf;
            obs.box = cv::Rect2f(static_cast<float>(box.x), static_cast<float>(box.y),
                                 static_cast<float>(box.width), static_cast<float>(box.height));
            obs.center = cv::Point2f(box.x + box.width * 0.5f, box.y + box.height * 0.5f);
            obs.size_norm = size_norm;
            obs.binary = normalized;
            return obs;
        }
    }

    cv::Mat paper;
    cv::Rect paper_box;
    if (findPaper(bgr, paper, paper_box)) {
        cv::Mat best_bin;
        cv::Rect best_box;
        int d = -1;
        float conf = 0.f;
        bool any_digit = classifyPaperRotations(paper, best_bin, best_box, d, conf);

        obs.found = true;
        obs.digit = d;
        obs.confidence = conf;
        obs.box = cv::Rect2f(static_cast<float>(paper_box.x), static_cast<float>(paper_box.y),
                             static_cast<float>(paper_box.width), static_cast<float>(paper_box.height));
        obs.center = cv::Point2f(paper_box.x + paper_box.width * 0.5f,
                                 paper_box.y + paper_box.height * 0.5f);
        obs.size_norm = paper_box.height / static_cast<float>(H);
        obs.paper = paper;

        if (any_digit && !best_bin.empty()) {
            obs.binary = normalizeDigit(best_bin, cv::Rect(0, 0, best_bin.cols, best_bin.rows));
            return obs;
        }
        if (!any_digit) {
            // Paper found but no digit visible: still a valid tracking target.
            return obs;
        }
    }

    if (findDigitDirect(bgr, bin, box, size_norm)) {
        Features f = computeFeatures(bin, cv::Rect(0, 0, bin.cols, bin.rows));
        cv::Mat normalized = normalizeDigit(bin, cv::Rect(0, 0, bin.cols, bin.rows));
        float conf = 0.f;
        int d = classify(f, normalized, &conf);

        obs.found = true;
        obs.digit = d;
        obs.confidence = conf;
        obs.box = cv::Rect2f(static_cast<float>(box.x), static_cast<float>(box.y),
                             static_cast<float>(box.width), static_cast<float>(box.height));
        obs.center = cv::Point2f(box.x + box.width * 0.5f, box.y + box.height * 0.5f);
        obs.size_norm = size_norm;
        obs.binary = normalized;
    }

    return obs;
}

}  // namespace course
