#pragma once

#include <opencv2/core.hpp>
#include <string>
#include <vector>
#include "course_project/config.h"
#include "course_project/types.h"

namespace course {

class DigitRecognizer {
public:
    explicit DigitRecognizer(const DigitParams& params);

    bool loadTemplates(const std::string& dir, std::string* error);

    DigitObservation detect(const cv::Mat& bgr);

    // Exposed for offline unit tests.
    int classifyBinary(const cv::Mat& binary, float* confidence) const;

private:
    struct Features {
        int width = 0;
        int height = 0;
        float aspect = 0.f;
        float fill = 0.f;
        int holes = 0;
        float bottom_density = 0.f;
        float bottom_span = 0.f;
        float top_span = 0.f;
        float top_density = 0.f;
        float mid_density = 0.f;
        float symmetry = 0.f;
    };

    bool findPaper(const cv::Mat& bgr, cv::Mat& paper, cv::Rect& paper_box);
    bool findDigitInside(const cv::Mat& paper, cv::Mat& binary, cv::Rect& digit_box);
    bool findDigitDirect(const cv::Mat& bgr, cv::Mat& binary, cv::Rect& digit_box,
                         float& size_norm);
    bool classifyPaperRotations(const cv::Mat& paper, cv::Mat& best_binary,
                                cv::Rect& best_box, int& digit, float& confidence);
    Features computeFeatures(const cv::Mat& binary, const cv::Rect& box) const;
    cv::Mat normalizeDigit(const cv::Mat& binary, const cv::Rect& box) const;
    int classify(const Features& f, const cv::Mat& normalized, float* confidence) const;

    DigitParams p_;
    std::vector<cv::Mat> templates_[3];
};

}  // namespace course
