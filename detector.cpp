#include "detector.h"

#include <algorithm>
#include <cmath>

#include <opencv2/imgproc.hpp>

namespace {

const int kInputSize = 640;      // YOLOv8n 输入边长
const int kCocoBottle = 39;      // COCO 类别：瓶子
const int kCocoCup = 41;         // COCO 类别：杯子
const cv::Scalar kPadColor(114, 114, 114);

/*
 * 等比缩放 + 灰边填充到 640x640。
 * 输出 scale（缩放比）与 pad_x / pad_y（左侧、顶部填充量），
 * 用于把网络坐标还原回原图坐标。
 */
cv::Mat letterbox(const cv::Mat& src, float& scale, int& pad_x, int& pad_y)
{
    const int w = src.cols;
    const int h = src.rows;

    scale = std::min(static_cast<float>(kInputSize) / static_cast<float>(w),
                     static_cast<float>(kInputSize) / static_cast<float>(h));

    const int new_w = static_cast<int>(std::round(w * scale));
    const int new_h = static_cast<int>(std::round(h * scale));

    cv::Mat resized;
    cv::resize(src, resized, cv::Size(new_w, new_h));

    const int dw = kInputSize - new_w;
    const int dh = kInputSize - new_h;
    pad_x = dw / 2;
    pad_y = dh / 2;

    cv::Mat out;
    cv::copyMakeBorder(resized, out, pad_y, dh - pad_y, pad_x, dw - pad_x,
                       cv::BORDER_CONSTANT, kPadColor);
    return out;
}

}  // namespace

BottleCupDetector::BottleCupDetector()
    : conf_(0.25f), nms_(0.45f), ready_(false) {}

bool BottleCupDetector::load(const std::string& onnx_path, float conf_threshold, float nms_threshold)
{
    conf_ = conf_threshold;
    nms_ = nms_threshold;

    try {
        net_ = cv::dnn::readNetFromONNX(onnx_path);
    } catch (const cv::Exception&) {
        ready_ = false;
        return false;
    }

    if (net_.empty()) {
        ready_ = false;
        return false;
    }

    /* 使用 CPU 后端，稳定且无需额外配置 */
    net_.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
    net_.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);

    ready_ = true;
    return true;
}

std::vector<Detection> BottleCupDetector::detect(const cv::Mat& frame)
{
    std::vector<Detection> result;
    if (!ready_ || frame.empty()) {
        return result;
    }

    float scale = 1.0f;
    int pad_x = 0;
    int pad_y = 0;
    cv::Mat lb = letterbox(frame, scale, pad_x, pad_y);

    cv::Mat blob = cv::dnn::blobFromImage(lb, 1.0 / 255.0,
                                          cv::Size(kInputSize, kInputSize),
                                          cv::Scalar(), true, false);
    net_.setInput(blob);
    cv::Mat out = net_.forward();

    /* 统一成 “属性 x 锚点” 的行主序矩阵：
       YOLOv8 输出通常是 [1, 4+nc, 8400]，也兼容 [1, 8400, 4+nc] */
    cv::Mat raw = out.isContinuous() ? out : out.clone();
    cv::Mat pred;
    if (raw.dims == 3) {
        const int d1 = raw.size[1];
        const int d2 = raw.size[2];
        pred = raw.reshape(1, d1);
        if (d1 > d2) {
            cv::Mat transposed;
            cv::transpose(pred, transposed);
            pred = transposed;
        }
    } else if (raw.dims == 2) {
        pred = raw;
        if (pred.rows > pred.cols) {
            cv::Mat transposed;
            cv::transpose(pred, transposed);
            pred = transposed;
        }
    } else {
        return result;
    }

    const int attr = pred.rows;           // 4 + 类别数
    const int num_anchors = pred.cols;    // 8400
    if (attr < 5 || num_anchors < 1) {
        return result;
    }
    const int num_classes = attr - 4;

    /* 预先取好每行首地址，避免内层循环反复计算 */
    std::vector<const float*> rows(static_cast<size_t>(attr));
    for (int r = 0; r < attr; ++r) {
        rows[static_cast<size_t>(r)] = pred.ptr<float>(r);
    }

    std::vector<cv::Rect> boxes;
    std::vector<float> scores;
    std::vector<int> ids;

    for (int j = 0; j < num_anchors; ++j) {
        float best_score = 0.0f;
        int best_cls = -1;
        for (int c = 0; c < num_classes; ++c) {
            const float s = rows[static_cast<size_t>(4 + c)][j];
            if (s > best_score) {
                best_score = s;
                best_cls = c;
            }
        }

        if (best_cls < 0 || best_score < conf_) {
            continue;
        }
        /* 只保留 bottle / cup */
        if (best_cls != kCocoBottle && best_cls != kCocoCup) {
            continue;
        }

        const float cx = rows[0][j];
        const float cy = rows[1][j];
        const float bw = rows[2][j];
        const float bh = rows[3][j];

        /* 去掉 padding 再除以缩放比，还原到原图坐标 */
        float x1 = (cx - bw * 0.5f - static_cast<float>(pad_x)) / scale;
        float y1 = (cy - bh * 0.5f - static_cast<float>(pad_y)) / scale;
        float w = bw / scale;
        float h = bh / scale;

        x1 = std::max(0.0f, std::min(x1, static_cast<float>(frame.cols - 1)));
        y1 = std::max(0.0f, std::min(y1, static_cast<float>(frame.rows - 1)));
        w = std::min(w, static_cast<float>(frame.cols) - x1);
        h = std::min(h, static_cast<float>(frame.rows) - y1);
        if (w < 1.0f || h < 1.0f) {
            continue;
        }

        boxes.push_back(cv::Rect(cv::Point(static_cast<int>(x1), static_cast<int>(y1)),
                                 cv::Size(static_cast<int>(w), static_cast<int>(h))));
        scores.push_back(best_score);
        ids.push_back(best_cls);
    }

    /* 按类别分别做 NMS，避免不同类别互相抑制 */
    std::vector<int> keep_all_idx;
    const int classes[2] = {kCocoBottle, kCocoCup};
    for (int ci = 0; ci < 2; ++ci) {
        std::vector<cv::Rect> cls_boxes;
        std::vector<float> cls_scores;
        std::vector<int> cls_map;

        for (size_t i = 0; i < boxes.size(); ++i) {
            if (ids[i] == classes[ci]) {
                cls_boxes.push_back(boxes[i]);
                cls_scores.push_back(scores[i]);
                cls_map.push_back(static_cast<int>(i));
            }
        }
        if (cls_boxes.empty()) {
            continue;
        }

        std::vector<int> kept;
        cv::dnn::NMSBoxes(cls_boxes, cls_scores, conf_, nms_, kept);
        for (size_t k = 0; k < kept.size(); ++k) {
            keep_all_idx.push_back(cls_map[static_cast<size_t>(kept[k])]);
        }
    }

    for (size_t i = 0; i < keep_all_idx.size(); ++i) {
        const int idx = keep_all_idx[i];
        Detection d;
        d.box = boxes[static_cast<size_t>(idx)];
        d.conf = scores[static_cast<size_t>(idx)];
        d.class_id = ids[static_cast<size_t>(idx)];
        d.label = (d.class_id == kCocoBottle) ? "bottle" : "cup";
        d.center = cv::Point2f(d.box.x + d.box.width * 0.5f,
                               d.box.y + d.box.height * 0.5f);
        result.push_back(d);
    }

    return result;
}

bool pick_primary(const std::vector<Detection>& dets, Detection& out, float min_conf)
{
    bool found = false;
    size_t best = 0;
    int best_area = 0;

    for (size_t i = 0; i < dets.size(); ++i) {
        /* 置信度门限：低置信度的框直接判为无效 */
        if (dets[i].conf < min_conf) {
            continue;
        }
        const int area = dets[i].box.width * dets[i].box.height;
        if (!found || area > best_area) {
            found = true;
            best_area = area;
            best = i;
        }
    }

    if (!found) {
        return false;
    }
    out = dets[best];
    return true;
}
