#ifndef VISION_DETECTOR_H
#define VISION_DETECTOR_H

#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/dnn.hpp>

/* 单个检测目标：框、置信度、类别、中心点 */
struct Detection {
    cv::Rect box;
    float conf;
    int class_id;
    std::string label;
    cv::Point2f center;
};

/*
 * YOLOv8n(ONNX) 检测器，只保留 COCO 中的 bottle(39) / cup(41) 两类。
 * 内部完成 letterbox 预处理、输出解码与 NMS。
 */
class BottleCupDetector {
public:
    BottleCupDetector();

    /* 读取 yolov8n.onnx，成功返回 true */
    bool load(const std::string& onnx_path, float conf_threshold = 0.25f, float nms_threshold = 0.45f);

    bool ready() const { return ready_; }

    /* 对一帧图像做检测，坐标已还原到原图尺寸 */
    std::vector<Detection> detect(const cv::Mat& frame);

    float conf_threshold() const { return conf_; }
    void set_conf_threshold(float v) { conf_ = v; }

private:
    cv::dnn::Net net_;
    float conf_;
    float nms_;
    bool ready_;
};

/*
 * 从检测结果中挑出面积最大的目标，找到返回 true。
 * 低于 min_conf 的检测视为无效并直接忽略。
 * 这里的 min_conf 只是调用方传入的筛选阈值，迟滞逻辑由 Tracker 维护，
 * 本函数保持单一职责：按给定阈值挑框。
 */
bool pick_primary(const std::vector<Detection>& dets, Detection& out, float min_conf = 0.30f);

#endif  // VISION_DETECTOR_H
