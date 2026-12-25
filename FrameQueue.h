#ifndef FRAME_QUEUE_H
#define FRAME_QUEUE_H

#include <condition_variable>
#include <cstddef>
#include <deque>
#include <mutex>

#include <opencv2/core.hpp>

/* 一帧数据：图像 + 采集时间戳（毫秒） */
struct Frame {
    cv::Mat image;
    double timestamp_ms = 0.0;
};

/* 队列满时的处理策略 */
enum class OverflowPolicy {
    Block,     /* 阻塞等待空位，不丢帧 —— 离线视频用，保证逐帧不丢 */
    DropOldest /* 丢弃最旧的一帧 —— 实时摄像头用，保证只有最新画面 */
};

/*
 * 轻量线程安全有界队列（生产者-消费者）。
 *
 * 设计要点：
 *   - 定长容量，满时按 OverflowPolicy 处理；
 *   - 用 mutex + 两个 condition_variable 实现空/满等待；
 *   - close() 会置位标志并 notify_all，使阻塞中的生产者和消费者立即返回，
 *     避免退出时卡死。
 */
class FrameQueue {
public:
    FrameQueue(std::size_t capacity, OverflowPolicy policy);
    ~FrameQueue();

    FrameQueue(const FrameQueue&) = delete;
    FrameQueue& operator=(const FrameQueue&) = delete;

    /*
     * 生产者入队。
     * 返回被丢弃的帧数（DropOldest 下可能为 1，其余为 0）；
     * 队列已关闭时返回 -1，调用方应结束采集。
     */
    int push(Frame frame);

    /*
     * 消费者出队。成功返回 true。
     * 队列已关闭且已取空时返回 false，表示不会再有数据。
     */
    bool pop(Frame& out);

    /* 关闭队列：唤醒所有阻塞线程，之后 push 一律失败 */
    void close();

    bool closed() const;

    /* 累计丢弃帧数（原子读） */
    unsigned long long dropped() const;

    std::size_t size() const;

private:
    mutable std::mutex mutex_;
    std::condition_variable not_empty_;
    std::condition_variable not_full_;
    std::deque<Frame> queue_;
    std::size_t capacity_;
    OverflowPolicy policy_;
    bool closed_;
    unsigned long long dropped_;
};

#endif  // FRAME_QUEUE_H
