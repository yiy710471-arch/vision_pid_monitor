#include "frame_queue.h"

FrameQueue::FrameQueue(std::size_t capacity, OverflowPolicy policy)
    : capacity_(capacity == 0 ? 1 : capacity), policy_(policy), closed_(false), dropped_(0) {}

FrameQueue::~FrameQueue()
{
    close();
}

int FrameQueue::push(Frame frame)
{
    std::unique_lock<std::mutex> lock(mutex_);
    int dropped_now = 0;

    if (policy_ == OverflowPolicy::Block) {
        /* 离线模式：满则等待，绝不丢帧 */
        while (!closed_ && queue_.size() >= capacity_) {
            not_full_.wait(lock);
        }
        if (closed_) {
            return -1;
        }
    }

    if (queue_.size() >= capacity_) {
        /* 实时模式：丢弃最旧的一帧，把位置留给最新画面 */
        queue_.pop_front();
        ++dropped_;
        dropped_now = 1;
        not_full_.notify_one();
    }

    queue_.push_back(std::move(frame));
    not_empty_.notify_one();

    return dropped_now;
}

bool FrameQueue::pop(Frame& out)
{
    std::unique_lock<std::mutex> lock(mutex_);

    while (!closed_ && queue_.empty()) {
        not_empty_.wait(lock);
    }

    if (queue_.empty()) {
        /* 已关闭且取空：不会再有数据 */
        return false;
    }

    out = std::move(queue_.front());
    queue_.pop_front();
    not_full_.notify_one();

    return true;
}

void FrameQueue::close()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        closed_ = true;
    }
    /* 两个条件变量都要唤醒，否则等待方可能永久阻塞 */
    not_empty_.notify_all();
    not_full_.notify_all();
}

bool FrameQueue::closed() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return closed_;
}

unsigned long long FrameQueue::dropped() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return dropped_;
}

std::size_t FrameQueue::size() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return queue_.size();
}
