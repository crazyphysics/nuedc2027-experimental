#pragma once

#include <cstddef>
#include <cstdint>

namespace alg
{
//


// 固定容量的环形队列(FIFO), 内部数组静态分配, 无任何堆内存操作
// 非线程安全: 若在中断和主循环之间共享, 调用方需自行加临界区保护
// 队满时push()拒绝新元素并返回false(丢弃最新数据), 不做覆盖
template <typename T, size_t Capacity>
class StaticQueue
{
    static_assert(Capacity > 0, "StaticQueue capacity must be > 0");

public:
    StaticQueue() = default;

    // 入队一个元素; 队满返回false, 元素被丢弃, 队列内容不变
    bool push(const T& item)
    {
        if (full())
        {
            return false;
        }

        buffer_[tail_] = item;
        tail_ = static_cast<size_t>((tail_ + 1) % Capacity);
        ++count_;

        return true;
    }

    // 出队一个元素到out_item; 队空返回false, out_item不被修改
    bool pop(T* out_item)
    {
        if (empty())
        {
            return false;
        }

        *out_item = buffer_[head_];
        head_ = static_cast<size_t>((head_ + 1) % Capacity);
        --count_;

        return true;
    }

    // 查看队首元素但不出队; 队空返回false
    bool peek(T* out_item) const
    {
        if (empty())
        {
            return false;
        }

        *out_item = buffer_[head_];
        return true;
    }

    bool empty() const
    {
        return count_ == 0;
    }

    bool full() const
    {
        return count_ == Capacity;
    }

    size_t size() const
    {
        return count_;
    }

    size_t capacity() const
    {
        return Capacity;
    }

    void clear()
    {
        head_ = 0;
        tail_ = 0;
        count_ = 0;
    }

private:
    T buffer_[Capacity];
    size_t head_ = 0;   // 下一个待出队的位置
    size_t tail_ = 0;   // 下一个待写入的位置
    size_t count_ = 0;  // 当前元素数量
};

} // namespace alg

