/**
* @file source.h
* @author lyh
* @date 2026-10-30
* @brief 通用传感器读取包装
*
* 使用「读函数指针 + void* 上下文」接入真实驱动:
*   - 兼容 C HAL、C++ 驱动和裸机全局对象;
*   - 不使用 std::function, 不产生动态分配;
*   - 库内不提供任何模拟/随机数据源。
*
* 回调返回 false 表示本拍没有有效数据, 上层应跳过对应观测。
*/

#ifndef LOCATOR_SENSOR_SOURCE_H_
#define LOCATOR_SENSOR_SOURCE_H_

namespace locator::sensor
{

/**
 * @brief 通用只读数据源
 *
 * 只保存一个函数指针和上下文指针, 因此对象很小且不会分配内存。
 * 真实驱动、C HAL、裸机全局对象都可以通过 Bind() 注入。
 */
template <typename Sample>
class Source
{
public:
    // context 为调用方提供的硬件对象指针, sample 为输出缓冲
    using ReadFunction = bool (*)(void* context, Sample* sample);

    Source() = default;

    /**
     * @brief 构造并立即绑定读取函数
     */
    Source(ReadFunction read, void* context)
        : read_(read)
        , context_(context)
    {
    }

    /**
     * @brief 绑定读取函数与上下文; read 为空表示解除绑定
     */
    void Bind(ReadFunction read, void* context = nullptr)
    {
        read_ = read;
        context_ = context;
    }

    /**
     * @brief 读取一帧样本
     *
     * @return 未绑定、sample 为空或回调返回 false 时返回 false
     */
    bool Read(Sample* sample) const
    {
        if (read_ == nullptr || sample == nullptr)
        {
            return false;
        }
        return read_(context_, sample);
    }

    /**
     * @brief 是否已绑定读取函数
     */
    bool IsBound() const { return read_ != nullptr; }

private:
    ReadFunction read_ = nullptr;
    void* context_ = nullptr;
};

} // namespace locator::sensor

#endif
