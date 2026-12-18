/**
 * @file    drv_irq.h
 * @author  lyh
 * @date    2026-11-28
 * @brief   临界区 RAII 守卫
 */
#ifndef DRV_IRQ_H
#define DRV_IRQ_H

#include <cstdint>

#include "ti_msp_dl_config.h"

namespace drv
{

// 构造时关中断并保存原 PRIMASK, 析构时恢复
// 用法:
//   {
//       drv::IrqGuard guard;
//       // 临界区
//   }
class IrqGuard
{
public:
    IrqGuard()
    {
        primask_ = __get_PRIMASK();
        __disable_irq();
    }

    ~IrqGuard()
    {
        __set_PRIMASK(primask_);
    }

    IrqGuard(const IrqGuard &) = delete;
    IrqGuard &operator=(const IrqGuard &) = delete;

private:
    uint32_t primask_;
};

} // namespace drv

#endif // DRV_IRQ_H
