/**
 * @file  BpxCurve3d.cpp
 * @brief BpxCurve3d 的编译期契约校验
 *
 * 抽象基类没有可执行代码，本翻译单元只承载「接口不变式」的静态断言：
 * 一旦有人把基类改成可实例化、或去掉虚析构，编译期即失败，而不是等到
 * 运行时通过基类指针删除对象才出现未定义行为。
 */
#include "BpxCurve3d.h"

#include <type_traits>
#include "BpxNs.h"

namespace BpxNsGeometry
{

static_assert(std::is_abstract<BpxCurve3d>::value,
              "BpxCurve3d 必须保持抽象：曲线只能由派生类（如 BpxLine3d）实现");

static_assert(std::has_virtual_destructor<BpxCurve3d>::value,
              "BpxCurve3d 必须具备虚析构：通过基类指针 delete 派生对象时必须安全");
}  // namespace BpxNsGeometry

