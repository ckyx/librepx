/**
 * @file  BpxCurve2d.cpp
 * @brief BpxCurve2d 编译期契约
 */
#include "BpxCurve2d.h"

#include <type_traits>
#include "BpxNs.h"

namespace BpxNsGeometry
{

static_assert(std::is_abstract<BpxCurve2d>::value,
              "BpxCurve2d 必须保持抽象");

static_assert(std::has_virtual_destructor<BpxCurve2d>::value,
              "BpxCurve2d 必须具备虚析构");
}  // namespace BpxNsGeometry

