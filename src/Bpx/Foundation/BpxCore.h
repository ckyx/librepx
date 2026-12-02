
#ifndef __BpxCore_H__
#define __BpxCore_H__
#include <cstdint>
#include "BpxNs.h"

namespace BpxNsFoundation
{

using BpxId = std::uint64_t;

/// 图/仓储的身份令牌：拓扑实体只在同一令牌内按 Id 比较身份（0 表示未归属任何图）
using BpxGraphToken = std::uint64_t;

}  // namespace BpxNsFoundation
#endif //__BpxCore_H__

