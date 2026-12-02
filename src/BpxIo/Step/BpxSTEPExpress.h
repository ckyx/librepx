/**
 * @file    BpxSTEPExpress.h
 * @brief   STEP EXPRESS 实体名称与分类辅助
 * @ingroup BpxIo
 */
#ifndef BPX_IO_STEP_EXPRESS_H_INCLUDED
#define BPX_IO_STEP_EXPRESS_H_INCLUDED

#include <string>
#include "BpxNs.h"

namespace BpxNsIo
{

    bool IsTopologyEntity(const std::string& type);
    bool IsGeometryEntity(const std::string& type);
    bool IsCurveEntity(const std::string& type);
    bool IsSurfaceEntity(const std::string& type);
    bool IsShapeRepresentation(const std::string& type);
    bool IsSolidEntity(const std::string& type);
    bool IsShellEntity(const std::string& type);

}  // namespace BpxNsIo
#endif // BPX_IO_STEP_EXPRESS_H_INCLUDED
