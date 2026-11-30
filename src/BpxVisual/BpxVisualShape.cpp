/**
 * @file    BpxVisualShape.cpp
 * @brief   按实体类型收集折线、端点与三角网格
 */
#include "BpxVisualShape.h"
#include "BpxShape.h"

#include "BpxTpCoEdge.h"
#include "BpxTpCompound.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxTpShell.h"
#include "BpxTpSolid.h"
#include "BpxTpVertex.h"
#include "BpxTpWire.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace
{
/// 包围盒累加器：第一个点负责初始化，其余点做 min/max
struct Bounds
{
    BpxVec3f Min = BpxVec3f(0.0f, 0.0f, 0.0f);
    BpxVec3f Max = BpxVec3f(0.0f, 0.0f, 0.0f);
    bool HasGeometry = false;

    void Add(float x, float y, float z) noexcept
    {
        if (!HasGeometry)
        {
            Min = BpxVec3f(x, y, z);
            Max = Min;
            HasGeometry = true;
            return;
        }

        Min.X = std::min(Min.X, x);
        Min.Y = std::min(Min.Y, y);
        Min.Z = std::min(Min.Z, z);

        Max.X = std::max(Max.X, x);
        Max.Y = std::max(Max.Y, y);
        Max.Z = std::max(Max.Z, z);
    }

    void Add(const BpxPoint3d& point) noexcept
    {
        Add(static_cast<float>(point.X()),
            static_cast<float>(point.Y()),
            static_cast<float>(point.Z()));
    }

    /// 并入一个已有包围盒（例如三角网格的包围盒）
    void Merge(const BpxVec3f& min, const BpxVec3f& max) noexcept
    {
        Add(min.X, min.Y, min.Z);
        Add(max.X, max.Y, max.Z);
    }
};

void Push(std::vector<float>& target, const BpxPoint3d& point)
{
    target.push_back(static_cast<float>(point.X()));
    target.push_back(static_cast<float>(point.Y()));
    target.push_back(static_cast<float>(point.Z()));
}

/**
 * @brief 把一段曲线按参数均匀采样成折线，追加到 target
 * @param ascending true 表示从 firstParameter 走到 lastParameter，false 反之
 */
void AppendEdgePolyline(std::vector<float>& target,
                        const BpxTpEdge& edge,
                        bool ascending,
                        int segments)
{
    const double first = edge.FirstParameter();
    const double last = edge.LastParameter();

    const double from = ascending ? first : last;
    const double to = ascending ? last : first;

    const double step = (to - from) / static_cast<double>(segments);

    BpxPoint3d previous = edge.Curve().Value(from);

    for (int index = 1; index <= segments; ++index)
    {
        const double parameter = (index == segments) ? to : from + step * index;
        const BpxPoint3d sample = edge.Curve().Value(parameter);

        // 线段成对压入：上一点与当前点
        Push(target, previous);
        Push(target, sample);

        previous = sample;
    }
}

/// 顶点位置既是端点，也用于包围盒
void AppendVertexPoint(std::vector<float>& points, Bounds& bounds, const BpxTpVertex& vertex)
{
    const BpxPoint3d point = vertex.Point();

    Push(points, point);
    bounds.Add(point);
}

/// 追加一个环（各 CoEdge 的折线 + 各 CoEdge 端点）
void AppendWire(std::vector<float>& lines,
                std::vector<float>& points,
                Bounds& bounds,
                const BpxTpWire& wire,
                int segments)
{
    for (std::size_t i = 0; i < wire.CoEdgeCount(); ++i)
    {
        const BpxTpCoEdge& coEdge = wire.GetCoEdge(i);

        // CoEdge 方向与边自身方向一致时才沿参数增向走
        const bool ascending = (coEdge.Orientation() == coEdge.GetEdge().Orientation());

        AppendEdgePolyline(lines, coEdge.GetEdge(), ascending, segments);

        AppendVertexPoint(points, bounds, coEdge.StartVertex());
        AppendVertexPoint(points, bounds, coEdge.EndVertex());
    }
}
}  // namespace

std::size_t BpxVisualShape::LineVertexCount() const noexcept
{
    return LinePositions.size() / 3;
}

std::size_t BpxVisualShape::PointVertexCount() const noexcept
{
    return PointPositions.size() / 3;
}

BpxVec3f BpxVisualShape::Center() const noexcept
{
    if (!HasGeometry)
    {
        return BpxVec3f(0.0f, 0.0f, 0.0f);
    }

    return BpxVec3f((Min.X + Max.X) * 0.5f,
                    (Min.Y + Max.Y) * 0.5f,
                    (Min.Z + Max.Z) * 0.5f);
}

float BpxVisualShape::Radius() const noexcept
{
    if (!HasGeometry)
    {
        return 1.0f;
    }

    const BpxVec3f half((Max.X - Min.X) * 0.5f,
                        (Max.Y - Min.Y) * 0.5f,
                        (Max.Z - Min.Z) * 0.5f);

    const float length = std::sqrt(BpxDot(half, half));

    // 退化到单点或单线时给一个正半径，避免相机贴着几何导致裁剪
    return length > 0.0f ? length : 1.0f;
}

BpxVisualShape::BpxVisualShape(const BpxTpShape* shape, int segmentsPerEdge, double linearDeflection)
{
    Rebuild(shape, segmentsPerEdge, linearDeflection);
}

void BpxVisualShape::Rebuild(const BpxTpShape* shape, int segmentsPerEdge, double linearDeflection)
{
    if (segmentsPerEdge < 1)
    {
        throw std::invalid_argument("BpxVisualShape: segmentsPerEdge must be >= 1");
    }

    if (!std::isfinite(linearDeflection) || linearDeflection <= 0.0)
    {
        throw std::invalid_argument("BpxVisualShape: linearDeflection must be a finite positive value");
    }

    Mesh = BpxTriangleMesh();
    LinePositions.clear();
    PointPositions.clear();
    Min = BpxVec3f(0.0f, 0.0f, 0.0f);
    Max = BpxVec3f(0.0f, 0.0f, 0.0f);
    HasGeometry = false;

    if (shape == nullptr || shape->IsNull())
    {
        return;
    }

    Bounds bounds;

    switch (shape->ShapeType())
    {
    case BpxShapeType::Vertex:
    {
        const auto* vertex = dynamic_cast<const BpxTpVertex*>(shape);

        if (vertex != nullptr)
        {
            AppendVertexPoint(PointPositions, bounds, *vertex);
        }

        break;
    }

    case BpxShapeType::Edge:
    {
        const auto* edge = dynamic_cast<const BpxTpEdge*>(shape);

        if (edge != nullptr)
        {
            AppendEdgePolyline(LinePositions, *edge, true, segmentsPerEdge);
            AppendVertexPoint(PointPositions, bounds, edge->StartVertex());
            AppendVertexPoint(PointPositions, bounds, edge->EndVertex());
        }

        break;
    }

    case BpxShapeType::CoEdge:
    {
        const auto* coEdge = dynamic_cast<const BpxTpCoEdge*>(shape);

        if (coEdge != nullptr)
        {
            const BpxTpEdge& edge = coEdge->GetEdge();

            const bool ascending = (coEdge->Orientation() == edge.Orientation());

            AppendEdgePolyline(LinePositions, edge, ascending, segmentsPerEdge);
            AppendVertexPoint(PointPositions, bounds, coEdge->StartVertex());
            AppendVertexPoint(PointPositions, bounds, coEdge->EndVertex());
        }

        break;
    }

    case BpxShapeType::Wire:
    {
        const auto* wire = dynamic_cast<const BpxTpWire*>(shape);

        if (wire != nullptr)
        {
            AppendWire(LinePositions, PointPositions, bounds, *wire, segmentsPerEdge);
        }

        break;
    }

    case BpxShapeType::Face:
    {
        const auto* face = dynamic_cast<const BpxTpFace*>(shape);

        if (face != nullptr)
        {
            AppendWire(LinePositions, PointPositions, bounds, face->OuterWire(), segmentsPerEdge);

            for (std::size_t i = 0; i < face->InnerWireCount(); ++i)
            {
                AppendWire(LinePositions, PointPositions, bounds, face->GetInnerWire(i), segmentsPerEdge);
            }

            Mesh = BpxMeshBuilder::FromFace(
                *face, linearDeflection, segmentsPerEdge);
        }

        break;
    }

    case BpxShapeType::Shell:
    {
        const auto* shell = dynamic_cast<const BpxTpShell*>(shape);

        if (shell != nullptr)
        {
            for (std::size_t i = 0; i < shell->FaceCount(); ++i)
            {
                const BpxTpFace& face = shell->GetFace(i);

                AppendWire(LinePositions, PointPositions, bounds, face.OuterWire(), segmentsPerEdge);

                for (std::size_t inner = 0; inner < face.InnerWireCount(); ++inner)
                {
                    AppendWire(LinePositions, PointPositions, bounds, face.GetInnerWire(inner), segmentsPerEdge);
                }
            }

            Mesh = BpxMeshBuilder::FromShell(
                *shell, linearDeflection, segmentsPerEdge);
        }

        break;
    }

    case BpxShapeType::Solid:
    {
        const auto* solid = dynamic_cast<const BpxTpSolid*>(shape);

        if (solid != nullptr)
        {
            const BpxTpShell& shell = solid->OuterShell();

            for (std::size_t i = 0; i < shell.FaceCount(); ++i)
            {
                const BpxTpFace& face = shell.GetFace(i);

                AppendWire(LinePositions, PointPositions, bounds, face.OuterWire(), segmentsPerEdge);

                for (std::size_t inner = 0; inner < face.InnerWireCount(); ++inner)
                {
                    AppendWire(LinePositions, PointPositions, bounds, face.GetInnerWire(inner), segmentsPerEdge);
                }
            }

            Mesh = BpxMeshBuilder::FromSolid(
                *solid, linearDeflection, segmentsPerEdge);
        }

        break;
    }

    case BpxShapeType::Compound:
    {
        // 复合体自己没有几何：逐个合并子形状的可视化数据。
        // 直接引用自身的子形状会被跳过，避免无限递归。
        const auto* compound = dynamic_cast<const BpxTpCompound*>(shape);

        if (compound != nullptr)
        {
            for (std::size_t i = 0; i < compound->ShapeCount(); ++i)
            {
                const BpxTpShape& child = compound->GetShape(i);

                if (&child == shape)
                {
                    continue;
                }

                BpxVisualShape childVisual(&child, segmentsPerEdge, linearDeflection);

                if (!childVisual.HasGeometry)
                {
                    continue;
                }

                LinePositions.insert(LinePositions.end(),
                                     childVisual.LinePositions.begin(),
                                     childVisual.LinePositions.end());

                PointPositions.insert(PointPositions.end(),
                                      childVisual.PointPositions.begin(),
                                      childVisual.PointPositions.end());

                bounds.Merge(childVisual.Min, childVisual.Max);

                if (childVisual.Mesh.HasGeometry)
                {
                    Mesh.Positions.insert(Mesh.Positions.end(),
                                          childVisual.Mesh.Positions.begin(),
                                          childVisual.Mesh.Positions.end());

                    Mesh.Normals.insert(Mesh.Normals.end(),
                                        childVisual.Mesh.Normals.begin(),
                                        childVisual.Mesh.Normals.end());

                    if (!Mesh.HasGeometry)
                    {
                        Mesh.Min = childVisual.Mesh.Min;
                        Mesh.Max = childVisual.Mesh.Max;
                        Mesh.HasGeometry = true;
                    }
                    else
                    {
                        Mesh.Min.X = std::min(Mesh.Min.X, childVisual.Mesh.Min.X);
                        Mesh.Min.Y = std::min(Mesh.Min.Y, childVisual.Mesh.Min.Y);
                        Mesh.Min.Z = std::min(Mesh.Min.Z, childVisual.Mesh.Min.Z);

                        Mesh.Max.X = std::max(Mesh.Max.X, childVisual.Mesh.Max.X);
                        Mesh.Max.Y = std::max(Mesh.Max.Y, childVisual.Mesh.Max.Y);
                        Mesh.Max.Z = std::max(Mesh.Max.Z, childVisual.Mesh.Max.Z);
                    }
                }
            }
        }

        break;
    }

    case BpxShapeType::Null:
    default:
        break;
    }

    // 面网格也算几何：只有面没有边的场景（例如整壳）同样要能取景
    if (Mesh.HasGeometry)
    {
        bounds.Merge(Mesh.Min, Mesh.Max);
    }

    Min = bounds.Min;
    Max = bounds.Max;
    HasGeometry = bounds.HasGeometry;
}

BpxVisualShape::BpxVisualShape(const BpxShape& shape,
                               int segmentsPerEdge,
                               double linearDeflection)
{
    Rebuild(shape, segmentsPerEdge, linearDeflection);
}

void BpxVisualShape::Rebuild(const BpxShape& shape,
                             int segmentsPerEdge,
                             double linearDeflection)
{
    Rebuild(shape.Get(), segmentsPerEdge, linearDeflection);
}
