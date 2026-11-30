/**
 * @file BpxSurfaceTraitsAnalyzer.h
 * @brief 曲面网格能力判定类
 *
 * 把原来散落在 BpxMeshFaceMesher.cpp 匿名命名空间中的直线族/可展性判定
 * 收成一个无状态值对象。所有方法都是普通 const 成员函数，不使用静态函数。
 */
#ifndef BPX_SURFACE_TRAITS_ANALYZER_H_INCLUDED
#define BPX_SURFACE_TRAITS_ANALYZER_H_INCLUDED

class BpxSurface3d;

namespace bpx::mesh
{
/// 一个面网格化所需的曲面能力
struct SurfaceTraits
{
    bool planar = false;
    bool periodicU = false;
    bool periodicV = false;
    bool straightU = false;
    bool straightV = false;
    bool developable = false;
};

class BpxSurfaceTraitsAnalyzer
{
public:
    BpxSurfaceTraitsAnalyzer() noexcept {}

    bool IsParameterDirectionStraight(const BpxSurface3d& surface,
                                      double u0, double u1,
                                      double v0, double v1,
                                      double modelScale,
                                      bool& straightU,
                                      bool& straightV) const;

    bool IsDevelopableSurface(const BpxSurface3d& surface,
                              double u0, double u1,
                              double v0, double v1,
                              double modelScale) const;

    SurfaceTraits Analyze(const BpxSurface3d& surface,
                          double u0, double u1,
                          double v0, double v1,
                          double modelScale) const;
};
}  // namespace bpx::mesh

#endif  // BPX_SURFACE_TRAITS_ANALYZER_H_INCLUDED
