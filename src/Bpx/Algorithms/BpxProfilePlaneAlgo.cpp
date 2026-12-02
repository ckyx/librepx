#include "BpxProfilePlaneAlgo.h"

#include "BpxMath.h"
#include "BpxTpCoEdge.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxTpWire.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <vector>
#include "BpxNs.h"

namespace BpxNsAlgorithms
{

namespace
{
constexpr std::size_t kSamplesPerEdge = 16;
constexpr double kMinimumDirectionSine = 1e-12;

const BpxTpWire& RequireClosedWire(
    const BpxTpWire& wire,
    const char* context)
{
    if (wire.CoEdgeCount() == 0 || !wire.IsClosed())
    {
        throw std::invalid_argument(
            std::string(context) + ": profile wire must be closed");
    }

    return wire;
}

void AppendWireSamples(
    const BpxTpWire& wire,
    std::vector<BpxPoint3d>& samples)
{
    for (std::size_t i = 0; i < wire.CoEdgeCount(); ++i)
    {
        const BpxTpCoEdge& coEdge = wire.GetCoEdge(i);
        const BpxTpEdge& edge = coEdge.GetEdge();
        const BpxCurve3d& curve = edge.Curve();

        const bool ascending =
            (coEdge.Orientation() == edge.Orientation());
        const double from = ascending
            ? edge.FirstParameter()
            : edge.LastParameter();
        const double to = ascending
            ? edge.LastParameter()
            : edge.FirstParameter();

        for (std::size_t sample = 0;
             sample <= kSamplesPerEdge;
             ++sample)
        {
            const double ratio =
                static_cast<double>(sample) /
                static_cast<double>(kSamplesPerEdge);
            const double parameter = from + (to - from) * ratio;
            samples.push_back(curve.Value(parameter));
        }
    }
}
}  // namespace

BpxProfileLoops BpxProfilePlaneAlgo::ExtractLoops(
    const BpxShape& profile,
    double tolerance)
{
    if (profile.IsNull() || profile.Get() == nullptr)
    {
        throw std::invalid_argument(
            "BpxExtractProfileLoopsAlgo: profile is null");
    }

    if (!std::isfinite(tolerance) || tolerance <= 0.0)
    {
        throw std::invalid_argument(
            "BpxExtractProfileLoopsAlgo: tolerance must be positive");
    }

    BpxProfileLoops loops;

    if (profile.ShapeType() == BpxShapeType::Wire)
    {
        const BpxTpWire& wire = static_cast<const BpxTpWire&>(
            *profile.Get());
        loops.Outer = &RequireClosedWire(
            wire, "BpxExtractProfileLoopsAlgo");
        return loops;
    }

    if (profile.ShapeType() != BpxShapeType::Face)
    {
        throw std::invalid_argument(
            "BpxExtractProfileLoopsAlgo: profile must be a Wire or Face");
    }

    const BpxTpFace& face = static_cast<const BpxTpFace&>(
        *profile.Get());

    loops.Outer = &RequireClosedWire(
        face.OuterWire(), "BpxExtractProfileLoopsAlgo: outer wire");

    loops.Inner.reserve(face.InnerWireCount());

    for (std::size_t i = 0; i < face.InnerWireCount(); ++i)
    {
        loops.Inner.push_back(&RequireClosedWire(
            face.GetInnerWire(i),
            "BpxExtractProfileLoopsAlgo: inner wire"));
    }

    return loops;
}

BpxProfilePlane BpxProfilePlaneAlgo::AnalyzePlanar(
    const BpxShape& profile,
    double tolerance)
{
    const BpxProfileLoops loops =
        BpxProfilePlaneAlgo::ExtractLoops(profile, tolerance);

    std::vector<BpxPoint3d> samples;
    AppendWireSamples(*loops.Outer, samples);

    for (const BpxTpWire* inner : loops.Inner)
    {
        AppendWireSamples(*inner, samples);
    }

    if (samples.empty())
    {
        throw std::invalid_argument(
            "BpxAnalyzePlanarProfileAlgo: profile has no samples");
    }

    for (const BpxPoint3d& sample : samples)
    {
        if (!BpxNsMath::IsFinite(sample))
        {
            throw std::invalid_argument(
                "BpxAnalyzePlanarProfileAlgo: profile contains non-finite points");
        }
    }

    BpxProfilePlane result{
        samples.front(),
        BpxVector3d(),
        BpxVector3d(),
        BpxVector3d(),
        0.0,
    };

    // 找离原点最远的采样点作为 U 方向种子
    BpxVector3d uSeed;
    double maxDistance = 0.0;

    for (const BpxPoint3d& sample : samples)
    {
        const BpxVector3d delta = BpxNsMath::VectorBetween(
            result.Origin, sample);
        const double distance = delta.Length();

        if (distance > maxDistance)
        {
            maxDistance = distance;
            uSeed = delta;
        }
    }

    if (maxDistance <= tolerance)
    {
        throw std::invalid_argument(
            "BpxAnalyzePlanarProfileAlgo: profile is degenerate");
    }

    const BpxVector3d uDirection = uSeed.Normalized();

    // 在单位方向空间里找最大张角，避免大坐标放大叉积量级
    BpxVector3d normal;
    double bestSine = 0.0;

    for (const BpxPoint3d& sample : samples)
    {
        const BpxVector3d delta = BpxNsMath::VectorBetween(
            result.Origin, sample);
        const double distance = delta.Length();

        if (distance <= tolerance)
        {
            continue;
        }

        const BpxVector3d direction =
            delta * (1.0 / distance);
        const double sine =
            uDirection.Cross(direction).Length();

        if (sine > bestSine)
        {
            bestSine = sine;
            normal = uDirection.Cross(direction);
        }
    }

    if (bestSine <= kMinimumDirectionSine)
    {
        throw std::invalid_argument(
            "BpxAnalyzePlanarProfileAlgo: profile is collinear");
    }

    result.Normal = normal.Normalized();
    result.UDirection = uDirection;
    result.VDirection = result.Normal.Cross(result.UDirection)
        .Normalized();

    for (const BpxPoint3d& sample : samples)
    {
        const BpxVector3d delta = BpxNsMath::VectorBetween(
            result.Origin, sample);
        const double deviation = std::abs(
            BpxNsMath::Dot(delta, result.Normal));
        result.MaxDeviation = std::max(result.MaxDeviation, deviation);

        if (deviation > tolerance)
        {
            throw std::invalid_argument(
                "BpxAnalyzePlanarProfileAlgo: profile is not planar");
        }
    }

    return result;
}
}  // namespace BpxNsAlgorithms

