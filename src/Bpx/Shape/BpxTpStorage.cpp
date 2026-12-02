
#include "BpxTpStorage.h"

#include <atomic>
#include <limits>
#include <stdexcept>
#include <utility>
#include "BpxNs.h"

namespace BpxNsShape
{

namespace
{

// 图令牌的进程级唯一来源；0 保留给「未归属任何图」的直接构造实体。
std::atomic<BpxGraphToken> g_NextGraphToken{0};

// ID validation
BpxId GetNextId(BpxId nextId, const char* objectName)
{
    if (nextId == 0 ||
        nextId == std::numeric_limits<BpxId>::max())
    {
        throw std::overflow_error(
            std::string("BpxTpStorage: ") +
            objectName + " ID exhausted.");
    }

    return nextId;
}

// Generic object insertion
template<typename MapType, typename ObjectType>
ObjectType& InsertObject(
    MapType& map,
    BpxId id,
    BpxHandle<ObjectType> object)
{
    if (!object)
    {
        throw std::invalid_argument(
            "BpxTpStorage: cannot insert null object.");
    }

    ObjectType* result = object.Get();

    const auto [it, inserted] =
        map.emplace(id, std::move(object));

    if (!inserted)
    {
        throw std::runtime_error(
            "BpxTpStorage: duplicate object ID.");
    }

    return *result;
}

} // anonymous namespace

// 每个仓储独占一个图令牌：跨图的 Id 相同也不会被 IsSame 误判为同一实体。
BpxTpStorage::BpxTpStorage(BpxTolerance tolerance)
    : m_Token(++g_NextGraphToken)
    , m_Tolerance(tolerance)
{
    if (m_Token == 0)
    {
        throw std::overflow_error(
            "BpxTpStorage: graph token space exhausted.");
    }
}

// Creation
// Vertex
BpxTpVertex& BpxTpStorage::CreateVertex(
    const BpxPoint3d& point)
{
    const BpxId id =
        GetNextId(m_NextVertexId, "Vertex");

    auto object =
        BpxMakeHandle<BpxTpVertex>(id, point, m_Token, m_Tolerance);

    BpxTpVertex& result =
        InsertObject(m_Vertices, id, std::move(object));

    ++m_NextVertexId;

    return result;
}

// Edge
BpxTpEdge& BpxTpStorage::CreateEdge(
    BpxHandle<BpxCurve3d> curve,
    BpxHandle<BpxTpVertex> startVertex,
    BpxHandle<BpxTpVertex> endVertex,
    double firstParameter,
    double lastParameter,
    BpxOrientation orientation,
    double linearTolerance)
{
    if (curve.IsNull() || startVertex.IsNull() || endVertex.IsNull())
    {
        throw std::invalid_argument(
            "BpxTpStorage: Edge curve/vertices cannot be null.");
    }

    if (linearTolerance <= 0.0)
    {
        linearTolerance = m_Tolerance.linear;
    }

    const BpxId id =
        GetNextId(m_NextEdgeId, "Edge");

    m_Curves.push_back(curve);

    auto object = BpxMakeHandle<BpxTpEdge>(
        id,
        std::move(curve),
        std::move(startVertex),
        std::move(endVertex),
        firstParameter,
        lastParameter,
        orientation,
        linearTolerance,
        m_Token);

    BpxTpEdge& result =
        InsertObject(m_Edges, id, std::move(object));

    ++m_NextEdgeId;

    return result;
}

BpxTpEdge& BpxTpStorage::CreateEdge(
    BpxHandle<BpxCurve3d> curve,
    BpxTpVertex& startVertex,
    BpxTpVertex& endVertex,
    double firstParameter,
    double lastParameter,
    BpxOrientation orientation,
    double linearTolerance)
{
    return CreateEdge(
        std::move(curve),
        BpxHandle<BpxTpVertex>(&startVertex, BpxBorrowTag::Borrow),
        BpxHandle<BpxTpVertex>(&endVertex, BpxBorrowTag::Borrow),
        firstParameter,
        lastParameter,
        orientation,
        linearTolerance);
}

// CoEdge
BpxTpCoEdge& BpxTpStorage::CreateCoEdge(
    BpxHandle<BpxTpEdge> edge,
    BpxOrientation orientation)
{
    if (edge.IsNull())
    {
        throw std::invalid_argument(
            "BpxTpStorage: Edge cannot be null.");
    }

    const BpxId id =
        GetNextId(m_NextCoEdgeId, "CoEdge");

    auto object = BpxMakeHandle<BpxTpCoEdge>(
        id,
        std::move(edge),
        orientation,
        m_Token);

    BpxTpCoEdge& result =
        InsertObject(m_CoEdges, id, std::move(object));

    ++m_NextCoEdgeId;

    return result;
}

BpxTpCoEdge& BpxTpStorage::CreateCoEdge(
    BpxTpEdge& edge,
    BpxOrientation orientation)
{
    return CreateCoEdge(
        BpxHandle<BpxTpEdge>(&edge, BpxBorrowTag::Borrow), orientation);
}

BpxTpCoEdge& BpxTpStorage::CreateCoEdge(
    BpxHandle<BpxTpEdge> edge,
    BpxOrientation orientation,
    BpxHandle<BpxCurve2d> pCurve)
{
    if (edge.IsNull())
    {
        throw std::invalid_argument(
            "BpxTpStorage: Edge cannot be null.");
    }

    const BpxId id =
        GetNextId(m_NextCoEdgeId, "CoEdge");

    auto object = BpxMakeHandle<BpxTpCoEdge>(
        id,
        std::move(edge),
        orientation,
        std::move(pCurve),
        m_Token);

    BpxTpCoEdge& result =
        InsertObject(m_CoEdges, id, std::move(object));

    ++m_NextCoEdgeId;

    return result;
}

BpxTpCoEdge& BpxTpStorage::CreateCoEdge(
    BpxTpEdge& edge,
    BpxOrientation orientation,
    BpxHandle<BpxCurve2d> pCurve)
{
    return CreateCoEdge(
        BpxHandle<BpxTpEdge>(&edge, BpxBorrowTag::Borrow),
        orientation,
        std::move(pCurve));
}

// Wire
BpxTpWire& BpxTpStorage::CreateWire(
    BpxOrientation orientation)
{
    const BpxId id =
        GetNextId(m_NextWireId, "Wire");

    auto object =
        BpxMakeHandle<BpxTpWire>(id, m_Token);

    BpxTpWire& result =
        InsertObject(m_Wires, id, std::move(object));

    // 空线框上翻转只设置自身方向，不会改动后续追加的 CoEdge 序列。
    if (orientation == BpxOrientation::Reversed)
    {
        result.Reverse();
    }

    ++m_NextWireId;

    return result;
}

// Face
BpxTpFace& BpxTpStorage::CreateFace(
    BpxHandle<BpxSurface3d> surface,
    BpxTpWire& outerWire,
    BpxOrientation orientation)
{
    if (surface.IsNull())
    {
        throw std::invalid_argument(
            "BpxTpStorage: Face surface cannot be null.");
    }

    if (!Owns(outerWire))
    {
        throw std::invalid_argument(
            "BpxTpStorage: Outer Wire does not belong to this Storage.");
    }

    return CreateFace(
        std::move(surface),
        BpxHandle<BpxTpWire>(&outerWire),
        orientation);
}

BpxTpFace& BpxTpStorage::CreateFace(
    BpxHandle<BpxSurface3d> surface,
    BpxHandle<BpxTpWire> outerWire,
    BpxOrientation orientation)
{
    if (surface.IsNull())
    {
        throw std::invalid_argument(
            "BpxTpStorage: Face surface cannot be null.");
    }

    if (outerWire.IsNull())
    {
        throw std::invalid_argument(
            "BpxTpStorage: Face outer wire cannot be null.");
    }

    const BpxId id =
        GetNextId(m_NextFaceId, "Face");

    // 曲面句柄由 Storage 与面共同持有：面活多久，曲面的计数就至少保持到面析构。
    m_Surfaces.push_back(surface);

    auto object = BpxMakeHandle<BpxTpFace>(
        id,
        std::move(surface),
        std::move(outerWire),
        orientation,
        m_Token);

    BpxTpFace& result =
        InsertObject(m_Faces, id, std::move(object));

    ++m_NextFaceId;

    return result;
}

// Shell
BpxTpShell& BpxTpStorage::CreateShell()
{
    const BpxId id =
        GetNextId(m_NextShellId, "Shell");

    auto object =
        BpxMakeHandle<BpxTpShell>(id, m_Token);

    BpxTpShell& result =
        InsertObject(m_Shells, id, std::move(object));

    ++m_NextShellId;

    return result;
}

// Solid
BpxTpSolid& BpxTpStorage::CreateSolid(
    BpxHandle<BpxTpShell> outerShell)
{
    // 跨图版本：外壳可以来自别的 Storage（Solid 持有拥有句柄）。
    if (outerShell.IsNull())
    {
        throw std::invalid_argument(
            "BpxTpStorage: Shell cannot be null.");
    }

    const BpxId id =
        GetNextId(m_NextSolidId, "Solid");

    auto object =
        BpxMakeHandle<BpxTpSolid>(
            id,
            std::move(outerShell),
            m_Token);

    BpxTpSolid& result =
        InsertObject(m_Solids, id, std::move(object));

    ++m_NextSolidId;

    return result;
}

BpxTpSolid& BpxTpStorage::CreateSolid(
    BpxTpShell& outerShell)
{
    if (!Owns(outerShell))
    {
        throw std::invalid_argument(
            "BpxTpStorage: Shell does not belong to this Storage.");
    }

    // 关系持拥有句柄：Shell 由 Storage 创建，Solid 存活期间保活它。
    return CreateSolid(BpxHandle<BpxTpShell>(&outerShell));
}

// Compound
BpxTpCompound& BpxTpStorage::CreateCompound()
{
    const BpxId id =
        GetNextId(m_NextCompoundId, "Compound");

    auto object =
        BpxMakeHandle<BpxTpCompound>(id, m_Token);

    BpxTpCompound& result =
        InsertObject(m_Compounds, id, std::move(object));

    ++m_NextCompoundId;

    return result;
}

// Relations
// Wire -> CoEdge
void BpxTpStorage::AddCoEdge(
    BpxTpWire& wire,
    BpxTpCoEdge& coEdge)
{
    if (!Owns(wire) || !Owns(coEdge))
    {
        throw std::invalid_argument(
            "BpxTpStorage: Wire or CoEdge does not belong to this Storage.");
    }

    // 关系持拥有句柄：CoEdge 由 Storage 创建，Wire 存活期间保活它。
    wire.AddCoEdge(BpxHandle<BpxTpCoEdge>(&coEdge));
}

// Face -> Inner Wire
void BpxTpStorage::AddInnerWire(
    BpxTpFace& face,
    BpxTpWire& wire)
{
    if (!Owns(face) || !Owns(wire))
    {
        throw std::invalid_argument(
            "BpxTpStorage: Face or Wire does not belong to this Storage.");
    }

    // 关系持拥有句柄：Wire 由 Storage 创建，Face 存活期间保活它。
    face.AddInnerWire(BpxHandle<BpxTpWire>(&wire));
}

// Shell -> Face
void BpxTpStorage::AddFace(
    BpxTpShell& shell,
    BpxTpFace& face)
{
    if (!Owns(shell) || !Owns(face))
    {
        throw std::invalid_argument(
            "BpxTpStorage: Shell or Face does not belong to this Storage.");
    }

    // 关系持拥有句柄：Face 由 Storage 创建，Shell 存活期间保活它。
    shell.AddFace(BpxHandle<BpxTpFace>(&face));
}

// Solid -> Inner Shell
void BpxTpStorage::AddInnerShell(
    BpxTpSolid& solid,
    BpxTpShell& shell)
{
    if (!Owns(solid) || !Owns(shell))
    {
        throw std::invalid_argument(
            "BpxTpStorage: Solid or Shell does not belong to this Storage.");
    }

    // 关系持拥有句柄：Shell 由 Storage 创建，Solid 存活期间保活它。
    solid.AddInnerShell(BpxHandle<BpxTpShell>(&shell));
}

// Compound -> Shape
void BpxTpStorage::AddShape(
    BpxTpCompound& compound,
    BpxTpShape& shape)
{
    // 子形状可以来自别的仓储（复合体的用途），因此只校验复合体归属。
    if (!Owns(compound))
    {
        throw std::invalid_argument(
            "BpxTpStorage: Compound does not belong to this Storage.");
    }

    // 关系持拥有句柄：子形状在复合体存活期间被保活。
    compound.AddShape(BpxHandle<BpxTpShape>(&shape));
}

// Find
// Vertex
BpxTpVertex* BpxTpStorage::FindVertex(
    BpxId id) noexcept
{
    const auto it = m_Vertices.find(id);

    return it != m_Vertices.end()
        ? it->second.Get()
        : nullptr;
}

const BpxTpVertex* BpxTpStorage::FindVertex(
    BpxId id) const noexcept
{
    const auto it = m_Vertices.find(id);

    return it != m_Vertices.end()
        ? it->second.Get()
        : nullptr;
}

// Edge
BpxTpEdge* BpxTpStorage::FindEdge(
    BpxId id) noexcept
{
    const auto it = m_Edges.find(id);

    return it != m_Edges.end()
        ? it->second.Get()
        : nullptr;
}

const BpxTpEdge* BpxTpStorage::FindEdge(
    BpxId id) const noexcept
{
    const auto it = m_Edges.find(id);

    return it != m_Edges.end()
        ? it->second.Get()
        : nullptr;
}

// CoEdge
BpxTpCoEdge* BpxTpStorage::FindCoEdge(
    BpxId id) noexcept
{
    const auto it = m_CoEdges.find(id);

    return it != m_CoEdges.end()
        ? it->second.Get()
        : nullptr;
}

const BpxTpCoEdge* BpxTpStorage::FindCoEdge(
    BpxId id) const noexcept
{
    const auto it = m_CoEdges.find(id);

    return it != m_CoEdges.end()
        ? it->second.Get()
        : nullptr;
}

// Wire
BpxTpWire* BpxTpStorage::FindWire(
    BpxId id) noexcept
{
    const auto it = m_Wires.find(id);

    return it != m_Wires.end()
        ? it->second.Get()
        : nullptr;
}

const BpxTpWire* BpxTpStorage::FindWire(
    BpxId id) const noexcept
{
    const auto it = m_Wires.find(id);

    return it != m_Wires.end()
        ? it->second.Get()
        : nullptr;
}

// Face
BpxTpFace* BpxTpStorage::FindFace(
    BpxId id) noexcept
{
    const auto it = m_Faces.find(id);

    return it != m_Faces.end()
        ? it->second.Get()
        : nullptr;
}

const BpxTpFace* BpxTpStorage::FindFace(
    BpxId id) const noexcept
{
    const auto it = m_Faces.find(id);

    return it != m_Faces.end()
        ? it->second.Get()
        : nullptr;
}

// Shell
BpxTpShell* BpxTpStorage::FindShell(
    BpxId id) noexcept
{
    const auto it = m_Shells.find(id);

    return it != m_Shells.end()
        ? it->second.Get()
        : nullptr;
}

const BpxTpShell* BpxTpStorage::FindShell(
    BpxId id) const noexcept
{
    const auto it = m_Shells.find(id);

    return it != m_Shells.end()
        ? it->second.Get()
        : nullptr;
}

// Solid
BpxTpSolid* BpxTpStorage::FindSolid(
    BpxId id) noexcept
{
    const auto it = m_Solids.find(id);

    return it != m_Solids.end()
        ? it->second.Get()
        : nullptr;
}

const BpxTpSolid* BpxTpStorage::FindSolid(
    BpxId id) const noexcept
{
    const auto it = m_Solids.find(id);

    return it != m_Solids.end()
        ? it->second.Get()
        : nullptr;
}

// Compound
BpxTpCompound* BpxTpStorage::FindCompound(
    BpxId id) noexcept
{
    const auto it = m_Compounds.find(id);

    return it != m_Compounds.end()
        ? it->second.Get()
        : nullptr;
}

const BpxTpCompound* BpxTpStorage::FindCompound(
    BpxId id) const noexcept
{
    const auto it = m_Compounds.find(id);

    return it != m_Compounds.end()
        ? it->second.Get()
        : nullptr;
}

// Read-only access to maps
const BpxTpStorage::VertexMap&
BpxTpStorage::Vertices() const noexcept
{
    return m_Vertices;
}

const BpxTpStorage::EdgeMap&
BpxTpStorage::Edges() const noexcept
{
    return m_Edges;
}

const BpxTpStorage::CoEdgeMap&
BpxTpStorage::CoEdges() const noexcept
{
    return m_CoEdges;
}

const BpxTpStorage::WireMap&
BpxTpStorage::Wires() const noexcept
{
    return m_Wires;
}

const BpxTpStorage::FaceMap&
BpxTpStorage::Faces() const noexcept
{
    return m_Faces;
}

const BpxTpStorage::ShellMap&
BpxTpStorage::Shells() const noexcept
{
    return m_Shells;
}

const BpxTpStorage::SolidMap&
BpxTpStorage::Solids() const noexcept
{
    return m_Solids;
}

const BpxTpStorage::CompoundMap&
BpxTpStorage::Compounds() const noexcept
{
    return m_Compounds;
}

// Counts

std::size_t BpxTpStorage::VertexCount() const noexcept
{
    return m_Vertices.size();
}

std::size_t BpxTpStorage::EdgeCount() const noexcept
{
    return m_Edges.size();
}

std::size_t BpxTpStorage::CoEdgeCount() const noexcept
{
    return m_CoEdges.size();
}

std::size_t BpxTpStorage::WireCount() const noexcept
{
    return m_Wires.size();
}

std::size_t BpxTpStorage::FaceCount() const noexcept
{
    return m_Faces.size();
}

std::size_t BpxTpStorage::ShellCount() const noexcept
{
    return m_Shells.size();
}

std::size_t BpxTpStorage::SolidCount() const noexcept
{
    return m_Solids.size();
}

std::size_t BpxTpStorage::CompoundCount() const noexcept
{
    return m_Compounds.size();
}

// State
bool BpxTpStorage::IsEmpty() const noexcept
{
    return m_Vertices.empty()
        && m_Edges.empty()
        && m_CoEdges.empty()
        && m_Wires.empty()
        && m_Faces.empty()
        && m_Shells.empty()
        && m_Solids.empty()
        && m_Compounds.empty();
}

// Clear
void BpxTpStorage::Clear() noexcept
{
    // Destroy in reverse topology-reference order.
    // Compound -> Solid -> Shell -> Face -> Wire -> CoEdge -> Edge -> Vertex

    m_Compounds.clear();
    m_Solids.clear();
    m_Shells.clear();
    m_Faces.clear();
    m_Wires.clear();
    m_CoEdges.clear();
    m_Edges.clear();
    m_Vertices.clear();

    // 几何最后释放：此时已经没有任何拓扑实体引用它们。
    m_Surfaces.clear();
    m_Curves.clear();

    m_NextVertexId = 1;
    m_NextEdgeId = 1;
    m_NextCoEdgeId = 1;
    m_NextWireId = 1;
    m_NextFaceId = 1;
    m_NextShellId = 1;
    m_NextSolidId = 1;
    m_NextCompoundId = 1;
}

// Queries
std::vector<const BpxTpEdge*> BpxTpStorage::FindIncidentEdges(BpxId vertexId) const
{
    std::vector<const BpxTpEdge*> result;

    const auto it = m_Vertices.find(vertexId);

    if (it == m_Vertices.end())
    {
        return result;
    }

    const BpxTpVertex* vertex = it->second.Get();

    for (const auto& entry : m_Edges)
    {
        const BpxTpEdge& edge = *entry.second;

        // 自闭边两端是同一顶点，只登记一次
        if (&edge.StartVertex() == vertex || &edge.EndVertex() == vertex)
        {
            result.push_back(&edge);
        }
    }

    return result;
}

// Delete
bool BpxTpStorage::DeleteEdge(BpxId id)
{
    const auto it = m_Edges.find(id);

    if (it == m_Edges.end())
    {
        return false;
    }

    m_Edges.erase(it);
    return true;
}

bool BpxTpStorage::DeleteVertex(BpxId id)
{
    const auto it = m_Vertices.find(id);

    if (it == m_Vertices.end())
    {
        return false;
    }

    // 仍有边引用该顶点时拒绝删除：顶点以裸指针被 Edge 引用，提前释放会造成悬垂。
    for (const auto& entry : m_Edges)
    {
        const BpxTpEdge& edge = *entry.second;

        if (&edge.StartVertex() == it->second.Get() ||
            &edge.EndVertex() == it->second.Get())
        {
            return false;
        }
    }

    m_Vertices.erase(it);
    return true;
}

// Ownership validation
bool BpxTpStorage::Owns(
    const BpxTpVertex& object) const noexcept
{
    const auto it = m_Vertices.find(object.Id());

    return it != m_Vertices.end()
        && it->second.Get() == &object;
}

bool BpxTpStorage::Owns(
    const BpxTpEdge& object) const noexcept
{
    const auto it = m_Edges.find(object.Id());

    return it != m_Edges.end()
        && it->second.Get() == &object;
}

bool BpxTpStorage::Owns(
    const BpxTpCoEdge& object) const noexcept
{
    const auto it = m_CoEdges.find(object.Id());

    return it != m_CoEdges.end()
        && it->second.Get() == &object;
}

bool BpxTpStorage::Owns(
    const BpxTpWire& object) const noexcept
{
    const auto it = m_Wires.find(object.Id());

    return it != m_Wires.end()
        && it->second.Get() == &object;
}

bool BpxTpStorage::Owns(
    const BpxTpFace& object) const noexcept
{
    const auto it = m_Faces.find(object.Id());

    return it != m_Faces.end()
        && it->second.Get() == &object;
}

bool BpxTpStorage::Owns(
    const BpxTpShell& object) const noexcept
{
    const auto it = m_Shells.find(object.Id());

    return it != m_Shells.end()
        && it->second.Get() == &object;
}

bool BpxTpStorage::Owns(
    const BpxTpSolid& object) const noexcept
{
    const auto it = m_Solids.find(object.Id());

    return it != m_Solids.end()
        && it->second.Get() == &object;
}

bool BpxTpStorage::Owns(
    const BpxTpCompound& object) const noexcept
{
    const auto it = m_Compounds.find(object.Id());

    return it != m_Compounds.end()
        && it->second.Get() == &object;
}
}  // namespace BpxNsShape

