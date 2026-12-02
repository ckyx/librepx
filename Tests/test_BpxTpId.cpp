#include <gtest/gtest.h>

#include "BpxNs.h"

// 全库类型都在 BpxNs<模块名> 命名空间里，用例里直接用短名
using namespace BpxNsFoundation;
using namespace BpxNsMath;
using namespace BpxNsGeometry;
using namespace BpxNsShape;
using namespace BpxNsTopology;
using namespace BpxNsMesh;
using namespace BpxNsModeling;
using namespace BpxNsAlgorithms;
using namespace BpxNsIo;
using namespace BpxNsVisual;

#include "BpxTpId.h"

#include <unordered_set>
#include <vector>

TEST(BpxTpId, GeneratesUniqueNonZeroIds)
{
    std::unordered_set<BpxTpId> ids;
    for (int i = 0; i < 1024; ++i)
    {
        const BpxTpId id = BpxMakeTpId();
        EXPECT_FALSE(id.IsNull());
        EXPECT_TRUE(static_cast<bool>(id));
        EXPECT_TRUE(ids.insert(id).second) << "duplicate id: " << BpxTpIdToString(id);
    }
    EXPECT_EQ(ids.size(), 1024u);
}

TEST(BpxTpId, EqualityAndOrdering)
{
    const BpxTpId a{0, 1};
    const BpxTpId b{0, 2};
    const BpxTpId c{1, 1};

    EXPECT_EQ(a, a);
    EXPECT_NE(a, b);
    EXPECT_LT(a, b);
    EXPECT_LT(b, c);
    EXPECT_FALSE(a < a);
}

TEST(BpxTpId, NullAndString)
{
    const BpxTpId null;
    EXPECT_TRUE(null.IsNull());
    EXPECT_FALSE(static_cast<bool>(null));

    EXPECT_EQ(BpxTpIdToString(BpxTpId{0, 1}),
              "0000000000000000-0000000000000001");
    EXPECT_EQ(BpxTpIdToString(BpxTpId{1, 0}),
              "0000000000000001-0000000000000000");
}

TEST(BpxTpId, HashIsStable)
{
    const std::hash<BpxTpId> hash;
    const BpxTpId id{0x1234, 0x5678};
    EXPECT_EQ(hash(id), hash(id));
}

#include "BpxPoint3d.h"
#include "BpxTpVertex.h"

TEST(BpxTpId, EveryEntityGetsUniqueTpId)
{
    BpxTpVertex first(1, BpxPoint3d(0.0, 0.0, 0.0));
    BpxTpVertex second(2, BpxPoint3d(0.0, 0.0, 0.0));

    EXPECT_FALSE(first.TpId().IsNull());
    EXPECT_FALSE(second.TpId().IsNull());
    EXPECT_NE(first.TpId(), second.TpId());
    EXPECT_EQ(first.TpId(), first.TpId());
}
