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

#include "BpxResult.h"

#include <stdexcept>

TEST(BpxResult, SuccessCarriesValue)
{
    BpxResult<int> result = BpxOk(42);

    ASSERT_TRUE(result.IsOk());
    EXPECT_EQ(result.Status(), BpxStatus::Ok);
    EXPECT_EQ(result.Value(), 42);
    EXPECT_EQ(result.ValueOr(0), 42);
}

TEST(BpxResult, FailureCarriesStatus)
{
    BpxResult<int> result = BpxFail<int>(BpxStatus::InvalidInput);

    EXPECT_FALSE(result.IsOk());
    EXPECT_EQ(result.Status(), BpxStatus::InvalidInput);
    EXPECT_EQ(result.ValueOr(7), 7);
    EXPECT_THROW(result.Value(), std::logic_error);
}
