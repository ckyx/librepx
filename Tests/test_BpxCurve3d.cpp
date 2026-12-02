/**
 * @file  test_BpxCurve3d.cpp
 * @brief BpxCurve3d 抽象接口测试（用例编号 CRV-xx）
 *
 * 覆盖目标：多态调用是否真正走派生类实现、Clone 契约、通过基类指针删除的安全性
 * （虚析构）、接口的编译期不变式。
 */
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

#include "BpxCurve3d.h"
#include "BpxLine3d.h"
#include "BpxPoint3d.h"
#include "BpxVector3d.h"

#include <memory>
#include <type_traits>

namespace
{
/// 探针曲线：只用于验证「通过基类指针删除会执行派生类析构」
class ProbeCurve final : public BpxCurve3d
{
public:
    explicit ProbeCurve(bool* destroyedFlag) : m_DestroyedFlag(destroyedFlag) {}

    ~ProbeCurve() override
    {
        if (m_DestroyedFlag != nullptr)
        {
            *m_DestroyedFlag = true;
        }
    }

    BpxPoint3d Value(double) const override
    {
        return BpxPoint3d(0.0, 0.0, 0.0);
    }

    BpxHandle<BpxCurve3d> Clone() const override
    {
        // 克隆出的对象不再写原始标志位
        return BpxMakeHandle<ProbeCurve>(nullptr);
    }

private:
    bool* m_DestroyedFlag;
};
}  // namespace

// 接口不变式：抽象类 + 虚析构（编译期即失败，避免误改接口）
static_assert(std::is_abstract<BpxCurve3d>::value,
              "BpxCurve3d 必须是抽象接口");
static_assert(std::has_virtual_destructor<BpxCurve3d>::value,
              "BpxCurve3d 必须有虚析构");

// CRV-01 通过基类指针调用 Value 走派生类实现（无对象切片）
TEST(Curve3dPolymorphism, DispatchesToDerivedValue)
{
    BpxLine3d line(BpxPoint3d(1.0, 2.0, 3.0), BpxVector3d(0.0, 0.0, 2.0));

    const BpxCurve3d* base = &line;
    const BpxPoint3d p = base->Value(2.0);

    EXPECT_DOUBLE_EQ(p.X(), 1.0);
    EXPECT_DOUBLE_EQ(p.Y(), 2.0);
    EXPECT_DOUBLE_EQ(p.Z(), 7.0);
}

// CRV-02 通过基类指针 Clone，返回具体类型的新对象
TEST(Curve3dClone, ReturnsConcreteDerivedType)
{
    BpxLine3d line(BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(1.0, 0.0, 0.0));

    BpxHandle<BpxCurve3d> clone = line.Clone();

    ASSERT_NE(clone, nullptr);
    EXPECT_NE(dynamic_cast<BpxLine3d*>(clone.Get()), nullptr)
        << "Clone 必须保持动态类型（不得退化为其他类型）";
    EXPECT_DOUBLE_EQ(clone->Value(3.0).X(), 3.0);
}

// CRV-03 Clone 是深拷贝：原对象销毁后克隆对象仍然有效
TEST(Curve3dClone, SurvivesSourceDestruction)
{
    BpxHandle<BpxCurve3d> clone;
    {
        BpxLine3d temporary(BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(0.0, 4.0, 0.0));
        clone = temporary.Clone();
    }  // temporary 在此析构

    ASSERT_NE(clone, nullptr);
    EXPECT_DOUBLE_EQ(clone->Value(1.0).Y(), 4.0);
}

// CRV-04 通过基类指针删除对象会调用派生类析构（虚析构生效）
TEST(Curve3dLifetime, DeletesThroughBasePointer)
{
    bool destroyed = false;
    {
        BpxHandle<BpxCurve3d> probe = BpxMakeHandle<ProbeCurve>(&destroyed);
        ASSERT_FALSE(probe.IsNull());
        EXPECT_FALSE(destroyed);
    }

    EXPECT_TRUE(destroyed) << "虚析构未生效：通过基类指针释放导致派生析构被跳过";
}
