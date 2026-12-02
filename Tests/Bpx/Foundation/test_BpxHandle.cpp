/**
 * @file  test_BpxHandle.cpp
 * @brief BpxRefCounted / BpxHandle 用例（HD-xx）
 */
#include "BpxHandle.h"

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

#include <gtest/gtest.h>

#include <utility>

namespace
{

/// 计数对象：统计存活与销毁次数
struct Tracked : public BpxRefCounted
{
    static inline int Alive = 0;
    static inline int Destroyed = 0;

    Tracked()
    {
        ++Alive;
    }

    ~Tracked() override
    {
        --Alive;
        ++Destroyed;
    }

    int Value = 0;
};

void ResetCounters()
{
    Tracked::Alive = 0;
    Tracked::Destroyed = 0;
}

/// 多态基类 / 派生类，用于 DownCast
struct Node : public BpxRefCounted
{
    virtual int Kind() const
    {
        return 1;
    }

    virtual ~Node() = default;
};

struct Leaf : public Node
{
    int Kind() const override
    {
        return 2;
    }
};

struct Other : public Node
{
    int Kind() const override
    {
        return 3;
    }
};

}  // namespace

// HD-01 由裸指针接管：计数为 1；最后一个句柄释放时对象销毁
TEST(BpxHandle, AdoptsRawPointerAndDestroysOnLastRelease)
{
    ResetCounters();

    {
        BpxHandle<Tracked> handle(new Tracked());

        EXPECT_EQ(handle.UseCount(), 1);
        EXPECT_EQ(Tracked::Alive, 1);
        EXPECT_FALSE(handle.IsNull());
    }

    EXPECT_EQ(Tracked::Alive, 0);
    EXPECT_EQ(Tracked::Destroyed, 1);
}

// HD-02 拷贝构造共享对象：计数递增；源句柄释放后对象仍存活
TEST(BpxHandle, CopySharesObject)
{
    ResetCounters();

    BpxHandle<Tracked> original(new Tracked());

    {
        BpxHandle<Tracked> copy(original);

        EXPECT_EQ(original.UseCount(), 2);
        EXPECT_EQ(copy.Get(), original.Get());
        EXPECT_TRUE(original == copy);

        copy->Value = 42;
        EXPECT_EQ(original->Value, 42);
    }

    EXPECT_EQ(original.UseCount(), 1);
    EXPECT_EQ(Tracked::Alive, 1);

    original.Reset();

    EXPECT_EQ(Tracked::Alive, 0);
    EXPECT_EQ(Tracked::Destroyed, 1);
}

// HD-03 移动构造只转移引用：计数不变，源句柄置空
TEST(BpxHandle, MoveTransfersReference)
{
    ResetCounters();

    BpxHandle<Tracked> source(new Tracked());
    BpxHandle<Tracked> target(std::move(source));

    EXPECT_TRUE(source.IsNull());
    EXPECT_EQ(target.UseCount(), 1);
    EXPECT_EQ(Tracked::Alive, 1);
}

// HD-04 拷贝赋值释放旧引用：被替换的对象立即销毁
TEST(BpxHandle, AssignmentReleasesPreviousObject)
{
    ResetCounters();

    BpxHandle<Tracked> first(new Tracked());
    BpxHandle<Tracked> second(new Tracked());

    EXPECT_EQ(Tracked::Alive, 2);

    first = second;

    EXPECT_EQ(Tracked::Alive, 1);
    EXPECT_EQ(Tracked::Destroyed, 1);
    EXPECT_EQ(first.Get(), second.Get());
    EXPECT_EQ(first.UseCount(), 2);
}

// HD-05 自赋值安全：计数不发生净变化
TEST(BpxHandle, SelfAssignmentIsSafe)
{
    ResetCounters();

    BpxHandle<Tracked> handle(new Tracked());

    BpxHandle<Tracked>& alias = handle;
    handle = alias;

    EXPECT_EQ(handle.UseCount(), 1);
    EXPECT_EQ(Tracked::Alive, 1);
}

// HD-06 空句柄：默认值为空，Reset/Swap 安全
TEST(BpxHandle, NullHandleBehavesSafely)
{
    BpxHandle<Tracked> empty;

    EXPECT_TRUE(empty.IsNull());
    EXPECT_EQ(empty.UseCount(), 0);
    EXPECT_EQ(empty.Get(), nullptr);

    empty.Reset();

    BpxHandle<Tracked> alsoEmpty(nullptr);
    empty.Swap(alsoEmpty);

    EXPECT_TRUE(empty.IsNull());
    EXPECT_TRUE(alsoEmpty.IsNull());
}

// HD-07 派生 → 基类句柄转换共享同一对象；DownCast 成功/失败
TEST(BpxHandle, PolymorphicConversionAndDownCast)
{
    ResetCounters();

    BpxHandle<Leaf> leaf(new Leaf());
    BpxHandle<Node> base = leaf;

    EXPECT_EQ(leaf.UseCount(), 2);
    EXPECT_EQ(base->Kind(), 2);

    BpxHandle<Leaf> down = BpxHandle<Node>::DownCast<Leaf>(base);

    EXPECT_FALSE(down.IsNull());
    EXPECT_EQ(down.Get(), leaf.Get());
    EXPECT_EQ(leaf.UseCount(), 3);

    BpxHandle<Other> wrong = BpxHandle<Node>::DownCast<Other>(base);

    EXPECT_TRUE(wrong.IsNull());
    EXPECT_EQ(leaf.UseCount(), 3);
}

// HD-08 BpxMakeHandle 在堆上构造，计数为 1；Release 转移裸指针
TEST(BpxHandle, MakeAndRelease)
{
    ResetCounters();

    {
        BpxHandle<Tracked> handle = BpxMakeHandle<Tracked>();

        EXPECT_EQ(handle.UseCount(), 1);

        Tracked* raw = handle.Release();

        EXPECT_TRUE(handle.IsNull());
        EXPECT_EQ(raw->RefCount(), 1);

        raw->DecRef();   // 最后一个引用：对象销毁
        EXPECT_EQ(Tracked::Alive, 0);
        EXPECT_EQ(Tracked::Destroyed, 1);
    }
}

// HD-09 const 句柄：可从非 const 句柄构造，仍参与同一引用计数
TEST(BpxHandle, ConstHandleSharesReference)
{
    ResetCounters();

    BpxHandle<Tracked> mutableHandle(new Tracked());
    BpxHandle<const Tracked> constHandle = mutableHandle;

    EXPECT_EQ(mutableHandle.UseCount(), 2);
    EXPECT_EQ(constHandle.UseCount(), 2);
    EXPECT_EQ(constHandle.Get(), mutableHandle.Get());
}
