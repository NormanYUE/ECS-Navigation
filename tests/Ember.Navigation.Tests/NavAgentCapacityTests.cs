using System;
using NUnit.Framework;
using Unity.Mathematics;

namespace Ember.Navigation.Tests
{
    /// <summary>
    /// 工作区容量纯逻辑边界测试（dotnet 可跑）：直测 NavAgentSystem 的
    /// GrowCapacity / CheckedLength（internal，经 InternalsVisibleTo 可见）。
    ///
    /// 只保留有意义的边界：几何增长三段语义、顶格钳制不回绕、极端输入单次返回、
    /// 长度合法性检查（含负数拒绝）。
    /// 「分配长度 ≥ 需求」的系统级分配回归（固定格数+代理增加、格增人减再增）
    /// 需要 NativeArray，由另一测试文件的 Unity EditMode 用例覆盖，此处不模拟。
    /// </summary>
    [TestFixture]
    public class NavAgentCapacityTests
    {
        [Test]
        public void GrowCapacity_FirstGrowth_UsesMinimumFloor()
        {
            // 初始容量 0、需求 1、下限 64 → 64
            Assert.That(NavAgentSystem.GrowCapacity(0, 1, 64), Is.EqualTo(64));
        }

        [Test]
        public void GrowCapacity_DoubleGrowth_WhenNeededBelowDouble()
        {
            // 100 → 150：倍增至 200（留余量，避免逐个代理重分配）
            Assert.That(NavAgentSystem.GrowCapacity(100, 150, 64), Is.EqualTo(200));
        }

        [Test]
        public void GrowCapacity_JumpsStraightToNeeded_WhenFarAboveDouble()
        {
            // 100 → 10000：倍增不够，直接取需求，单步完成（无循环）
            Assert.That(NavAgentSystem.GrowCapacity(100, 10000, 64), Is.EqualTo(10000));
        }

        [Test]
        public void GrowCapacity_HugeCurrent_ClampsToIntMaxWithoutWraparound()
        {
            // current > int.MaxValue/2 时 ×2 会回绕 —— 必须钳制在 int.MaxValue
            Assert.That(NavAgentSystem.GrowCapacity(int.MaxValue - 1, 5, 64),
                Is.EqualTo(int.MaxValue));
        }

        [Test]
        public void GrowCapacity_ExtremeInputs_ReturnInSingleStep()
        {
            // 顶格组合：单次返回，不回绕、不死循环
            Assert.That(NavAgentSystem.GrowCapacity(int.MaxValue, int.MaxValue, int.MaxValue),
                Is.EqualTo(int.MaxValue));
            Assert.That(NavAgentSystem.GrowCapacity(int.MaxValue / 2 + 1, int.MaxValue, 1),
                Is.EqualTo(int.MaxValue));
        }

        [Test]
        public void CheckedLength_WithinInt_ReturnsSame()
        {
            Assert.That(NavAgentSystem.CheckedLength(12345L), Is.EqualTo(12345));
            Assert.That(NavAgentSystem.CheckedLength((long)int.MaxValue), Is.EqualTo(int.MaxValue));
        }

        [Test]
        public void CheckedLength_NegativeOrBeyondInt_Throws()
        {
            // 负数（回绕产物）与超 int.MaxValue 都必须抛出，绝不静默截断成小数组
            Assert.Throws<OverflowException>(
                () => NavAgentSystem.CheckedLength(-1L));
            Assert.Throws<OverflowException>(
                () => NavAgentSystem.CheckedLength((long)int.MaxValue + 1));
        }

        [Test]
        public void CheckedLength_ValuesThatTruncateToUInt_Throw()
        {
            // 这些值转 uint 会落到合法范围或 0，旧实现 (uint)length 会误放行
            Assert.Throws<OverflowException>(
                () => NavAgentSystem.CheckedLength(1L << 32));
            Assert.Throws<OverflowException>(
                () => NavAgentSystem.CheckedLength(long.MinValue));
            Assert.Throws<OverflowException>(
                () => NavAgentSystem.CheckedLength(long.MaxValue));
            Assert.Throws<OverflowException>(
                () => NavAgentSystem.CheckedLength((1L << 32) + 1));
        }

        [Test]
        public void CheckedGridCellCount_NormalAndFlattened_ReturnsProduct()
        {
            Assert.That(NavAgentSystem.CheckedGridCellCount(new int3(1, 1, 1)), Is.EqualTo(1));
            Assert.That(NavAgentSystem.CheckedGridCellCount(new int3(4, 5, 6)), Is.EqualTo(120));
            // XY / XZ 压扁的无效轴为 1
            Assert.That(NavAgentSystem.CheckedGridCellCount(new int3(10, 20, 1)), Is.EqualTo(200));
            Assert.That(NavAgentSystem.CheckedGridCellCount(new int3(10, 1, 20)), Is.EqualTo(200));
        }

        [Test]
        public void CheckedGridCellCount_NonPositiveDimension_Throws()
        {
            Assert.Throws<OverflowException>(
                () => NavAgentSystem.CheckedGridCellCount(new int3(0, 1, 1)));
            Assert.Throws<OverflowException>(
                () => NavAgentSystem.CheckedGridCellCount(new int3(1, -1, 1)));
            Assert.Throws<OverflowException>(
                () => NavAgentSystem.CheckedGridCellCount(new int3(1, 1, -1)));
        }

        [Test]
        public void CheckedGridCellCount_65536Squared_ThrowsInsteadOfWrappingToZero()
        {
            // 65536 * 65536 = 2^32，int 乘法会回绕为 0
            Assert.Throws<OverflowException>(
                () => NavAgentSystem.CheckedGridCellCount(new int3(65536, 65536, 1)));
        }

        [Test]
        public void CheckedGridCellCount_ThreeAxisWrap_Throws()
        {
            // x*y 中间结果回绕；以及 x*y 本身合法但再乘 z 回绕
            Assert.Throws<OverflowException>(
                () => NavAgentSystem.CheckedGridCellCount(new int3(65536, 1, 65536)));
            Assert.Throws<OverflowException>(
                () => NavAgentSystem.CheckedGridCellCount(new int3(46341, 46341, 1)));
            Assert.Throws<OverflowException>(
                () => NavAgentSystem.CheckedGridCellCount(new int3(2147483647, 2, 1)));
            Assert.Throws<OverflowException>(
                () => NavAgentSystem.CheckedGridCellCount(new int3(65536, 65536, 65536)));
        }

        [Test]
        public void CheckedGridCellCount_BlockBoundary_AllowsLimitRejectsAbove()
        {
            // BlockScan.BlockCount(count, 64) = (count + 63) / 64，count > int.MaxValue - 63 会回绕
            const int blockSize = 64;
            int maxCellCount = int.MaxValue - (blockSize - 1);
            Assert.That(NavAgentSystem.CheckedGridCellCount(new int3(maxCellCount, 1, 1)),
                Is.EqualTo(maxCellCount));
            Assert.That(NavAgentSystem.CheckedGridCellCount(new int3(maxCellCount / 3, 3, 1)),
                Is.EqualTo((maxCellCount / 3) * 3));
            Assert.Throws<OverflowException>(
                () => NavAgentSystem.CheckedGridCellCount(new int3(maxCellCount + 1, 1, 1)));
            Assert.Throws<OverflowException>(
                () => NavAgentSystem.CheckedGridCellCount(new int3(int.MaxValue, 1, 1)));
        }
    }
}
