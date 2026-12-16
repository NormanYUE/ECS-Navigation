#if UNITY_5_3_OR_NEWER
using System.Reflection;
using Ember.Navigation;
using NUnit.Framework;
using Unity.Collections;

namespace Ember.Navigation.Tests
{
    /// <summary>
    /// 分配回归测试：驱动真实的 EnsureCapacity / EnsureGridCapacity 分配逻辑，
    /// 只检查 NativeArray 的实际长度，不访问数组元素、不写私有字段。
    ///
    /// 旧版把 m_CellIndices 的分配挂在格增长分支，并在格增长时按当次 agentCount
    /// 重分配；代理数先在固定格数下增长、再临时下降同时格数增长，之后代理数回升
    /// （仍低于已有代理容量，因此不触发代理侧重分配）时，m_CellIndices 长度会落后
    /// 于真实代理数，Count/Scatter 阶段越界写。m_SortedAgents 同理。
    /// </summary>
    [TestFixture]
    public class NavAgentAllocationTests
    {
        private const int BlockSize = 64;
        private const BindingFlags PrivateInstance = BindingFlags.Instance | BindingFlags.NonPublic;

        [Test]
        public void GrowthShrinkGridGrowthGrowth_KeepsActualArrayLengthsCoveringUsage()
        {
            var system = new NavAgentSystem();
            try
            {
                // 100 人 / 121 格
                Ensure(system, 100, 121);
                AssertCovers(system, 100, 121);

                // 150 人 / 121 格：格数不变，代理侧数组必须跟上
                Ensure(system, 150, 121);
                AssertCovers(system, 150, 121);

                // 人数临时降到 30，格数涨到 441
                Ensure(system, 30, 441);
                AssertCovers(system, 30, 441);

                // 人数增到 180，格数保持 441（180 低于已有代理容量 200，不触发代理侧扩容）
                Ensure(system, 180, 441);
                AssertCovers(system, 180, 441);
            }
            finally
            {
                system.OnDestroy();
            }
        }

        private static void Ensure(NavAgentSystem system, int agentCount, int cellCount)
        {
            Invoke(system, "EnsureCapacity", agentCount, NavConfig.Default);
            Invoke(system, "EnsureGridCapacity", cellCount);
        }

        private static void Invoke(NavAgentSystem system, string methodName, params object[] args)
        {
            MethodInfo method = typeof(NavAgentSystem).GetMethod(methodName, PrivateInstance);
            Assert.That(method, Is.Not.Null, $"NavAgentSystem.{methodName} not found");
            method.Invoke(system, args);
        }

        private static void AssertCovers(NavAgentSystem system, int agentCount, int cellCount)
        {
            Assert.That(LengthOf(system, "m_CellIndices"), Is.GreaterThanOrEqualTo(agentCount),
                "m_CellIndices length must cover agentCount (Count/Scatter write per agent)");
            Assert.That(LengthOf(system, "m_SortedAgents"), Is.GreaterThanOrEqualTo(agentCount),
                "m_SortedAgents length must cover agentCount");
            Assert.That(LengthOf(system, "m_CellCounts"), Is.GreaterThanOrEqualTo(cellCount),
                "m_CellCounts length must cover cellCount");
            int requiredBlockTotals = (cellCount + BlockSize - 1) / BlockSize + 1;
            Assert.That(LengthOf(system, "m_BlockTotals"), Is.GreaterThanOrEqualTo(requiredBlockTotals),
                "m_BlockTotals length must cover block prefix storage");
        }

        private static int LengthOf(NavAgentSystem system, string fieldName)
        {
            FieldInfo field = typeof(NavAgentSystem).GetField(fieldName, PrivateInstance);
            Assert.That(field, Is.Not.Null, $"NavAgentSystem.{fieldName} not found");
            return ((NativeArray<int>)field.GetValue(system)).Length;
        }
    }
}
#endif
