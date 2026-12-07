using NUnit.Framework;

namespace Ember.Navigation.Tests
{
    /// <summary>
    /// <see cref="NavIndexedHeap"/> 的单元测试：decrease-key 后每节点至多一份（容量可以收到节点数），
    /// 以及位置表残留不会把「不在堆里」的节点误判成「在堆里」。
    /// </summary>
    [TestFixture]
    public unsafe class NavIndexedHeapTests
    {
        private const int N = 64;

        private sealed class Fx : System.IDisposable
        {
            public TestMemory Costs, Items, Positions;

            public Fx(int capacity)
            {
                Costs = TestMemory.Alloc(capacity * sizeof(float));
                Items = TestMemory.Alloc(capacity * sizeof(int));
                // 位置表必须显式清零：裸 AllocHGlobal 里是脏数据。
                Positions = TestMemory.Alloc(N * sizeof(int));
                for (int i = 0; i < N; i++) Positions.As<int>()[i] = 0;
            }

            public void Dispose()
            {
                Costs.Dispose();
                Items.Dispose();
                Positions.Dispose();
            }
        }

        [Test]
        public void RepeatedDecrease_KeepsSingleEntryPerNode()
        {
            using var fx = new Fx(4);
            int count = 0;
            int node = 7;

            for (int step = 0; step < 100; step++)
            {
                float cost = 100f - step;
                Assert.That(NavIndexedHeap.PushOrDecrease(fx.Costs.As<float>(), fx.Items.As<int>(),
                    fx.Positions.As<int>(), 4, ref count, cost, node), Is.True);
                Assert.That(count, Is.EqualTo(1), "同一节点反复下调代价不得重复占槽位");
            }

            Assert.That(NavIndexedHeap.Pop(fx.Costs.As<float>(), fx.Items.As<int>(),
                fx.Positions.As<int>(), ref count, out float costOut, out int nodeOut), Is.True);
            Assert.That(nodeOut, Is.EqualTo(node));
            Assert.That(costOut, Is.EqualTo(1f), "弹出的是最后一次（最小）的代价");
            Assert.That(count, Is.Zero);
        }

        [Test]
        public void CapacityEqualToNodeCount_HoldsAllNodes()
        {
            using var fx = new Fx(N);
            int count = 0;

            // 每格先入一次，再全部下调一次：惰性删除会把这里撑到 2N 份，索引堆仍是 N 份。
            for (int node = 0; node < N; node++)
                Assert.That(NavIndexedHeap.PushOrDecrease(fx.Costs.As<float>(), fx.Items.As<int>(),
                    fx.Positions.As<int>(), N, ref count, 1000f + node, node), Is.True);
            for (int node = N - 1; node >= 0; node--)
                Assert.That(NavIndexedHeap.PushOrDecrease(fx.Costs.As<float>(), fx.Items.As<int>(),
                    fx.Positions.As<int>(), N, ref count, node, node), Is.True);

            Assert.That(count, Is.EqualTo(N), "容量等于节点数即够用");

            int previous = int.MinValue;
            for (int popped = 0; popped < N; popped++)
            {
                Assert.That(NavIndexedHeap.Pop(fx.Costs.As<float>(), fx.Items.As<int>(),
                    fx.Positions.As<int>(), ref count, out float cost, out int poppedNode), Is.True);
                Assert.That(poppedNode, Is.EqualTo(popped), "同代价按节点下标升序，代价即下标，故顺序与下标一致");
                Assert.That(cost, Is.EqualTo((float)popped));
                Assert.That(poppedNode, Is.GreaterThan(previous));
                previous = poppedNode;
            }
            Assert.That(count, Is.Zero);
        }

        [Test]
        public void StalePositions_DoNotClaimMembership()
        {
            using var fx = new Fx(N);

            int count = 0;
            for (int item = 0; item < 8; item++)
                NavIndexedHeap.PushOrDecrease(fx.Costs.As<float>(), fx.Items.As<int>(),
                    fx.Positions.As<int>(), N, ref count, 10f + item, item);

            // 换一次搜索：堆清空，但位置表里还留着上一轮的槽位号。
            count = 0;
            fx.Positions.As<int>()[5] = 3;

            // 槽位 3 里现在没有东西（count = 0），残留位置必须被判为「不在堆里」。
            Assert.That(NavIndexedHeap.PushOrDecrease(fx.Costs.As<float>(), fx.Items.As<int>(),
                fx.Positions.As<int>(), N, ref count, 1f, 5), Is.True);
            Assert.That(count, Is.EqualTo(1));

            Assert.That(NavIndexedHeap.Pop(fx.Costs.As<float>(), fx.Items.As<int>(),
                fx.Positions.As<int>(), ref count, out float cost, out int node), Is.True);
            Assert.That(node, Is.EqualTo(5));
            Assert.That(cost, Is.EqualTo(1f));
        }
    }
}
