namespace Ember.Navigation
{
    /// <summary>
    /// 带 decrease-key 的二叉最小堆（裸指针、零分配），体素级 A* 与簇级搜索用。
    ///
    /// <b>为什么不用惰性删除</b>：惰性删除把「同一节点代价变小」当作一个新元素再入堆一次，
    /// 同一节点在堆里可以有任意多份（弹出时跳过过期的那几份）。代价是堆容量必须按节点数的
    /// 倍数预留 —— 体素级 A* 就是常驻「整张网格 × 8」的堆数组，而那些槽位里绝大部分
    /// 永远不会被写到。带体内位置表后每个节点在堆里至多一份，容量可以收到节点数本身。
    ///
    /// <b>位置表为什么可以不清零</b>：位置表与节点数等长，若每次搜索前整体清零，
    /// 就等于把刚省掉的 O(节点数) 又付了回来。这里把位置定义成「槽位 + 1」这个索引缓存，
    /// 「在不在堆里」就地验证：<c>items[position[item] - 1] == item</c>。
    /// 残留的旧位置指向的槽位里放着别的节点（或已越界），验证不通过，于是被当作未入堆
    /// 重新插入；万一验证通过，说明该节点此刻确实在这个槽位上 —— 两种情况都得到正确结论。
    /// 位置表因此只是缓存，不是需要重置的语义状态。
    ///
    /// 元素 = (float 代价, int 节点)；同代价按节点下标升序弹出，保证确定性。
    /// <c>positions</c> 允许为 null：此时退化为惰性删除（仅供不提供位置表的调用方，
    /// 其容量需按倍数预留）。所有权在调用方。
    /// </summary>
    public static unsafe class NavIndexedHeap
    {
        /// <summary>
        /// 入堆；节点已在堆内则下调代价并从原位置向上恢复堆序（decrease-key）。
        /// 返回 false 只可能是堆满 —— 走 decrease-key 的那条路不会再申请新槽位。
        /// </summary>
        public static bool PushOrDecrease(float* costs, int* items, int* positions, int capacity,
            ref int count, float cost, int item)
        {
            int slot = SlotOf(items, positions, count, item);
            if (slot >= 0)
            {
                // 同一轮搜索里 f 只降不升（调用方仅在 candidate < g 时进这里），故只需上浮。
                if (cost < costs[slot]) costs[slot] = cost;
                SiftUp(costs, items, positions, slot);
                return true;
            }

            if (count >= capacity) return false;

            slot = count++;
            costs[slot] = cost;
            items[slot] = item;
            if (positions != null) positions[item] = slot + 1;
            SiftUp(costs, items, positions, slot);
            return true;
        }

        /// <summary>弹出最小元。count 为 0 时返回 false。</summary>
        public static bool Pop(float* costs, int* items, int* positions, ref int count,
            out float cost, out int item)
        {
            cost = default;
            item = default;
            if (count <= 0) return false;

            cost = costs[0];
            item = items[0];
            if (positions != null) positions[item] = 0;

            count--;
            if (count > 0)
            {
                costs[0] = costs[count];
                items[0] = items[count];
                if (positions != null) positions[items[0]] = 1;
                SiftDown(costs, items, positions, count, 0);
            }
            return true;
        }

        /// <summary>节点当前所在槽位；不在堆内返回 -1（含位置表缺失）。</summary>
        private static int SlotOf(int* items, int* positions, int count, int item)
        {
            if (positions == null) return -1;
            int slot = positions[item] - 1;
            // 越界 = 上一次搜索留下的槽位号，不是异常状态。
            if (slot < 0 || slot >= count) return -1;
            return items[slot] == item ? slot : -1;
        }

        private static void SiftUp(float* costs, int* items, int* positions, int i)
        {
            while (i > 0)
            {
                int parent = (i - 1) / 2;
                if (Compare(costs[parent], items[parent], costs[i], items[i]) <= 0) break;
                Swap(costs, items, positions, i, parent);
                i = parent;
            }
        }

        private static void SiftDown(float* costs, int* items, int* positions, int count, int i)
        {
            for (;;)
            {
                int left = i * 2 + 1;
                int right = left + 1;
                int smallest = i;

                if (left < count
                    && Compare(costs[left], items[left], costs[smallest], items[smallest]) < 0)
                    smallest = left;
                if (right < count
                    && Compare(costs[right], items[right], costs[smallest], items[smallest]) < 0)
                    smallest = right;
                if (smallest == i) break;

                Swap(costs, items, positions, i, smallest);
                i = smallest;
            }
        }

        private static int Compare(float costA, int itemA, float costB, int itemB)
        {
            int byCost = costA.CompareTo(costB);
            return byCost != 0 ? byCost : itemA.CompareTo(itemB);
        }

        private static void Swap(float* costs, int* items, int* positions, int a, int b)
        {
            (costs[a], costs[b]) = (costs[b], costs[a]);
            (items[a], items[b]) = (items[b], items[a]);
            if (positions == null) return;
            positions[items[a]] = a + 1;
            positions[items[b]] = b + 1;
        }
    }
}
