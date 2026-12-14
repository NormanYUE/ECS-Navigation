using System;
using Ember.Collision;
using Ember.Navigation;
using NUnit.Framework;
using Unity.Mathematics;

namespace Ember.Navigation.Tests
{
    /// <summary>
    /// 静止休眠判定测试：NavAgentSleepMath 分支、混合半径反例、
    /// 以及真实求解器（NavOrcaMath + NavLinearProgram2D/3D）的静止分离对照。
    /// </summary>
    [TestFixture]
    public unsafe class NavAgentSleepTests
    {
        private const float TH = 2f;
        private const float TS = 1f / 60f;

        // ---------- BasicsAreSleepable ----------

        [Test]
        public void Basics_AcceptsAndRejects()
        {
            // 合法：全零状态；半径 / 最大速度允许为 0。
            Assert.That(Basics(float3.zero, float3.zero, float3.zero, 0.5f, 3f), Is.True);
            Assert.That(Basics(float3.zero, float3.zero, float3.zero, 0f, 0f), Is.True);

            // 速度 / 期望速度非零（含次正规 —— lengthsq 会下溢吞掉）。
            Assert.That(Basics(float3.zero, new float3(1e-3f, 0f, 0f), float3.zero, 0.5f, 3f), Is.False);
            Assert.That(Basics(float3.zero, new float3(1e-44f, 0f, 0f), float3.zero, 0.5f, 3f), Is.False);
            Assert.That(Basics(float3.zero, float3.zero, new float3(0f, 1e-3f, 0f), 0.5f, 3f), Is.False);
            Assert.That(Basics(float3.zero, float3.zero, new float3(0f, 1e-44f, 0f), 0.5f, 3f), Is.False);

            // 位置非有限。
            Assert.That(Basics(new float3(float.NaN, 0f, 0f), float3.zero, float3.zero, 0.5f, 3f), Is.False);
            Assert.That(Basics(new float3(0f, float.PositiveInfinity, 0f), float3.zero, float3.zero, 0.5f, 3f), Is.False);

            // 半径 / 速度非法。
            Assert.That(Basics(float3.zero, float3.zero, float3.zero, -0.1f, 3f), Is.False);
            Assert.That(Basics(float3.zero, float3.zero, float3.zero, float.NaN, 3f), Is.False);
            Assert.That(Basics(float3.zero, float3.zero, float3.zero, 0.5f, -1f), Is.False);
            Assert.That(Basics(float3.zero, float3.zero, float3.zero, 0.5f, float.PositiveInfinity), Is.False);

            // 时间视界 / 时间步长非正或非有限（含 timeHorizonObst = +Inf）。
            Assert.That(Basics(float3.zero, float3.zero, float3.zero, 0.5f, 3f, timeHorizon: 0f), Is.False);
            Assert.That(Basics(float3.zero, float3.zero, float3.zero, 0.5f, 3f, timeHorizon: float.NaN), Is.False);
            Assert.That(Basics(float3.zero, float3.zero, float3.zero, 0.5f, 3f, timeHorizon: float.PositiveInfinity), Is.False);
            Assert.That(Basics(float3.zero, float3.zero, float3.zero, 0.5f, 3f, timeHorizonObst: 0f), Is.False);
            Assert.That(Basics(float3.zero, float3.zero, float3.zero, 0.5f, 3f, timeHorizonObst: float.PositiveInfinity), Is.False);
            Assert.That(Basics(float3.zero, float3.zero, float3.zero, 0.5f, 3f, timeStep: 0f), Is.False);
            Assert.That(Basics(float3.zero, float3.zero, float3.zero, 0.5f, 3f, timeStep: float.PositiveInfinity), Is.False);
        }

        [Test]
        public void Basics_RejectsOwnNegativeRadius_BeforeNeighbors()
        {
            // 运行时 NavAgentJob 在邻居判定前用 BasicsAreSleepable 校验本体参数；
            // 复现 Unity 失败输入：radius=-0.5, th=2.018506, count=1。
            const float radius = -0.5f;
            const float th = 2.018506f;
            bool basics = Basics(float3.zero, float3.zero, float3.zero, radius, 3f, th);
            Assert.That(basics, Is.False);

            int[] idx = { 0 };
            float[] dists = { 0.00040784036f };
            float3[] vels = { float3.zero };
            float[] radii = { 0f };
            // && 短路：Basics 已拒绝本体负半径，不得进入邻居安全判定。
            Assert.That(basics && Safe(radius, th, 1, idx, dists, vels, radii), Is.False);
        }

        // ---------- NeighborsAreSleepSafe ----------

        [Test]
        public void Neighbors_ZeroCount_IsSafeWithNullPointers()
        {
            // 回归：count<=0 不得解引用任何指针。
            Assert.That(NavAgentSleepMath.NeighborsAreSleepSafe(0.5f, TH, 0, null, null, null, null), Is.True);
            Assert.That(NavAgentSleepMath.NeighborsAreSleepSafe(0.5f, TH, -3, null, null, null, null), Is.True);
        }

        [Test]
        public void Neighbors_RejectsUnsafeStates()
        {
            // 全部静止且严格分离（半径 0.5+0.5，余量 0.02，阈值 1.02；dist 2 安全）。
            int[] idx = { 0, 1 };
            float[] dists = { 4f, 9f };
            float3[] vels = { float3.zero, float3.zero };
            float[] radii = { 0.5f, 0.5f };
            Assert.That(Safe(0.5f, TH, idx.Length, idx, dists, vels, radii), Is.True);

            // 邻居运动（含次正规微小速度）。
            vels[1] = new float3(0f, 0f, 1e-6f);
            Assert.That(Safe(0.5f, TH, idx.Length, idx, dists, vels, radii), Is.False);
            vels[1] = new float3(0f, 0f, 1e-44f);
            Assert.That(Safe(0.5f, TH, idx.Length, idx, dists, vels, radii), Is.False);
            vels[1] = float3.zero;

            // 明确可精确表示的相切 / 余量边界：combined = 0.5 + 0.25 = 0.75，
            // exactTh = 25 -> margin = 0.01f * 25f = 0.25f，threshold = 1f 精确，
            // threshold^2 = 1f 精确，不受单/双精度中间舍入影响。
            const float exactTh = 25f;
            float[] boundaryRadii = { 0.25f, 0.5f };
            dists[0] = 1f;        // dist^2 == threshold^2，恰好相切
            Assert.That(Safe(0.5f, exactTh, idx.Length, idx, dists, vels, boundaryRadii), Is.False);
            dists[0] = 0.5625f;   // dist = 0.75，位于余量内
            Assert.That(Safe(0.5f, exactTh, idx.Length, idx, dists, vels, boundaryRadii), Is.False);
            dists[0] = 1.5625f;   // dist = 1.25，明确分离
            Assert.That(Safe(0.5f, exactTh, idx.Length, idx, dists, vels, boundaryRadii), Is.True);
            dists[0] = 4f;

            // 距离 NaN / +Inf。
            dists[0] = float.NaN;
            Assert.That(Safe(0.5f, TH, idx.Length, idx, dists, vels, radii), Is.False);
            dists[0] = float.PositiveInfinity;
            Assert.That(Safe(0.5f, TH, idx.Length, idx, dists, vels, radii), Is.False);
            dists[0] = 4f;

            // 半径 NaN / 负 / +Inf。
            radii[1] = float.NaN;
            Assert.That(Safe(0.5f, TH, idx.Length, idx, dists, vels, radii), Is.False);
            radii[1] = -0.5f;
            Assert.That(Safe(0.5f, TH, idx.Length, idx, dists, vels, radii), Is.False);
            radii[1] = float.PositiveInfinity;
            Assert.That(Safe(0.5f, TH, idx.Length, idx, dists, vels, radii), Is.False);
            radii[1] = 0.5f;

            // 邻居半径 0 合法，但重叠 / 余量内仍必须拒绝。
            radii[1] = 0f;
            Assert.That(Safe(0.5f, TH, idx.Length, idx, dists, vels, radii), Is.True);
            dists[1] = 0.25f;   // dist = 0.5 == combined，位于余量内
            Assert.That(Safe(0.5f, TH, idx.Length, idx, dists, vels, radii), Is.False);
            dists[1] = 9f;
            radii[1] = 0.5f;
        }

        [Test]
        public void Neighbors_MixedRadii_PerNeighborThresholds()
        {
            // 反例：第一个邻居小且分离，第二个更大且重叠 → 必须逐邻居用 radii[other] 拒绝。
            int[] idx = { 0, 1 };
            float[] dists = { 4f, 0.04f };
            float3[] vels = { float3.zero, float3.zero };
            float[] radii = { 0.3f, 1.5f };
            Assert.That(Safe(0.5f, TH, idx.Length, idx, dists, vels, radii), Is.False);

            // 顺序颠倒结论不变。
            int[] rev = { 1, 0 };
            float[] revDists = { 0.04f, 4f };
            float[] revRadii = { 1.5f, 0.3f };
            Assert.That(Safe(0.5f, TH, rev.Length, rev, revDists, vels, revRadii), Is.False);

            // 混合半径但都严格分离 → 放行（0.82 < 1.3；2.02 < 2.6）。
            float[] okDists = { 1.3f * 1.3f, 2.6f * 2.6f };
            Assert.That(Safe(0.5f, TH, idx.Length, idx, okDists, vels, radii), Is.True);

            // 间接索引：距离按查询序（i），速度 / 半径按代理索引（other）。
            float3[] bigVels = { float3.zero, new float3(5f, 0f, 0f), float3.zero, float3.zero, float3.zero, float3.zero };
            float[] bigRadii = { 9f, 9f, 9f, 9f, 9f, 0.5f };
            int[] indirect = { 5, 1 };
            float[] indDists = { 4f, 9f };   // other=5：阈值 1.02，distSq 4 安全；other=1：半径 9 → 阈值 9.52，distSq 9 不足
            Assert.That(Safe(0.5f, TH, indirect.Length, indirect, indDists, bigVels, bigRadii), Is.False);
            bigVels[1] = float3.zero;
            bigRadii[1] = 0.5f;
            Assert.That(Safe(0.5f, TH, indirect.Length, indirect, indDists, bigVels, bigRadii), Is.True);
        }

        // ---------- 真实求解器对照（静止分离 → 跳过与原求解等价） ----------

        [Test]
        public void Solver_SeparatedStaticAgent_ZeroVelocity_XY()
        {
            AssertSeparatesToZero(CollisionDimension.XY, new float3(2f, 0f, 0f), new float3(0f, 0f, 1f));
        }

        [Test]
        public void Solver_SeparatedStaticAgent_ZeroVelocity_XZ()
        {
            AssertSeparatesToZero(CollisionDimension.XZ, new float3(2f, 0f, 0f), new float3(0f, 1f, 0f));
        }

        [Test]
        public void Solver_SeparatedStaticAgent_ZeroVelocity_3D()
        {
            // 平面法线为零即三维模式（NavOrcaMath3D + NavLinearProgram3D）。
            AssertSeparatesToZero(CollisionDimension.XYZ, new float3(2f, 0f, 0f), float3.zero);
        }

        [Test]
        public void Solver_OverlappingStaticAgent_NotSleepSafe()
        {
            // 重叠（dist 0.4 < 半径和 1.0）：判定必须拒绝；且 v=0 不满足约束（Offset > 0）。
            float3 position = float3.zero;
            float3 neighborPosition = new float3(0.4f, 0f, 0f);
            float3 planeNormal = new float3(0f, 0f, 1f);

            NavOrcaLine line;
            bool built = NavOrcaMath.AgentConstraint(position, float3.zero, 0.5f,
                neighborPosition, float3.zero, 0.5f, TH, TS, planeNormal, out line);
            Assert.That(built, Is.True);
            Assert.That(line.Offset, Is.GreaterThan(0f));

            int[] idx = { 0 };
            float[] dists = { 0.16f };
            float3[] vels = { float3.zero };
            float[] radii = { 0.5f };
            Assert.That(Safe(0.5f, TH, idx.Length, idx, dists, vels, radii), Is.False);
        }

        private static void AssertSeparatesToZero(CollisionDimension dimension, float3 neighborPosition, float3 planeNormal)
        {
            float3 position = float3.zero;
            float3 preferred = float3.zero;
            float maxSpeed = 3f;

            NavOrcaLine line;
            bool built = NavOrcaMath.AgentConstraint(position, float3.zero, 0.5f,
                neighborPosition, float3.zero, 0.5f, TH, TS, planeNormal, out line);
            Assert.That(built, Is.True);
            // 锥外分支：v=0 满足约束（Offset < 0）。
            Assert.That(line.Offset, Is.LessThan(0f));

            NavOrcaLine* lines = stackalloc NavOrcaLine[1];
            lines[0] = line;
            float3 result;
            if (math.lengthsq(planeNormal) > 0f)
            {
                NavOrcaLine* scratch = stackalloc NavOrcaLine[1];
                bool ok = NavLinearProgram2D.Solve(lines, 1, 0, maxSpeed, preferred, dimension, scratch, out result);
                Assert.That(ok, Is.True);
            }
            else
            {
                bool ok = NavLinearProgram3D.Solve(lines, 1, maxSpeed, preferred, out result);
                Assert.That(ok, Is.True);
            }
            Assert.That(math.length(result), Is.LessThan(1e-5f));

            // 同一状态下休眠判定放行 —— 跳过与原求解等价。
            int[] idx = { 0 };
            float[] dists = { math.lengthsq(neighborPosition - position) };
            float3[] vels = { float3.zero };
            float[] radii = { 0.5f };
            Assert.That(Basics(position, float3.zero, preferred, 0.5f, maxSpeed), Is.True);
            Assert.That(Safe(0.5f, TH, idx.Length, idx, dists, vels, radii), Is.True);
        }

        // ---------- 参考实现对拍（压缩规模） ----------

        [Test]
        public void Oracle_Randomized_AgreesWithReference()
        {
            var rng = new System.Random(20261214);
            for (int iter = 0; iter < 5000; iter++)
            {
                // 只生成本体参数合法的输入：非法本体参数由 Basics 测试与组合 short-circuit 覆盖。
                float radius = PickValidRadius(rng);
                float th = PickPositiveTimeHorizon(rng);
                int count = rng.Next(0, 5);
                int capacity = Math.Max(1, count);
                var indices = new int[capacity];
                var dists = new float[capacity];
                var vels = new float3[capacity];
                var radii = new float[capacity];
                bool expected = true;
                for (int i = 0; i < capacity; i++)
                {
                    indices[i] = i;   // 索引恒在数组范围内
                    float neighborRadius = PickRadius(rng);
                    radii[i] = neighborRadius;
                    bool neighborValid = neighborRadius >= 0f && !float.IsNaN(neighborRadius)
                        && !float.IsInfinity(neighborRadius);
                    vels[i] = rng.Next(0, 4) == 0 ? RandomVelocity(rng) : float3.zero;
                    bool velocityZero = vels[i].x == 0f && vels[i].y == 0f && vels[i].z == 0f;

                    double combined = Math.Max(1e-5,
                        (double)radius + (neighborValid ? (double)neighborRadius : 0.0));
                    float distSq;
                    bool clearlySeparated;
                    switch (rng.Next(0, 6))
                    {
                        case 0:
                            distSq = float.NaN;
                            clearlySeparated = false;
                            break;
                        case 1:
                            distSq = float.PositiveInfinity;
                            clearlySeparated = false;
                            break;
                        case 2:
                        {
                            double d = Math.Max(0.0, combined - 0.25);
                            distSq = (float)(d * d);
                            clearlySeparated = false;
                            break;
                        }
                        case 3:
                        {
                            // 明确分离：比余量多出 0.25 的量化间隙，远离 1ULP 临界区。
                            double d = combined + 0.01 * (double)th + 0.25;
                            distSq = (float)(d * d);
                            clearlySeparated = true;
                            break;
                        }
                        case 4:
                        {
                            double d = combined;
                            distSq = (float)(d * d);
                            clearlySeparated = false;
                            break;
                        }
                        default:
                        {
                            double d = combined + 0.5 * 0.01 * (double)th;
                            distSq = (float)(d * d);
                            clearlySeparated = false;   // 余量内
                            break;
                        }
                    }
                    dists[i] = distSq;
                    if (i < count && !(neighborValid && velocityZero && clearlySeparated))
                        expected = false;
                }

                bool actual = Safe(radius, th, count, indices, dists, vels, radii);
                Assert.That(actual, Is.EqualTo(expected), $"iter={iter} radius={radius} th={th} count={count}");
                // 每个判定通过的配置都交给真实 NavOrcaMath + 线性规划复核。
                if (actual && count > 0)
                    AssertSeparatesToZeroWithOrca(radius, th, count, dists, radii);
            }

            for (int iter = 0; iter < 5000; iter++)
            {
                float3 position = rng.Next(0, 8) == 0 ? new float3(float.NaN, 0f, 0f) : float3.zero;
                float3 velocity = rng.Next(0, 3) == 0 ? RandomVelocity(rng) : float3.zero;
                float3 preferred = rng.Next(0, 3) == 0 ? RandomVelocity(rng) : float3.zero;
                float r = PickRadius(rng);
                float ms = PickRadius(rng);
                float th = rng.Next(0, 8) == 0 ? RandomSigned(rng) : PickPositive(rng);
                float tho = rng.Next(0, 8) == 0 ? RandomSigned(rng) : PickPositive(rng);
                float ts = rng.Next(0, 8) == 0 ? RandomSigned(rng) : PickPositive(rng);

                bool actual = NavAgentSleepMath.BasicsAreSleepable(position, velocity, preferred, r, ms, th, tho, ts);
                bool expected = ReferenceBasics(position, velocity, preferred, r, ms, th, tho, ts);
                Assert.That(actual, Is.EqualTo(expected), $"iter={iter}");
            }
        }

        private static void AssertSeparatesToZeroWithOrca(
            float radius, float th, int count, float[] dists, float[] radii)
        {
            NavOrcaLine* lines = stackalloc NavOrcaLine[count];
            float3 planeNormal = new float3(0f, 0f, 1f);
            for (int i = 0; i < count; i++)
            {
                float3 neighborPosition = new float3(math.sqrt(dists[i]), 0f, 0f);
                bool built = NavOrcaMath.AgentConstraint(float3.zero, float3.zero, radius,
                    neighborPosition, float3.zero, radii[i], th, TS, planeNormal, out lines[i]);
                Assert.That(built, Is.True, $"neighbor {i} constraint build");
                Assert.That(lines[i].Offset, Is.LessThan(0f),
                    $"neighbor {i} v=0 must satisfy cut-cone outside half-plane");
            }
            NavOrcaLine* scratch = stackalloc NavOrcaLine[count];
            bool ok = NavLinearProgram2D.Solve(lines, count, 0, 3f, float3.zero,
                CollisionDimension.XY, scratch, out float3 result);
            Assert.That(ok, Is.True);
            Assert.That(math.length(result), Is.LessThan(1e-5f));
        }

        // ---------- 参考实现（独立书写） ----------

        private static bool ReferenceBasics(
            float3 position, float3 velocity, float3 preferred,
            float radius, float maxSpeed, float th, float tho, float ts)
        {
            if (velocity.x != 0f || velocity.y != 0f || velocity.z != 0f) return false;
            if (preferred.x != 0f || preferred.y != 0f || preferred.z != 0f) return false;
            if (float.IsNaN(position.x) || float.IsInfinity(position.x)) return false;
            if (float.IsNaN(position.y) || float.IsInfinity(position.y)) return false;
            if (float.IsNaN(position.z) || float.IsInfinity(position.z)) return false;
            if (radius < 0f || float.IsNaN(radius) || float.IsInfinity(radius)) return false;
            if (maxSpeed < 0f || float.IsNaN(maxSpeed) || float.IsInfinity(maxSpeed)) return false;
            if (!(th > 0f) || float.IsNaN(th) || float.IsInfinity(th)) return false;
            if (!(tho > 0f) || float.IsNaN(tho) || float.IsInfinity(tho)) return false;
            if (!(ts > 0f) || float.IsNaN(ts) || float.IsInfinity(ts)) return false;
            return true;
        }

        // ---------- 随机输入 ----------

        private static float PickRadius(System.Random rng) => rng.Next(0, 6) switch
        {
            0 => 0f,
            1 => 1e-7f,
            2 => 0.2f + (float)rng.NextDouble(),
            3 => -0.5f,
            4 => float.NaN,
            _ => float.PositiveInfinity,
        };

        private static float PickPositive(System.Random rng) =>
            rng.Next(0, 8) == 0 ? 0f : PickPositiveTimeHorizon(rng);

        private static float PickPositiveTimeHorizon(System.Random rng) =>
            0.1f + (float)rng.NextDouble() * 4f;

        private static float PickValidRadius(System.Random rng) => rng.Next(0, 4) switch
        {
            0 => 0f,
            1 => 1e-7f,
            2 => 0.2f + (float)rng.NextDouble(),
            _ => 1.5f,
        };

        private static float RandomSigned(System.Random rng)
        {
            double v = (rng.NextDouble() - 0.5) * 8.0;
            return v == 0 ? 1f : (float)v;
        }

        private static float3 RandomVelocity(System.Random rng) => rng.Next(0, 5) switch
        {
            0 => new float3(1e-44f, 0f, 0f),
            1 => new float3(0f, float.NaN, 0f),
            2 => new float3(float.PositiveInfinity, 0f, 0f),
            3 => new float3((float)(rng.NextDouble() * 2f - 1f), 0f, 0f),
            _ => new float3(0f, 0f, (float)(rng.NextDouble() * 2f - 1f)),
        };

        // ---------- 便捷包装 ----------

        private static bool Basics(float3 position, float3 velocity, float3 preferred, float radius, float maxSpeed,
            float timeHorizon = TH, float timeHorizonObst = 4f, float timeStep = TS) =>
            NavAgentSleepMath.BasicsAreSleepable(position, velocity, preferred, radius, maxSpeed,
                timeHorizon, timeHorizonObst, timeStep);

        private static bool Safe(float radius, float th, int count, int[] indices, float[] dists, float3[] vels, float[] radii)
        {
            fixed (int* pi = indices)
            fixed (float* pd = dists)
            fixed (float3* pv = vels)
            fixed (float* pr = radii)
                return NavAgentSleepMath.NeighborsAreSleepSafe(radius, th, count, pi, pd, pv, pr);
        }
    }
}
