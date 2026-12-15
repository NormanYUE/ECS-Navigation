using System;
using System.Runtime.InteropServices;
using Ember.Core;
using NUnit.Framework;
using Unity.Mathematics;

namespace Ember.Navigation.Tests
{
    /// <summary>
    /// NavAgentSnapshot 纯托管单元测试：用 TestMemory 裸内存直调生产 Burst direct-call
    /// 静态方法，与逐行参考实现逐位对拍，并带哨兵防越界。
    /// 不依赖 NativeArray / Unity 运行时，dotnet test 可直接执行。
    /// </summary>
    public unsafe class NavAgentSnapshotTests
    {
        private static readonly float3 PositionSentinel = new float3(777.5f, -888.25f, 999.75f);
        private static readonly float3 VelocitySentinel = new float3(101.5f, 202.25f, 303.75f);
        private static readonly float3 PreferredSentinel = new float3(-11.5f, -22.25f, -33.75f);
        private const float RadiusSentinel = 4242.5f;
        private const float MaxSpeedSentinel = -1313.25f;
        private const float NeighborDistSentinel = 2718.25f;
        private const byte ModeSentinel = 0xAB;

        private static void AssertFloatBits(float actual, float expected, string context)
        {
            Assert.That(BitConverter.SingleToInt32Bits(actual),
                Is.EqualTo(BitConverter.SingleToInt32Bits(expected)), context);
        }

        private static void AssertFloat3Bits(float3 actual, float3 expected, string context)
        {
            AssertFloatBits(actual.x, expected.x, context + ".x");
            AssertFloatBits(actual.y, expected.y, context + ".y");
            AssertFloatBits(actual.z, expected.z, context + ".z");
        }

        private static void FillInputs(
            LocalTransform* transforms,
            LinearVelocity* velocities,
            NavAgent* agents,
            NavDesiredVelocity* desired,
            int count,
            int seed = 0)
        {
            for (int row = 0; row < count; row++)
            {
                int i = row + seed;
                float f = i + 1;
                float3 position = new float3(
                    (i % 7) * 0.75f - 3.5f,
                    2f - (i % 5) * 1.25f,
                    (i % 9) * 0.5f - 2.25f);
                transforms[row] = new LocalTransform(position, quaternion.identity, 1f + (i % 3));
                velocities[row] = new LinearVelocity(new float3(f * 0.1f, -f * 0.2f, f * 0.05f));
                agents[row] = new NavAgent(
                    0.25f + (i % 4) * 0.5f,
                    3.5f + (i % 3) * 1.25f,
                    (i & 1) == 0 ? NavAgentMode.Ground : NavAgentMode.Flying,
                    2f + (i % 5) * 0.5f,
                    (byte)(i % 4),
                    (i % 3) * 0.25f);
                desired[row] = new NavDesiredVelocity(new float3(-f * 0.03f, f * 0.07f, -f * 0.11f));
            }
        }

        private static void SetRow(
            LocalTransform* transforms,
            LinearVelocity* velocities,
            NavAgent* agents,
            NavDesiredVelocity* desired,
            int row,
            float3 position,
            float3 velocity,
            float3 preferred,
            float radius,
            float maxSpeed,
            NavAgentMode mode,
            float neighborDist)
        {
            transforms[row] = new LocalTransform(position, quaternion.identity, 1f);
            velocities[row] = new LinearVelocity(velocity);
            desired[row] = new NavDesiredVelocity(preferred);
            agents[row] = new NavAgent(radius, maxSpeed, mode, neighborDist, 0, 0f);
        }

        private static void FillGatherSentinels(
            float3* positions,
            float3* outVelocities,
            float3* preferred,
            float* radii,
            float* maxSpeeds,
            float* neighborDists,
            byte* modes,
            int capacity)
        {
            for (int i = 0; i < capacity; i++)
            {
                positions[i] = PositionSentinel;
                outVelocities[i] = VelocitySentinel;
                preferred[i] = PreferredSentinel;
                radii[i] = RadiusSentinel;
                maxSpeeds[i] = MaxSpeedSentinel;
                neighborDists[i] = NeighborDistSentinel;
                modes[i] = ModeSentinel;
            }
        }

        private static void AssertGatherSentinels(
            float3* positions,
            float3* outVelocities,
            float3* preferred,
            float* radii,
            float* maxSpeeds,
            float* neighborDists,
            byte* modes,
            int capacity,
            int begin,
            int count)
        {
            for (int i = 0; i < capacity; i++)
            {
                if (i >= begin && i < begin + count) continue;
                AssertFloat3Bits(positions[i], PositionSentinel, "positions[" + i + "] sentinel");
                AssertFloat3Bits(outVelocities[i], VelocitySentinel, "velocities[" + i + "] sentinel");
                AssertFloat3Bits(preferred[i], PreferredSentinel, "preferred[" + i + "] sentinel");
                AssertFloatBits(radii[i], RadiusSentinel, "radii[" + i + "] sentinel");
                AssertFloatBits(maxSpeeds[i], MaxSpeedSentinel, "maxSpeeds[" + i + "] sentinel");
                AssertFloatBits(neighborDists[i], NeighborDistSentinel, "neighborDists[" + i + "] sentinel");
                Assert.That(modes[i], Is.EqualTo(ModeSentinel), "modes[" + i + "] sentinel");
            }
        }

        private static void AssertGatheredRow(
            float3* positions,
            float3* outVelocities,
            float3* preferred,
            float* radii,
            float* maxSpeeds,
            float* neighborDists,
            byte* modes,
            int outIndex,
            LocalTransform* transforms,
            LinearVelocity* velocities,
            NavAgent* agents,
            NavDesiredVelocity* desired,
            int sourceRow)
        {
            NavAgent agent = agents[sourceRow];
            AssertFloat3Bits(positions[outIndex], transforms[sourceRow].Position, "positions[" + outIndex + "]");
            AssertFloat3Bits(outVelocities[outIndex], velocities[sourceRow].Value, "velocities[" + outIndex + "]");
            AssertFloat3Bits(preferred[outIndex], desired[sourceRow].Value, "preferred[" + outIndex + "]");
            AssertFloatBits(radii[outIndex], agent.Radius, "radii[" + outIndex + "]");
            AssertFloatBits(maxSpeeds[outIndex], agent.MaxSpeed, "maxSpeeds[" + outIndex + "]");
            AssertFloatBits(neighborDists[outIndex], agent.NeighborDist, "neighborDists[" + outIndex + "]");
            Assert.That(modes[outIndex], Is.EqualTo((byte)agent.Mode), "modes[" + outIndex + "]");
        }

        private static void AssertGatherMatchesRowReference(int count, int offset, int tailPadding)
        {
            int inputCapacity = Math.Max(count, 1);
            int capacity = offset + count + tailPadding;

            using TestMemory transformsMem = TestMemory.Alloc((long)inputCapacity * sizeof(LocalTransform));
            using TestMemory velocitiesMem = TestMemory.Alloc((long)inputCapacity * sizeof(LinearVelocity));
            using TestMemory agentsMem = TestMemory.Alloc((long)inputCapacity * sizeof(NavAgent));
            using TestMemory desiredMem = TestMemory.Alloc((long)inputCapacity * sizeof(NavDesiredVelocity));
            LocalTransform* transforms = transformsMem.As<LocalTransform>();
            LinearVelocity* velocities = velocitiesMem.As<LinearVelocity>();
            NavAgent* agents = agentsMem.As<NavAgent>();
            NavDesiredVelocity* desired = desiredMem.As<NavDesiredVelocity>();
            FillInputs(transforms, velocities, agents, desired, count);

            using TestMemory positionsMem = TestMemory.Alloc((long)capacity * sizeof(float3));
            using TestMemory outVelocitiesMem = TestMemory.Alloc((long)capacity * sizeof(float3));
            using TestMemory preferredMem = TestMemory.Alloc((long)capacity * sizeof(float3));
            using TestMemory radiiMem = TestMemory.Alloc((long)capacity * sizeof(float));
            using TestMemory maxSpeedsMem = TestMemory.Alloc((long)capacity * sizeof(float));
            using TestMemory neighborDistsMem = TestMemory.Alloc((long)capacity * sizeof(float));
            using TestMemory modesMem = TestMemory.Alloc((long)capacity * sizeof(byte));
            float3* positions = positionsMem.As<float3>();
            float3* outVelocities = outVelocitiesMem.As<float3>();
            float3* preferred = preferredMem.As<float3>();
            float* radii = radiiMem.As<float>();
            float* maxSpeeds = maxSpeedsMem.As<float>();
            float* neighborDists = neighborDistsMem.As<float>();
            byte* modes = modesMem.As<byte>();
            FillGatherSentinels(positions, outVelocities, preferred, radii, maxSpeeds, neighborDists, modes, capacity);

            float maxRadius = 0f;
            float3 min = new float3(float.MaxValue);
            float3 max = new float3(float.MinValue);
            NavAgentSnapshot.GatherChunk(
                transforms, velocities, agents, desired, count,
                positions + offset, outVelocities + offset, preferred + offset,
                radii + offset, maxSpeeds + offset, neighborDists + offset, modes + offset,
                ref maxRadius, ref min, ref max);

            float expectedMaxRadius = 0f;
            float3 expectedMin = new float3(float.MaxValue);
            float3 expectedMax = new float3(float.MinValue);
            for (int row = 0; row < count; row++)
            {
                NavAgent agent = agents[row];
                float3 position = transforms[row].Position;
                AssertGatheredRow(positions, outVelocities, preferred, radii, maxSpeeds, neighborDists,
                    modes, offset + row, transforms, velocities, agents, desired, row);
                expectedMaxRadius = math.max(expectedMaxRadius, agent.Radius);
                expectedMin = math.min(expectedMin, position);
                expectedMax = math.max(expectedMax, position);
            }
            AssertFloatBits(maxRadius, expectedMaxRadius, "maxRadius");
            AssertFloat3Bits(min, expectedMin, "min");
            AssertFloat3Bits(max, expectedMax, "max");
            AssertGatherSentinels(positions, outVelocities, preferred, radii, maxSpeeds, neighborDists,
                modes, capacity, offset, count);
        }

        [TestCase(0, 0)]
        [TestCase(1, 0)]
        [TestCase(2, 5)]
        [TestCase(63, 1)]
        [TestCase(64, 0)]
        [TestCase(65, 4)]
        [TestCase(128, 2)]
        [TestCase(257, 7)]
        public void GatherChunk_MatchesRowReference_WithOffsetAndSentinels(int count, int offset)
        {
            AssertGatherMatchesRowReference(count, offset, 2);
        }

        [Test]
        public void GatherChunk_NegativeCoordinatesAndVariedRadiusModes_CopiesAndAggregates()
        {
            const int count = 4;
            const int offset = 2;
            const int tailPadding = 2;
            int capacity = offset + count + tailPadding;

            using TestMemory transformsMem = TestMemory.Alloc((long)count * sizeof(LocalTransform));
            using TestMemory velocitiesMem = TestMemory.Alloc((long)count * sizeof(LinearVelocity));
            using TestMemory agentsMem = TestMemory.Alloc((long)count * sizeof(NavAgent));
            using TestMemory desiredMem = TestMemory.Alloc((long)count * sizeof(NavDesiredVelocity));
            LocalTransform* transforms = transformsMem.As<LocalTransform>();
            LinearVelocity* velocities = velocitiesMem.As<LinearVelocity>();
            NavAgent* agents = agentsMem.As<NavAgent>();
            NavDesiredVelocity* desired = desiredMem.As<NavDesiredVelocity>();
            SetRow(transforms, velocities, agents, desired, 0,
                new float3(-5f, 2f, -3f), new float3(0.5f, -1f, 2f), new float3(-0.25f, 0.75f, -1.5f),
                0.5f, 4f, NavAgentMode.Ground, 3f);
            SetRow(transforms, velocities, agents, desired, 1,
                new float3(1f, -7f, 4f), new float3(-1f, 2f, 0.25f), new float3(1.5f, -0.5f, 0.75f),
                3.25f, 2f, NavAgentMode.Flying, 5f);
            SetRow(transforms, velocities, agents, desired, 2,
                new float3(-2f, -1f, -9f), new float3(2f, -2f, 1f), new float3(0.5f, 1.5f, -2f),
                1f, 3f, NavAgentMode.Ground, 2.5f);
            SetRow(transforms, velocities, agents, desired, 3,
                new float3(0f, 5f, 2f), new float3(1f, 0.25f, -3f), new float3(-1f, -2f, 0.5f),
                2.5f, 5f, NavAgentMode.Flying, 4f);

            using TestMemory positionsMem = TestMemory.Alloc((long)capacity * sizeof(float3));
            using TestMemory outVelocitiesMem = TestMemory.Alloc((long)capacity * sizeof(float3));
            using TestMemory preferredMem = TestMemory.Alloc((long)capacity * sizeof(float3));
            using TestMemory radiiMem = TestMemory.Alloc((long)capacity * sizeof(float));
            using TestMemory maxSpeedsMem = TestMemory.Alloc((long)capacity * sizeof(float));
            using TestMemory neighborDistsMem = TestMemory.Alloc((long)capacity * sizeof(float));
            using TestMemory modesMem = TestMemory.Alloc((long)capacity * sizeof(byte));
            float3* positions = positionsMem.As<float3>();
            float3* outVelocities = outVelocitiesMem.As<float3>();
            float3* preferred = preferredMem.As<float3>();
            float* radii = radiiMem.As<float>();
            float* maxSpeeds = maxSpeedsMem.As<float>();
            float* neighborDists = neighborDistsMem.As<float>();
            byte* modes = modesMem.As<byte>();
            FillGatherSentinels(positions, outVelocities, preferred, radii, maxSpeeds, neighborDists, modes, capacity);

            float maxRadius = 0f;
            float3 min = new float3(float.MaxValue);
            float3 max = new float3(float.MinValue);
            NavAgentSnapshot.GatherChunk(
                transforms, velocities, agents, desired, count,
                positions + offset, outVelocities + offset, preferred + offset,
                radii + offset, maxSpeeds + offset, neighborDists + offset, modes + offset,
                ref maxRadius, ref min, ref max);

            for (int row = 0; row < count; row++)
                AssertGatheredRow(positions, outVelocities, preferred, radii, maxSpeeds, neighborDists,
                    modes, offset + row, transforms, velocities, agents, desired, row);
            AssertFloatBits(maxRadius, 3.25f, "maxRadius");
            AssertFloat3Bits(min, new float3(-5f, -7f, -9f), "min");
            AssertFloat3Bits(max, new float3(1f, 5f, 4f), "max");
            Assert.That(modes[offset], Is.EqualTo((byte)NavAgentMode.Ground));
            Assert.That(modes[offset + 1], Is.EqualTo((byte)NavAgentMode.Flying));
            AssertGatherSentinels(positions, outVelocities, preferred, radii, maxSpeeds, neighborDists,
                modes, capacity, offset, count);
        }

        [Test]
        public void GatherChunk_MultipleChunksHandoff_MatchesRowReferenceAndCarriesAggregates()
        {
            const int countA = 3;
            const int countB = 4;
            const int count = countA + countB;
            const int capacity = count + 2;

            using TestMemory aTransformsMem = TestMemory.Alloc((long)countA * sizeof(LocalTransform));
            using TestMemory aVelocitiesMem = TestMemory.Alloc((long)countA * sizeof(LinearVelocity));
            using TestMemory aAgentsMem = TestMemory.Alloc((long)countA * sizeof(NavAgent));
            using TestMemory aDesiredMem = TestMemory.Alloc((long)countA * sizeof(NavDesiredVelocity));
            LocalTransform* aTransforms = aTransformsMem.As<LocalTransform>();
            LinearVelocity* aVelocities = aVelocitiesMem.As<LinearVelocity>();
            NavAgent* aAgents = aAgentsMem.As<NavAgent>();
            NavDesiredVelocity* aDesired = aDesiredMem.As<NavDesiredVelocity>();
            SetRow(aTransforms, aVelocities, aAgents, aDesired, 0,
                new float3(-4f, 1f, -2f), new float3(0.5f, -1f, 2f), new float3(-0.25f, 0.75f, -1.5f),
                0.5f, 4f, NavAgentMode.Ground, 3f);
            SetRow(aTransforms, aVelocities, aAgents, aDesired, 1,
                new float3(2f, -5f, 3f), new float3(-1f, 2f, 0.25f), new float3(1.5f, -0.5f, 0.75f),
                4f, 2f, NavAgentMode.Flying, 5f);
            SetRow(aTransforms, aVelocities, aAgents, aDesired, 2,
                new float3(0f, 4f, 1f), new float3(2f, -2f, 1f), new float3(0.5f, 1.5f, -2f),
                1.25f, 3f, NavAgentMode.Ground, 2.5f);

            using TestMemory bTransformsMem = TestMemory.Alloc((long)countB * sizeof(LocalTransform));
            using TestMemory bVelocitiesMem = TestMemory.Alloc((long)countB * sizeof(LinearVelocity));
            using TestMemory bAgentsMem = TestMemory.Alloc((long)countB * sizeof(NavAgent));
            using TestMemory bDesiredMem = TestMemory.Alloc((long)countB * sizeof(NavDesiredVelocity));
            LocalTransform* bTransforms = bTransformsMem.As<LocalTransform>();
            LinearVelocity* bVelocities = bVelocitiesMem.As<LinearVelocity>();
            NavAgent* bAgents = bAgentsMem.As<NavAgent>();
            NavDesiredVelocity* bDesired = bDesiredMem.As<NavDesiredVelocity>();
            SetRow(bTransforms, bVelocities, bAgents, bDesired, 0,
                new float3(-1f, 0f, 0f), new float3(0.25f, 0.5f, -0.75f), new float3(1f, -1f, 2f),
                0.25f, 1.5f, NavAgentMode.Flying, 1.25f);
            SetRow(bTransforms, bVelocities, bAgents, bDesired, 1,
                new float3(1f, 1f, 1f), new float3(-2f, 1.5f, -0.5f), new float3(-1.5f, 2f, 0.25f),
                1f, 2.5f, NavAgentMode.Ground, 4f);
            SetRow(bTransforms, bVelocities, bAgents, bDesired, 2,
                new float3(-3f, -2f, -1f), new float3(0.75f, -0.25f, 1.25f), new float3(0.25f, -2f, 1.5f),
                2f, 3.5f, NavAgentMode.Flying, 2f);
            SetRow(bTransforms, bVelocities, bAgents, bDesired, 3,
                new float3(0.5f, 0.25f, 0.75f), new float3(1.5f, 0.5f, -1f), new float3(-0.5f, 1f, 0.5f),
                0.75f, 4.5f, NavAgentMode.Ground, 3.75f);

            using TestMemory positionsMem = TestMemory.Alloc((long)capacity * sizeof(float3));
            using TestMemory outVelocitiesMem = TestMemory.Alloc((long)capacity * sizeof(float3));
            using TestMemory preferredMem = TestMemory.Alloc((long)capacity * sizeof(float3));
            using TestMemory radiiMem = TestMemory.Alloc((long)capacity * sizeof(float));
            using TestMemory maxSpeedsMem = TestMemory.Alloc((long)capacity * sizeof(float));
            using TestMemory neighborDistsMem = TestMemory.Alloc((long)capacity * sizeof(float));
            using TestMemory modesMem = TestMemory.Alloc((long)capacity * sizeof(byte));
            float3* positions = positionsMem.As<float3>();
            float3* outVelocities = outVelocitiesMem.As<float3>();
            float3* preferred = preferredMem.As<float3>();
            float* radii = radiiMem.As<float>();
            float* maxSpeeds = maxSpeedsMem.As<float>();
            float* neighborDists = neighborDistsMem.As<float>();
            byte* modes = modesMem.As<byte>();
            FillGatherSentinels(positions, outVelocities, preferred, radii, maxSpeeds, neighborDists, modes, capacity);

            float maxRadius = 0f;
            float3 min = new float3(float.MaxValue);
            float3 max = new float3(float.MinValue);
            int cursor = 0;
            NavAgentSnapshot.GatherChunk(
                aTransforms, aVelocities, aAgents, aDesired, countA,
                positions + cursor, outVelocities + cursor, preferred + cursor,
                radii + cursor, maxSpeeds + cursor, neighborDists + cursor, modes + cursor,
                ref maxRadius, ref min, ref max);
            cursor += countA;
            NavAgentSnapshot.GatherChunk(
                bTransforms, bVelocities, bAgents, bDesired, countB,
                positions + cursor, outVelocities + cursor, preferred + cursor,
                radii + cursor, maxSpeeds + cursor, neighborDists + cursor, modes + cursor,
                ref maxRadius, ref min, ref max);
            cursor += countB;

            Assert.That(cursor, Is.EqualTo(count));
            for (int row = 0; row < countA; row++)
                AssertGatheredRow(positions, outVelocities, preferred, radii, maxSpeeds, neighborDists,
                    modes, row, aTransforms, aVelocities, aAgents, aDesired, row);
            for (int row = 0; row < countB; row++)
                AssertGatheredRow(positions, outVelocities, preferred, radii, maxSpeeds, neighborDists,
                    modes, countA + row, bTransforms, bVelocities, bAgents, bDesired, row);

            // 极值全部由 chunk A 产生；chunk B 值域更小，验证跨 chunk 累加器未被重置。
            AssertFloatBits(maxRadius, 4f, "maxRadius");
            AssertFloat3Bits(min, new float3(-4f, -5f, -2f), "min");
            AssertFloat3Bits(max, new float3(2f, 4f, 3f), "max");
            AssertGatherSentinels(positions, outVelocities, preferred, radii, maxSpeeds, neighborDists,
                modes, capacity, 0, count);
        }

        [Test]
        public void GatherChunk_EmptyCount_WritesNothingAndPreservesAccumulators()
        {
            const int capacity = 4;
            const int offset = 2;

            using TestMemory transformsMem = TestMemory.Alloc(sizeof(LocalTransform));
            using TestMemory velocitiesMem = TestMemory.Alloc(sizeof(LinearVelocity));
            using TestMemory agentsMem = TestMemory.Alloc(sizeof(NavAgent));
            using TestMemory desiredMem = TestMemory.Alloc(sizeof(NavDesiredVelocity));
            LocalTransform* transforms = transformsMem.As<LocalTransform>();
            LinearVelocity* velocities = velocitiesMem.As<LinearVelocity>();
            NavAgent* agents = agentsMem.As<NavAgent>();
            NavDesiredVelocity* desired = desiredMem.As<NavDesiredVelocity>();
            SetRow(transforms, velocities, agents, desired, 0,
                new float3(1f, 2f, 3f), new float3(4f, 5f, 6f), new float3(7f, 8f, 9f),
                1f, 2f, NavAgentMode.Ground, 3f);

            using TestMemory positionsMem = TestMemory.Alloc((long)capacity * sizeof(float3));
            using TestMemory outVelocitiesMem = TestMemory.Alloc((long)capacity * sizeof(float3));
            using TestMemory preferredMem = TestMemory.Alloc((long)capacity * sizeof(float3));
            using TestMemory radiiMem = TestMemory.Alloc((long)capacity * sizeof(float));
            using TestMemory maxSpeedsMem = TestMemory.Alloc((long)capacity * sizeof(float));
            using TestMemory neighborDistsMem = TestMemory.Alloc((long)capacity * sizeof(float));
            using TestMemory modesMem = TestMemory.Alloc((long)capacity * sizeof(byte));
            float3* positions = positionsMem.As<float3>();
            float3* outVelocities = outVelocitiesMem.As<float3>();
            float3* preferred = preferredMem.As<float3>();
            float* radii = radiiMem.As<float>();
            float* maxSpeeds = maxSpeedsMem.As<float>();
            float* neighborDists = neighborDistsMem.As<float>();
            byte* modes = modesMem.As<byte>();
            FillGatherSentinels(positions, outVelocities, preferred, radii, maxSpeeds, neighborDists, modes, capacity);

            float maxRadius = 7.5f;
            float3 min = new float3(-3f, 4f, 5f);
            float3 max = new float3(6f, 7f, 8f);
            NavAgentSnapshot.GatherChunk(
                transforms, velocities, agents, desired, 0,
                positions + offset, outVelocities + offset, preferred + offset,
                radii + offset, maxSpeeds + offset, neighborDists + offset, modes + offset,
                ref maxRadius, ref min, ref max);

            AssertFloatBits(maxRadius, 7.5f, "maxRadius unchanged");
            AssertFloat3Bits(min, new float3(-3f, 4f, 5f), "min unchanged");
            AssertFloat3Bits(max, new float3(6f, 7f, 8f), "max unchanged");
            AssertGatherSentinels(positions, outVelocities, preferred, radii, maxSpeeds, neighborDists,
                modes, capacity, offset, 0);
        }

        [Test]
        public void GatherChunk_AggregatesInRowOrder_MatchesReferenceForNaNAndSignedZero()
        {
            const int count = 4;
            const int offset = 1;
            const int tailPadding = 2;
            int capacity = offset + count + tailPadding;

            using TestMemory transformsMem = TestMemory.Alloc((long)count * sizeof(LocalTransform));
            using TestMemory velocitiesMem = TestMemory.Alloc((long)count * sizeof(LinearVelocity));
            using TestMemory agentsMem = TestMemory.Alloc((long)count * sizeof(NavAgent));
            using TestMemory desiredMem = TestMemory.Alloc((long)count * sizeof(NavDesiredVelocity));
            LocalTransform* transforms = transformsMem.As<LocalTransform>();
            LinearVelocity* velocities = velocitiesMem.As<LinearVelocity>();
            NavAgent* agents = agentsMem.As<NavAgent>();
            NavDesiredVelocity* desired = desiredMem.As<NavDesiredVelocity>();
            float nan = float.NaN;
            SetRow(transforms, velocities, agents, desired, 0,
                new float3(0f, -0f, 5f), float3.zero, float3.zero, 0f, 1f, NavAgentMode.Ground, 1f);
            SetRow(transforms, velocities, agents, desired, 1,
                new float3(nan, 2f, -0f), float3.zero, float3.zero, 1.5f, 2f, NavAgentMode.Flying, 2f);
            SetRow(transforms, velocities, agents, desired, 2,
                new float3(-0f, nan, 0f), float3.zero, float3.zero, -0f, 3f, NavAgentMode.Ground, 3f);
            SetRow(transforms, velocities, agents, desired, 3,
                new float3(1f, -2f, 3f), float3.zero, float3.zero, 2f, 4f, NavAgentMode.Flying, 4f);

            using TestMemory positionsMem = TestMemory.Alloc((long)capacity * sizeof(float3));
            using TestMemory outVelocitiesMem = TestMemory.Alloc((long)capacity * sizeof(float3));
            using TestMemory preferredMem = TestMemory.Alloc((long)capacity * sizeof(float3));
            using TestMemory radiiMem = TestMemory.Alloc((long)capacity * sizeof(float));
            using TestMemory maxSpeedsMem = TestMemory.Alloc((long)capacity * sizeof(float));
            using TestMemory neighborDistsMem = TestMemory.Alloc((long)capacity * sizeof(float));
            using TestMemory modesMem = TestMemory.Alloc((long)capacity * sizeof(byte));
            float3* positions = positionsMem.As<float3>();
            float3* outVelocities = outVelocitiesMem.As<float3>();
            float3* preferred = preferredMem.As<float3>();
            float* radii = radiiMem.As<float>();
            float* maxSpeeds = maxSpeedsMem.As<float>();
            float* neighborDists = neighborDistsMem.As<float>();
            byte* modes = modesMem.As<byte>();
            FillGatherSentinels(positions, outVelocities, preferred, radii, maxSpeeds, neighborDists, modes, capacity);

            float maxRadius = 0f;
            float3 min = new float3(float.MaxValue);
            float3 max = new float3(float.MinValue);
            NavAgentSnapshot.GatherChunk(
                transforms, velocities, agents, desired, count,
                positions + offset, outVelocities + offset, preferred + offset,
                radii + offset, maxSpeeds + offset, neighborDists + offset, modes + offset,
                ref maxRadius, ref min, ref max);

            float expectedMaxRadius = 0f;
            float3 expectedMin = new float3(float.MaxValue);
            float3 expectedMax = new float3(float.MinValue);
            for (int row = 0; row < count; row++)
            {
                NavAgent agent = agents[row];
                float3 position = transforms[row].Position;
                AssertGatheredRow(positions, outVelocities, preferred, radii, maxSpeeds, neighborDists,
                    modes, offset + row, transforms, velocities, agents, desired, row);
                expectedMaxRadius = math.max(expectedMaxRadius, agent.Radius);
                expectedMin = math.min(expectedMin, position);
                expectedMax = math.max(expectedMax, position);
            }
            AssertFloatBits(maxRadius, expectedMaxRadius, "maxRadius ordering");
            AssertFloat3Bits(min, expectedMin, "min ordering");
            AssertFloat3Bits(max, expectedMax, "max ordering");
            AssertGatherSentinels(positions, outVelocities, preferred, radii, maxSpeeds, neighborDists,
                modes, capacity, offset, count);
        }

        [TestCase(0, 3)]
        [TestCase(1, 0)]
        [TestCase(2, 5)]
        [TestCase(63, 1)]
        [TestCase(64, 0)]
        [TestCase(65, 4)]
        [TestCase(128, 2)]
        public void WriteBackChunk_MatchesValues_WithOffsetAndSentinels(int count, int offset)
        {
            const int tailPadding = 2;
            int inputCapacity = Math.Max(count, 1);
            int capacity = offset + count + tailPadding;
            using TestMemory newVelocitiesMem = TestMemory.Alloc((long)inputCapacity * sizeof(float3));
            using TestMemory velocitiesMem = TestMemory.Alloc((long)capacity * sizeof(LinearVelocity));
            float3* newVelocities = newVelocitiesMem.As<float3>();
            LinearVelocity* velocities = velocitiesMem.As<LinearVelocity>();

            for (int i = 0; i < inputCapacity; i++)
                newVelocities[i] = new float3(i * 0.5f - 1f, -i * 0.25f + 2f, i * 0.125f);
            LinearVelocity sentinel = new LinearVelocity(new float3(999.5f, -999.25f, 123.75f));
            for (int i = 0; i < capacity; i++) velocities[i] = sentinel;

            NavAgentSnapshot.WriteBackChunk(newVelocities, velocities + offset, count);

            for (int row = 0; row < count; row++)
            {
                float3 expected = new float3(row * 0.5f - 1f, -row * 0.25f + 2f, row * 0.125f);
                AssertFloat3Bits(velocities[offset + row].Value, expected, "velocities[" + (offset + row) + "]");
                AssertFloat3Bits(newVelocities[row], expected, "newVelocities[" + row + "] unchanged");
            }
            for (int i = 0; i < capacity; i++)
            {
                if (i >= offset && i < offset + count) continue;
                AssertFloat3Bits(velocities[i].Value, sentinel.Value, "velocities[" + i + "] sentinel");
            }
        }

        [Test]
        public void WriteBackChunk_MultipleChunksHandoff_MatchesRowReference()
        {
            const int countA = 3;
            const int countB = 5;
            const int count = countA + countB;
            const int capacity = count + 2;
            using TestMemory newVelocitiesMem = TestMemory.Alloc((long)count * sizeof(float3));
            using TestMemory velocitiesMem = TestMemory.Alloc((long)capacity * sizeof(LinearVelocity));
            float3* newVelocities = newVelocitiesMem.As<float3>();
            LinearVelocity* velocities = velocitiesMem.As<LinearVelocity>();

            for (int i = 0; i < count; i++)
                newVelocities[i] = new float3(i * 0.5f - 1f, -i * 0.25f + 2f, i * 0.125f);
            LinearVelocity sentinel = new LinearVelocity(new float3(999.5f, -999.25f, 123.75f));
            for (int i = 0; i < capacity; i++) velocities[i] = sentinel;

            int cursor = 0;
            NavAgentSnapshot.WriteBackChunk(newVelocities + cursor, velocities + cursor, countA);
            cursor += countA;
            NavAgentSnapshot.WriteBackChunk(newVelocities + cursor, velocities + cursor, countB);
            cursor += countB;

            Assert.That(cursor, Is.EqualTo(count));
            for (int row = 0; row < count; row++)
            {
                float3 expected = new float3(row * 0.5f - 1f, -row * 0.25f + 2f, row * 0.125f);
                AssertFloat3Bits(velocities[row].Value, expected, "velocities[" + row + "]");
            }
            for (int i = count; i < capacity; i++)
                AssertFloat3Bits(velocities[i].Value, sentinel.Value, "velocities[" + i + "] sentinel");
        }

        [Test]
        public void LinearVelocityLayout_SingleLeadingValueField()
        {
            Assert.That(sizeof(LinearVelocity), Is.EqualTo(sizeof(float3)));
            Assert.That(Marshal.OffsetOf(typeof(LinearVelocity), nameof(LinearVelocity.Value)).ToInt32(),
                Is.EqualTo(0));
        }
    }
}
