using NUnit.Framework;
using Unity.Mathematics;

namespace Ember.Navigation.Tests
{
    /// <summary>
    /// 平滑抵达与期望速度平滑的纯数学回归：迟滞、终点半径、dt 一致性、上限、退化输入与默认关闭兼容。
    /// </summary>
    [TestFixture]
    public unsafe class NavSmoothMotionMathTests
    {
        private const float Tol = 1e-4f;

        private static NavArrivalConfig Arrival()
        {
            return new NavArrivalConfig
            {
                Enabled = true,
                StopRadius = 0.35f,
                ResumeRadius = 0.7f,
                SlowdownRadius = 2f,
                TeleportDistance = 1.5f,
            };
        }

        private static NavVelocityConfig Smoothing()
        {
            return new NavVelocityConfig { Enabled = true, SmoothingTime = 0.1f };
        }

        private static bool StepFinal(float3[] waypoints, float3 position, float speed,
            float arriveRadius, float finalArriveRadius, float lookAhead,
            ref int currentIndex, out float3 desired)
        {
            fixed (float3* pointer = waypoints)
            {
                return NavPathFollower.Step(pointer, waypoints.Length, position, speed,
                    arriveRadius, finalArriveRadius, lookAhead, ref currentIndex, out desired);
            }
        }

        [Test]
        public void Arrival_DecelerationBand_AndStopResumeHysteresis()
        {
            NavArrivalConfig config = Arrival();
            NavArrivalState state = default;

            Assert.That(NavArrivalMath.EvaluateSpeedScale(2f, ref state, in config),
                Is.EqualTo(1f).Within(Tol));
            Assert.That(state.Stopped, Is.False);

            float mid = NavArrivalMath.EvaluateSpeedScale(1f, ref state, in config);
            Assert.That(mid, Is.EqualTo(1f / 2f).Within(Tol), "精确曲线：distance / SlowdownRadius");
            Assert.That(mid, Is.GreaterThan(0f).And.LessThan(1f));

            float nearStop = NavArrivalMath.EvaluateSpeedScale(0.351f, ref state, in config);
            Assert.That(nearStop, Is.EqualTo(0.351f / 2f).Within(Tol));
            Assert.That(nearStop, Is.GreaterThan(0.15f), "到达前保持非零速度，避免无限趋近停止半径");

            Assert.That(NavArrivalMath.EvaluateSpeedScale(0.35f, ref state, in config),
                Is.EqualTo(0f).Within(Tol));
            Assert.That(state.Stopped, Is.True, "进入 StopRadius 应停止");

            Assert.That(NavArrivalMath.EvaluateSpeedScale(0.5f, ref state, in config),
                Is.EqualTo(0f).Within(Tol));
            Assert.That(state.Stopped, Is.True, "停止后 ResumeRadius 内不得恢复（无蠕行）");

            Assert.That(NavArrivalMath.EvaluateSpeedScale(0.7f, ref state, in config),
                Is.EqualTo(0f).Within(Tol));
            Assert.That(state.Stopped, Is.True, "边界等于 ResumeRadius 仍不恢复");

            Assert.That(NavArrivalMath.EvaluateSpeedScale(0.71f, ref state, in config),
                Is.EqualTo(0.71f / 2f).Within(Tol));
            Assert.That(state.Stopped, Is.False, "超过 ResumeRadius 才恢复");

            Assert.That(NavArrivalMath.EvaluateSpeedScale(0.36f, ref state, in config),
                Is.GreaterThan(0f));
            Assert.That(state.Stopped, Is.False);

            Assert.That(NavArrivalMath.EvaluateSpeedScale(0.34f, ref state, in config),
                Is.EqualTo(0f).Within(Tol));
            Assert.That(state.Stopped, Is.True);

            Assert.That(NavArrivalMath.EvaluateSpeedScale(float.NaN, ref state, in config),
                Is.EqualTo(0f).Within(Tol));
            Assert.That(state.Stopped, Is.True);
        }

        [Test]
        public void Arrival_Disabled_ReturnsOneWithoutMutatingState()
        {
            var config = new NavArrivalConfig { Enabled = false };
            var state = new NavArrivalState { Stopped = true, HasTarget = true, TargetHash = 7 };

            Assert.That(NavArrivalMath.EvaluateSpeedScale(0f, ref state, in config),
                Is.EqualTo(1f).Within(Tol));
            Assert.That(state.Stopped, Is.True);
            Assert.That(state.HasTarget, Is.True);
            Assert.That(state.TargetHash, Is.EqualTo(7));
            Assert.That(NavConfig.Default.Arrival.Enabled, Is.False);
            Assert.That(NavConfig.Default.VelocitySmoothing.Enabled, Is.False);
        }

        [Test]
        public void Arrival_FinalWaypointUsesStopRadius_IntermediateBehaviorUnchanged()
        {
            var waypoints = new[] { new float3(0f, 0f, 0f), new float3(4f, 0f, 0f) };
            int index = 1;

            bool active = StepFinal(waypoints, new float3(3.6f, 0f, 0f), 2f,
                0.5f, 0.1f, 0.5f, ref index, out float3 desired);
            Assert.That(active, Is.True, "距终点 0.4 > StopRadius 0.1 仍在途");
            Assert.That(desired.x, Is.GreaterThan(1.9f));

            index = 1;
            bool finished = StepFinal(waypoints, new float3(3.6f, 0f, 0f), 2f,
                0.5f, 0.5f, 0.5f, ref index, out float3 zero);
            Assert.That(finished, Is.False, "旧半径下到达终点返回 false");
            Assert.That(math.length(zero), Is.EqualTo(0f).Within(Tol));

            var corner = new[]
            {
                new float3(0f, 0f, 0f), new float3(10f, 0f, 0f), new float3(10f, 10f, 0f),
            };
            index = 1;
            bool onPath = StepFinal(corner, new float3(10f, 0.4f, 0f), 2f,
                0.5f, 0.1f, 0.5f, ref index, out float3 towardFinal);
            Assert.That(onPath, Is.True);
            Assert.That(index, Is.EqualTo(2), "中间航点仍按 arriveRadius 推进");
            Assert.That(towardFinal.y, Is.GreaterThan(1.9f), "推进后朝最后一个航点");
            Assert.That(math.abs(towardFinal.x), Is.LessThan(Tol));
        }

        [Test]
        public void Arrival_OldOverload_MatchesNewOverloadWithSameRadius()
        {
            var waypoints = new[]
            {
                new float3(0f, 0f, 0f), new float3(0f, 10f, 0f), new float3(10f, 10f, 0f),
            };
            int oldIndex = 1;
            int newIndex = 1;
            fixed (float3* pointer = waypoints)
            {
                bool oldActive = NavPathFollower.Step(pointer, waypoints.Length,
                    new float3(0f, 5f, 0f), 3f, 0.5f, 2f, ref oldIndex, out float3 oldDesired);
                bool newActive = NavPathFollower.Step(pointer, waypoints.Length,
                    new float3(0f, 5f, 0f), 3f, 0.5f, 0.5f, 2f, ref newIndex, out float3 newDesired);
                Assert.That(newActive, Is.EqualTo(oldActive));
                Assert.That(newIndex, Is.EqualTo(oldIndex));
                Assert.That(math.length(newDesired - oldDesired), Is.LessThan(1e-6f));
            }
        }

        [Test]
        public void Arrival_RadiiSanitize_AndTeleportThreshold()
        {
            var inverted = new NavArrivalConfig
            {
                Enabled = true, StopRadius = 0.6f, ResumeRadius = 0.2f, SlowdownRadius = 0.1f,
            };
            NavArrivalMath.SanitizeRadii(in inverted, out float stop, out float resume, out float slow);
            Assert.That(stop, Is.EqualTo(0.6f).Within(Tol));
            Assert.That(resume, Is.EqualTo(0.6f).Within(Tol));
            Assert.That(slow, Is.EqualTo(0.6f).Within(Tol));

            var invalid = new NavArrivalConfig
            {
                Enabled = true, StopRadius = float.NaN, ResumeRadius = -1f,
                SlowdownRadius = float.PositiveInfinity,
            };
            NavArrivalMath.SanitizeRadii(in invalid, out stop, out resume, out slow);
            Assert.That(math.isfinite(stop) && math.isfinite(resume) && math.isfinite(slow), Is.True);
            Assert.That(stop, Is.GreaterThanOrEqualTo(0f));
            Assert.That(resume, Is.GreaterThanOrEqualTo(stop));
            Assert.That(slow, Is.GreaterThanOrEqualTo(resume));

            Assert.That(NavArrivalMath.TeleportThreshold(1.5f, 1f, 1f / 60f),
                Is.EqualTo(1.5f).Within(Tol));
            float fast = NavArrivalMath.TeleportThreshold(1.5f, 100f, 0.1f);
            Assert.That(fast, Is.GreaterThan(40f));
            Assert.That(NavArrivalMath.TeleportThreshold(0f, float.NaN, float.NaN),
                Is.EqualTo(2f).Within(Tol));
        }

        [Test]
        public void Arrival_ResetAndTargetHash_DetectRetarget()
        {
            int hash = NavArrivalMath.TargetHash(new float3(1f, 2f, 3f), 4);
            Assert.That(NavArrivalMath.TargetHash(new float3(1f, 2f, 3f), 4), Is.EqualTo(hash));
            Assert.That(NavArrivalMath.TargetHash(new float3(1f, 2f, 4f), 4), Is.Not.EqualTo(hash));
            Assert.That(NavArrivalMath.TargetHash(new float3(1f, 2f, 3f), 5), Is.Not.EqualTo(hash));

            var state = new NavArrivalState
            {
                HasTarget = true,
                Stopped = true,
                TargetHash = hash,
                LastPosition = new float3(1f, 1f, 1f),
            };
            NavArrivalMath.Reset(ref state);
            Assert.That(state.HasTarget, Is.False);
            Assert.That(state.Stopped, Is.False);
            Assert.That(state.TargetHash, Is.EqualTo(0));
            Assert.That(math.length(state.LastPosition), Is.EqualTo(0f).Within(Tol));

            state.HasTarget = true;
            state.Stopped = true;
            var path = new NavPathState
            {
                WaypointCount = 3,
                CurrentIndex = 1,
                Generation = 9,
                Arrival = state,
            };
            NavArrivalMath.Reset(ref path);
            Assert.That(path.Arrival.HasTarget, Is.False);
            Assert.That(path.Arrival.Stopped, Is.False);
            Assert.That(path.WaypointCount, Is.EqualTo(3));
            Assert.That(path.CurrentIndex, Is.EqualTo(1));
            Assert.That(path.Generation, Is.EqualTo(9));
        }

        [Test]
        public void Velocity_MultiDt_ConvergesAlongSameExponentialCurve()
        {
            NavVelocityConfig config = Smoothing();
            const float target = 10f;
            const float maxSpeed = 3f;
            var fast = new NavVelocityState { Value = float3.zero, Initialized = true };
            var slow = new NavVelocityState { Value = float3.zero, Initialized = true };

            for (int i = 0; i < 12; i++)
            {
                float3 v = NavVelocityMath.Smooth(new float3(target, 0f, 0f), 1f / 60f,
                    in config, maxSpeed, ref fast);
                Assert.That(math.length(v), Is.LessThanOrEqualTo(maxSpeed + Tol));
            }
            for (int i = 0; i < 6; i++)
                NavVelocityMath.Smooth(new float3(target, 0f, 0f), 1f / 30f,
                    in config, maxSpeed, ref slow);

            float expected = maxSpeed * (1f - math.exp(-0.2f / config.SmoothingTime));
            Assert.That(fast.Value.x, Is.EqualTo(expected).Within(2e-3f));
            Assert.That(slow.Value.x, Is.EqualTo(expected).Within(2e-3f));
            Assert.That(math.abs(fast.Value.x - slow.Value.x), Is.LessThan(2e-3f),
                "不同 dt 经总时长 0.2s 应汇聚到同一速度");
            Assert.That(fast.Value.x, Is.GreaterThan(0f).And.LessThan(maxSpeed));
        }

        [Test]
        public void Velocity_ZeroTargetSnaps_NoCreep_AndDtZeroKeepsHistory()
        {
            NavVelocityConfig config = Smoothing();
            var state = new NavVelocityState { Value = new float3(2f, 0f, 0f), Initialized = true };

            float3 kept = NavVelocityMath.Smooth(new float3(3f, 0f, 0f), 0f, in config, 3f, ref state);
            Assert.That(kept.x, Is.EqualTo(2f).Within(Tol), "dt=0 保持历史");

            float3 zero = NavVelocityMath.Smooth(float3.zero, 1e-6f, in config, 3f, ref state);
            Assert.That(math.length(zero), Is.EqualTo(0f).Within(Tol), "零目标立即清零，无停止蠕行");
            Assert.That(math.length(state.Value), Is.EqualTo(0f).Within(Tol));
        }

        [Test]
        public void Velocity_Disabled_PassesThroughWithCap()
        {
            var config = new NavVelocityConfig { Enabled = false, SmoothingTime = 0.1f };
            var state = new NavVelocityState { Value = new float3(0f, 100f, 0f), Initialized = true };
            float3 result = NavVelocityMath.Smooth(new float3(10f, 0f, 0f), 1f / 60f,
                in config, 4f, ref state);
            Assert.That(result.x, Is.EqualTo(4f).Within(Tol));
            Assert.That(math.abs(result.y), Is.LessThan(Tol));
            Assert.That(NavVelocityMath.ComputeAlpha(float.NaN, 0.1f), Is.EqualTo(0f));
            Assert.That(NavVelocityMath.ComputeAlpha(0.1f, float.NaN), Is.EqualTo(1f));
            Assert.That(NavVelocityMath.ComputeAlpha(0.1f, 0.1f),
                Is.EqualTo(1f - math.exp(-1f)).Within(Tol));
        }

        [Test]
        public void Velocity_InvalidInputs_AreFiniteAndBounded()
        {
            NavVelocityConfig config = Smoothing();
            var state = new NavVelocityState { Value = new float3(1f, 0f, 0f), Initialized = true };

            float3 nanTarget = NavVelocityMath.Smooth(new float3(float.NaN, float.PositiveInfinity, 0f),
                1f / 60f, in config, 3f, ref state);
            Assert.That(math.all(math.isfinite(nanTarget)), Is.True);
            Assert.That(math.length(nanTarget), Is.EqualTo(0f).Within(Tol));

            state = new NavVelocityState { Value = new float3(1.5f, 0f, 0f), Initialized = true };
            float3 zeroCap = NavVelocityMath.Smooth(new float3(2f, 0f, 0f), 1f / 60f,
                in config, 0f, ref state);
            Assert.That(math.length(zeroCap), Is.EqualTo(0f).Within(Tol));

            state = new NavVelocityState { Value = new float3(1.5f, 0f, 0f), Initialized = true };
            var passthrough = new NavVelocityConfig { Enabled = true, SmoothingTime = 0f };
            float3 instant = NavVelocityMath.Smooth(new float3(10f, 0f, 0f), 1f / 60f,
                in passthrough, 3f, ref state);
            Assert.That(instant.x, Is.EqualTo(3f).Within(Tol));

            var first = new NavVelocityState();
            float3 init = NavVelocityMath.Smooth(new float3(10f, 0f, 0f), 0f, in config, 3f, ref first);
            Assert.That(first.Initialized, Is.True);
            Assert.That(math.length(init), Is.EqualTo(3f).Within(Tol));

            var desired = new NavDesiredVelocity(new float3(1f, 0f, 0f));
            desired.VelocityState = new NavVelocityState { Value = new float3(1f, 0f, 0f), Initialized = true };
            NavVelocityMath.Reset(ref desired);
            Assert.That(desired.VelocityState.Initialized, Is.False);
            Assert.That(desired.Value.x, Is.EqualTo(1f).Within(Tol));
        }
    }
}
