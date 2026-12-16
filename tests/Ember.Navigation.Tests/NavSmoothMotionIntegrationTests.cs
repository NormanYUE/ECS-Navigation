#if UNITY_5_3_OR_NEWER
using Ember;
using Ember.Collision;
using Ember.Core;
using Ember.Navigation;
using NUnit.Framework;
using Unity.Mathematics;

namespace Ember.Navigation.Tests
{
    /// <summary>
    /// 标准 ECS 管线多 tick 回归：NavSteeringSystem → NavAgentSystem → MotionSystemGroup，
    /// 覆盖平滑抵达停止/迟滞、速度平滑重定向与传送历史重置。
    /// </summary>
    [Parallelizable(ParallelScope.None)]
    [TestFixture]
    public class NavSmoothMotionIntegrationTests
    {
        private const float Dt = 1f / 60f;
        private const float Radius = 0.2f;
        private const float MaxSpeed = 1f;

        private static NavConfig BaseConfig()
        {
            NavConfig config = NavConfig.Default;
            config.Dimension = CollisionDimension.XY;
            config.TimeHorizon = 0.15f;
            config.MaxNeighbors = 8;
            config.NeighborCellSize = 0.5f;
            config.LookAheadDistance = 1f;
            return config;
        }

        private static ECSManager CreateManager(NavConfig config, out int ticker)
        {
            var manager = new ECSManager();
            ticker = manager.CreateTicker();
            var t = manager.GetTicker(ticker);
            t.Register<NavSteeringSystem>();
            t.Register<NavAgentSystem>();
            t.Register<MotionSystemGroup>();
            manager.Start();
            manager.World.EnsureNavWorld();
            Entity owner = manager.World.GetOrCreateSingleton<NavConfig>();
            manager.World.SetComponent(owner, config);
            return manager;
        }

        private static Entity Spawn(World world, float3 position, float3[] waypoints)
        {
            var mask = new ComponentMask()
                .With<LocalTransform>()
                .With<LinearVelocity>()
                .With<NavAgent>()
                .With<NavDesiredVelocity>()
                .With<NavPathState>();
            Entity entity = world.CreateEntity(mask);
            BufferHandle buffer = FillPath(world, waypoints);
            world.SetComponent(entity, new LocalTransform(position, quaternion.identity, Radius * 2f));
            world.SetComponent(entity, new LinearVelocity(float3.zero));
            world.SetComponent(entity, new NavAgent(Radius, MaxSpeed, NavAgentMode.Ground, 1f, 0));
            world.SetComponent(entity, new NavDesiredVelocity { Value = float3.zero });
            world.SetComponent(entity, new NavPathState
            {
                Waypoints = buffer,
                WaypointCount = waypoints.Length,
                CurrentIndex = 0,
                Generation = 1,
            });
            return entity;
        }

        private static BufferHandle FillPath(World world, float3[] waypoints)
        {
            BufferHandle buffer = world.CreateSizedBuffer<float3>(waypoints.Length);
            for (int i = 0; i < waypoints.Length; i++)
                world.SetBufferElement(buffer, i, waypoints[i]);
            return buffer;
        }

        private static void SetPath(World world, Entity entity, float3[] waypoints)
        {
            BufferHandle buffer = FillPath(world, waypoints);
            NavPathState path = world.GetComponent<NavPathState>(entity);
            path.Waypoints = buffer;
            path.WaypointCount = waypoints.Length;
            path.CurrentIndex = 0;
            path.Generation++;
            world.SetComponent(entity, path);
        }

        private static Entity SpawnExternal(World world, float3 position, float3 desired)
        {
            var mask = new ComponentMask()
                .With<LocalTransform>()
                .With<LinearVelocity>()
                .With<NavAgent>()
                .With<NavDesiredVelocity>();
            Entity entity = world.CreateEntity(mask);
            world.SetComponent(entity, new LocalTransform(position, quaternion.identity, Radius * 2f));
            world.SetComponent(entity, new LinearVelocity(float3.zero));
            world.SetComponent(entity, new NavAgent(Radius, MaxSpeed, NavAgentMode.Ground, 1f, 0));
            world.SetComponent(entity, new NavDesiredVelocity { Value = desired });
            return entity;
        }

        private static float3 PositionOf(World world, Entity entity) =>
            world.GetComponent<LocalTransform>(entity).Position;

        private static float3 VelocityOf(World world, Entity entity) =>
            world.GetComponent<LinearVelocity>(entity).Value;

        private static void SetPosition(World world, Entity entity, float3 position)
        {
            LocalTransform transform = world.GetComponent<LocalTransform>(entity);
            world.SetComponent(entity, new LocalTransform(position, transform.Rotation, transform.Scale));
        }

        private static void SetVelocity(World world, Entity entity, float3 velocity) =>
            world.SetComponent(entity, new LinearVelocity(velocity));

        private static void SetConfig(World world, NavConfig config)
        {
            Entity owner = world.GetOrCreateSingleton<NavConfig>();
            world.SetComponent(owner, config);
        }

        [Test]
        public void ArrivalSmoothing_MultiTick_StopsInBand_RespectsHysteresis_ThenResumes()
        {
            ECSManager previous = ECSManager.Active;
            NavConfig config = BaseConfig();
            config.Arrival = NavArrivalConfig.Default;
            config.Arrival.Enabled = true;
            using ECSManager manager = CreateManager(config, out int ticker);
            ECSManager.Active = previous;
            World world = manager.World;
            float3 target = new float3(4f, 0f, 0f);
            Entity entity = Spawn(world, float3.zero, new[] { target });

            for (int i = 0; i < 900; i++) manager.Tick(ticker, Dt);

            float distance = math.distance(PositionOf(world, entity), target);
            Assert.That(distance, Is.LessThanOrEqualTo(config.Arrival.StopRadius + 0.06f),
                "应在 StopRadius 带内停住，而不是冲过终点；实际距离 " + distance);
            Assert.That(math.length(VelocityOf(world, entity)), Is.LessThan(2e-3f),
                "停止后速度应归零");
            Assert.That(world.GetComponent<NavPathState>(entity).Arrival.Stopped, Is.True,
                "应在 900 tick 内真正进入并锁住 Stopped，而非停在 StopRadius 外侧");

            SetPosition(world, entity, target + new float3(0.5f, 0f, 0f));
            manager.Tick(ticker, Dt);
            Assert.That(math.length(VelocityOf(world, entity)), Is.LessThan(2e-3f),
                "Stop/Resume 之间保持停止，不蠕行");
            Assert.That(math.distance(PositionOf(world, entity), target + new float3(0.5f, 0f, 0f)),
                Is.LessThan(2e-3f), "迟滞带内不得移动");
            Assert.That(world.GetComponent<NavPathState>(entity).Arrival.Stopped, Is.True,
                "迟滞带内应保持 Stopped");

            SetPosition(world, entity, target + new float3(0.75f, 0f, 0f));
            manager.Tick(ticker, Dt);
            float3 resumed = VelocityOf(world, entity);
            Assert.That(resumed.x, Is.LessThan(-0.05f), "超过 ResumeRadius 应重新朝终点加速");
            Assert.That(math.length(resumed), Is.LessThanOrEqualTo(MaxSpeed + 1e-3f));
            Assert.That(world.GetComponent<NavPathState>(entity).Arrival.Stopped, Is.False,
                "超过恢复阈值后 Stopped 才解除");
        }

        [Test]
        public void VelocitySmoothing_MultiTick_RetargetAndTeleportResetHistory()
        {
            ECSManager previous = ECSManager.Active;
            NavConfig config = BaseConfig();
            config.VelocitySmoothing = NavVelocityConfig.Default;
            config.VelocitySmoothing.Enabled = true;
            config.VelocitySmoothing.SmoothingTime = 0.25f;
            using ECSManager manager = CreateManager(config, out int ticker);
            ECSManager.Active = previous;
            World world = manager.World;
            Entity entity = Spawn(world, float3.zero, new[] { new float3(10f, 0f, 0f) });

            manager.Tick(ticker, Dt);
            manager.Tick(ticker, Dt);
            float3 forward = VelocityOf(world, entity);
            Assert.That(forward.x, Is.GreaterThan(0.9f));
            Assert.That(math.abs(forward.y), Is.LessThan(0.05f));

            SetPath(world, entity, new[] { new float3(0f, 10f, 0f) });
            manager.Tick(ticker, Dt);
            float3 retargeted = VelocityOf(world, entity);
            Assert.That(retargeted.y, Is.GreaterThan(0.9f), "重定向后历史重置，立即转向新目标");
            Assert.That(math.abs(retargeted.x), Is.LessThan(0.05f));

            float3 teleportPosition = new float3(5f, 0f, 0f);
            SetPosition(world, entity, teleportPosition);
            manager.Tick(ticker, Dt);
            float3 teleported = VelocityOf(world, entity);
            float3 expectedDirection = math.normalize(new float3(0f, 10f, 0f) - teleportPosition);
            Assert.That(math.length(teleported), Is.GreaterThan(0.5f));
            Assert.That(math.dot(math.normalize(teleported), expectedDirection), Is.GreaterThan(0.98f),
                "传送后历史重置，速度立即对齐新方向");
        }

        [Test]
        public void Arrival_LargeStep_DoesNotOvershootTarget()
        {
            ECSManager previous = ECSManager.Active;
            NavConfig config = BaseConfig();
            config.Arrival = NavArrivalConfig.Default;
            config.Arrival.Enabled = true;
            using ECSManager manager = CreateManager(config, out int ticker);
            ECSManager.Active = previous;
            World world = manager.World;
            float3 target = new float3(1f, 0f, 0f);
            Entity entity = Spawn(world, float3.zero, new[] { target });

            // dt=4s 时未限制单步会越过终点到 -1 附近并往复；限制后单步不超过剩余距离。
            manager.Tick(ticker, 4f);
            Assert.That(PositionOf(world, entity).x, Is.LessThanOrEqualTo(target.x + 1e-3f),
                "大步长不得越过终点");
            Assert.That(math.distance(PositionOf(world, entity), target),
                Is.LessThanOrEqualTo(config.Arrival.StopRadius + 1e-3f));

            manager.Tick(ticker, 4f);
            Assert.That(math.length(VelocityOf(world, entity)), Is.LessThan(2e-3f));
            Assert.That(world.GetComponent<NavPathState>(entity).Arrival.Stopped, Is.True);
            Assert.That(math.distance(PositionOf(world, entity), target),
                Is.LessThanOrEqualTo(config.Arrival.StopRadius + 1e-3f));
        }

        [Test]
        public void Arrival_DisableThenEnable_OldStoppedDoesNotRevive()
        {
            ECSManager previous = ECSManager.Active;
            NavConfig config = BaseConfig();
            config.Arrival = NavArrivalConfig.Default;
            config.Arrival.Enabled = true;
            using ECSManager manager = CreateManager(config, out int ticker);
            ECSManager.Active = previous;
            World world = manager.World;
            float3 target = new float3(2f, 0f, 0f);
            Entity entity = Spawn(world, float3.zero, new[] { target });
            for (int i = 0; i < 900; i++) manager.Tick(ticker, Dt);
            Assert.That(world.GetComponent<NavPathState>(entity).Arrival.Stopped, Is.True);

            NavConfig disabled = config;
            disabled.Arrival.Enabled = false;
            SetConfig(world, disabled);
            SetPosition(world, entity, target + new float3(0.5f, 0f, 0f));
            SetVelocity(world, entity, float3.zero);
            manager.Tick(ticker, Dt);
            Assert.That(world.GetComponent<NavPathState>(entity).Arrival.Stopped, Is.False,
                "关闭抵达后不得保留旧 Stopped");

            SetConfig(world, config);
            SetPosition(world, entity, target + new float3(0.5f, 0f, 0f));
            SetVelocity(world, entity, float3.zero);
            manager.Tick(ticker, Dt);
            NavPathState resumedPath = world.GetComponent<NavPathState>(entity);
            Assert.That(resumedPath.Arrival.Stopped, Is.False,
                "重新启用后旧 Stopped 不得在迟滞带内复活");
            Assert.That(VelocityOf(world, entity).x, Is.LessThan(-0.05f),
                "重新启用后按 distance/slowdown 正常朝终点加速");
        }

        [Test]
        public void ExternalTargetWithoutPath_IsNotClearedByNavigationSystems()
        {
            ECSManager previous = ECSManager.Active;
            NavConfig config = BaseConfig();
            config.Arrival = NavArrivalConfig.Default;
            config.Arrival.Enabled = true;
            using ECSManager manager = CreateManager(config, out int ticker);
            ECSManager.Active = previous;
            World world = manager.World;
            float3 command = new float3(0.8f, 0f, 0f);
            Entity entity = SpawnExternal(world, float3.zero, command);

            manager.Tick(ticker, Dt);

            float3 desired = world.GetComponent<NavDesiredVelocity>(entity).Value;
            Assert.That(math.distance(desired, command), Is.LessThan(1e-4f),
                "无路径外部控制目标不得被抵达/平滑系统清零或改写");
            Assert.That(VelocityOf(world, entity).x, Is.GreaterThan(0.7f));
            Assert.That(PositionOf(world, entity).x, Is.GreaterThan(0f));
        }
    }
}
#endif
