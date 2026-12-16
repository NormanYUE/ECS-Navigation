#if UNITY_5_3_OR_NEWER
using Ember;
using Ember.Collision;
using Ember.Core;
using Ember.Navigation;
using NUnit.Framework;
using Unity.Mathematics;

namespace Ember.Navigation.Tests
{
    [TestFixture]
    public class NavAgentGridIntegrationTests
    {
        private const float Dt = 1f / 60f;
        private const float Radius = 0.2f;
        private const float MaxSpeed = 1f;
        private const float NeighborDist = 0.8f;

        private static NavConfig BaseConfig()
        {
            NavConfig config = NavConfig.Default;
            config.Dimension = CollisionDimension.XY;
            config.TimeHorizon = 0.15f;
            config.MaxNeighbors = 8;
            config.NeighborCellSize = 0.5f;
            return config;
        }

        private static ECSManager CreateManager(NavConfig config, out int ticker)
        {
            var manager = new ECSManager();
            ticker = manager.CreateTicker();
            manager.GetTicker(ticker).Register<NavAgentSystem>();
            manager.Start();
            manager.World.EnsureNavWorld();
            SetConfig(manager.World, config);
            return manager;
        }

        private static void SetConfig(World world, NavConfig config)
        {
            Entity owner = world.GetOrCreateSingleton<NavConfig>();
            world.SetComponent(owner, config);
        }

        private static Entity Spawn(World world, float3 position, float3 velocity, float3 desired)
        {
            var mask = new ComponentMask().With<LocalTransform>().With<LinearVelocity>()
                .With<NavAgent>().With<NavDesiredVelocity>();
            Entity entity = world.CreateEntity(mask);
            world.SetComponent(entity, new LocalTransform(position, quaternion.identity, Radius * 2f));
            world.SetComponent(entity, new LinearVelocity(velocity));
            world.SetComponent(entity, new NavAgent(Radius, MaxSpeed, NavAgentMode.Ground, NeighborDist, 1));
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

        private static void AssertFinite(float3 value, string context) =>
            Assert.That(math.all(math.isfinite(value)), Is.True, context + ": non-finite velocity " + value);

        private static float3[] RunFresh(NavConfig config, float3[] positions, float3[] velocities, float3[] desired)
        {
            ECSManager previous = ECSManager.Active;
            using ECSManager manager = CreateManager(config, out int ticker);
            ECSManager.Active = previous;
            var entities = new Entity[positions.Length];
            for (int i = 0; i < entities.Length; i++)
                entities[i] = Spawn(manager.World, positions[i], velocities[i], desired[i]);
            manager.Tick(ticker, Dt);
            var result = new float3[entities.Length];
            for (int i = 0; i < result.Length; i++) result[i] = VelocityOf(manager.World, entities[i]);
            return result;
        }

        private static void TickAndCompare(ECSManager manager, int ticker, Entity[] entities,
            NavConfig config, string context)
        {
            World world = manager.World;
            int count = entities.Length;
            var positions = new float3[count];
            var velocities = new float3[count];
            var desired = new float3[count];
            for (int i = 0; i < count; i++)
            {
                positions[i] = PositionOf(world, entities[i]);
                velocities[i] = VelocityOf(world, entities[i]);
                desired[i] = world.GetComponent<NavDesiredVelocity>(entities[i]).Value;
            }
            float3[] expected = RunFresh(config, positions, velocities, desired);
            manager.Tick(ticker, Dt);
            for (int i = 0; i < count; i++)
            {
                float3 actual = VelocityOf(world, entities[i]);
                AssertFinite(actual, context + " agent " + i);
                Assert.That(math.length(actual - expected[i]), Is.LessThanOrEqualTo(1e-4f),
                    context + " agent " + i + ": sut " + actual + " fresh " + expected[i]);
            }
        }

        private static void AssertOverlapSeparates(World world, Entity a, Entity b, string context)
        {
            float3 awayA = math.normalize(PositionOf(world, a) - PositionOf(world, b));
            float3 va = VelocityOf(world, a);
            float3 vb = VelocityOf(world, b);
            AssertFinite(va, context + " A");
            AssertFinite(vb, context + " B");
            Assert.That(math.dot(va, awayA), Is.GreaterThan(1e-3f), context + ": A velocity not away from B");
            Assert.That(math.dot(vb, -awayA), Is.GreaterThan(1e-3f), context + ": B velocity not away from A");
        }

        [Test]
        public void WarmIdle_CrossCellOverlapAndLateCommand_ReactOnSameStep()
        {
            ECSManager previous = ECSManager.Active;
            NavConfig config = BaseConfig();
            using ECSManager manager = CreateManager(config, out int ticker);
            ECSManager.Active = previous;
            World world = manager.World;
            Entity anchorMin = Spawn(world, new float3(-4f, -4f, -4f), float3.zero, float3.zero);
            Entity anchorMax = Spawn(world, new float3(4f, 4f, 4f), float3.zero, float3.zero);
            Entity b = Spawn(world, new float3(0f, 0f, 0f), float3.zero, float3.zero);
            Entity a = Spawn(world, new float3(2f, 0f, 0f), float3.zero, float3.zero);
            Entity c = Spawn(world, new float3(0f, 1.5f, 0f), float3.zero, float3.zero);
            for (int i = 0; i < 3; i++) manager.Tick(ticker, Dt);

            // Far anchors pin bounds so moving A across cells keeps layout (Refresh path).
            SetPosition(world, a, PositionOf(world, b) + new float3(0.3f, 0f, 0f));
            float3 command = new float3(0.6f, 0.4f, 0f);
            world.SetComponent(c, new NavDesiredVelocity { Value = command });
            TickAndCompare(manager, ticker, new[] { anchorMin, anchorMax, b, a, c }, config, "warm-overlap");

            AssertOverlapSeparates(world, a, b, "warm-overlap");
            float3 vc = VelocityOf(world, c);
            AssertFinite(vc, "late-command");
            Assert.That(math.length(vc), Is.GreaterThan(0.5f), "idle agent must respond on same step");
            Assert.That(math.dot(math.normalize(vc), math.normalize(command)), Is.GreaterThan(0.99f),
                "late command velocity must follow desired direction");
        }

        [Test]
        public void MutatedEntitiesLayoutAndDimension_MatchFreshFullBuildAndOverlapResponse()
        {
            ECSManager previous = ECSManager.Active;
            NavConfig config = BaseConfig();
            using ECSManager manager = CreateManager(config, out int ticker);
            ECSManager.Active = previous;
            World world = manager.World;
            Entity anchorMin = Spawn(world, new float3(-4f, -4f, -4f), float3.zero, float3.zero);
            Entity anchorMax = Spawn(world, new float3(4f, 4f, 4f), float3.zero, float3.zero);
            Entity b = Spawn(world, new float3(0f, 0f, 0f), float3.zero, float3.zero);
            Entity a = Spawn(world, new float3(2f, 0f, 0f), float3.zero, float3.zero);
            for (int i = 0; i < 3; i++) manager.Tick(ticker, Dt);
            var active = new[] { anchorMin, anchorMax, b, a };

            // Same count: destroy then recreate A across cells, overlapping B but not coincident.
            world.DestroyEntity(a);
            a = Spawn(world, PositionOf(world, b) + new float3(0.3f, 0f, 0f), float3.zero, float3.zero);
            active[3] = a;
            TickAndCompare(manager, ticker, active, config, "same-count-recreate");
            AssertOverlapSeparates(world, a, b, "same-count-recreate");

            // Translate all positions so grid origin (min corner) changes; zero inputs on both sides.
            float3 shift = new float3(1.25f, 0.75f, 0f);
            for (int i = 0; i < active.Length; i++) SetPosition(world, active[i], PositionOf(world, active[i]) + shift);
            for (int i = 0; i < active.Length; i++) SetVelocity(world, active[i], float3.zero);
            TickAndCompare(manager, ticker, active, config, "origin-shift");
            AssertOverlapSeparates(world, a, b, "origin-shift");

            // Change cell size and dimension in place; zero inputs on both sides.
            config.NeighborCellSize = 0.25f;
            config.Dimension = CollisionDimension.XZ;
            SetConfig(world, config);
            for (int i = 0; i < active.Length; i++) SetVelocity(world, active[i], float3.zero);
            TickAndCompare(manager, ticker, active, config, "cell-dimension-change");
            AssertOverlapSeparates(world, a, b, "cell-dimension-change");

            // Remove one agent, then add a fresh one overlapping B.
            world.DestroyEntity(a);
            active = new[] { anchorMin, anchorMax, b };
            TickAndCompare(manager, ticker, active, config, "agent-removed");
            Entity added = Spawn(world, PositionOf(world, b) + new float3(0.3f, 0f, 0f), float3.zero, float3.zero);
            active = new[] { anchorMin, anchorMax, b, added };
            TickAndCompare(manager, ticker, active, config, "agent-added");
            AssertOverlapSeparates(world, added, b, "agent-added");
        }
    }
}
#endif
