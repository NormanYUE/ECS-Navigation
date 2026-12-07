using System;
using Ember.Collision;
using NUnit.Framework;
using Unity.Mathematics;

namespace Ember.Navigation.Tests
{
    /// <summary>
    /// 并行烘焙等价性：slab 切分路径必须与串行参考实现逐位一致（distance 位模式 + occupancy 逐字节），
    /// 且 slab 在占据位集字节空间上必须互不相交（否则会有原子性 / 竞争问题）。
    /// </summary>
    [TestFixture]
    public unsafe class NavVoxelizerParallelTests
    {
        private static NavBakeInput MakeInput(CollisionDimension dimension) => new NavBakeInput
        {
            Dimension = dimension,
            VoxelSize = 0.5f,
            TileSize = 8,
            DistanceBits = 8,
            MaxBakeRadius = 3f,
            Connectivity = 8,
        };

        private static NavBakeCollider[] MakeColliders()
        {
            // 盒（3D）+ 圆（2D 抬升 / XYZ 下退化为沿 Z 的圆柱）+ 胶囊 + 多边形：
            // 让覆盖盒彼此重叠，相互竞争的体素才会暴露切分错误。
            return new[]
            {
                new NavBakeCollider
                {
                    Collider = Collider.Box(new float3(1f, 1f, 1f), new float3(2f, 2f, 2f)),
                    Pose = new BodyPose
                    {
                        Position = new float3(2.5f, 2.5f, 2.5f),
                        Rotation = quaternion.AxisAngle(new float3(0f, 0f, 1f), 0.4f),
                        Scale = 1f,
                    },
                    Filter = default,
                    Flags = 1,
                },
                new NavBakeCollider
                {
                    Collider = Collider.Circle(radius: 1.1f, center: float3.zero),
                    Pose = new BodyPose
                    {
                        Position = new float3(3.5f, 1.5f, 3.5f),
                        Rotation = quaternion.identity,
                        Scale = 1f,
                    },
                    Filter = default,
                    Flags = 1,
                },
                new NavBakeCollider
                {
                    Collider = Collider.Sphere(radius: 0.9f, center: float3.zero),
                    Pose = new BodyPose
                    {
                        Position = new float3(1.5f, 0.5f, 2f),
                        Rotation = quaternion.identity,
                        Scale = 1f,
                    },
                    Filter = default,
                    Flags = 1,
                },
                new NavBakeCollider
                {
                    Collider = Collider.Capsule(radius: 0.4f, halfHeight: 1.2f, axis: 1, center: float3.zero),
                    Pose = new BodyPose
                    {
                        Position = new float3(4f, 1.5f, 1f),
                        Rotation = quaternion.identity,
                        Scale = 1f,
                    },
                    Filter = default,
                    Flags = 1,
                },
            };
        }

        private sealed class Result : IDisposable
        {
            public readonly float* Distance;
            public readonly byte* Occupancy;
            public readonly long VoxelCount;
            public readonly long ByteCount;
            private readonly TestMemory m_Distance;
            private readonly TestMemory m_Occupancy;

            public Result(long voxelCount)
            {
                VoxelCount = voxelCount;
                ByteCount = (voxelCount + 7) / 8;
                m_Distance = TestMemory.Alloc(voxelCount * sizeof(float));
                m_Occupancy = TestMemory.Alloc(ByteCount);
                Distance = m_Distance.As<float>();
                Occupancy = m_Occupancy.As<byte>();
            }

            public void Dispose()
            {
                m_Distance.Dispose();
                m_Occupancy.Dispose();
            }
        }

        private static Result Bake(in NavBakeInput input, in NavGrid grid, NavBakeCollider[] colliders, int slabCount)
        {
            var result = new Result(grid.VoxelCount);
            fixed (NavBakeCollider* pointer = colliders)
            {
                NavVoxelizer.BakeDistanceField(in input, in grid, pointer, colliders.Length,
                    null, 0, result.Distance, result.Occupancy, slabCount);
            }

            return result;
        }

        private static void AssertBitwiseEqual(Result expected, Result actual, string label)
        {
            Assert.That(actual.VoxelCount, Is.EqualTo(expected.VoxelCount));

            int* expectedBits = (int*)expected.Distance;
            int* actualBits = (int*)actual.Distance;
            for (long i = 0; i < expected.VoxelCount; i++)
            {
                if (expectedBits[i] != actualBits[i])
                {
                    Assert.Fail($"{label}: distance bit mismatch at voxel {i}: " +
                                $"serial={expected.Distance[i]:R} (0x{expectedBits[i]:X8}) " +
                                $"parallel={actual.Distance[i]:R} (0x{actualBits[i]:X8})");
                }
            }

            for (long i = 0; i < expected.ByteCount; i++)
            {
                if (expected.Occupancy[i] != actual.Occupancy[i])
                {
                    Assert.Fail($"{label}: occupancy byte mismatch at {i}: " +
                                $"serial=0x{expected.Occupancy[i]:X2} parallel=0x{actual.Occupancy[i]:X2}");
                }
            }
        }

        [TestCase(16, 8, 16, TestName = "ParallelBake_MatchesSerial_3D")]
        [TestCase(16, 8, 1, TestName = "ParallelBake_MatchesSerial_XY2D")]
        [TestCase(1, 9, 7, TestName = "ParallelBake_MatchesSerial_XZ2D")]
        [TestCase(10, 5, 12, TestName = "ParallelBake_MatchesSerial_OddDims")]
        [TestCase(9, 9, 9, TestName = "ParallelBake_MatchesSerial_CubicOddDims")]
        [TestCase(40, 40, 40, TestName = "ParallelBake_MatchesSerial_LargeOverlapping")]
        public void ParallelBake_MatchesSerialReference(int dimX, int dimY, int dimZ)
        {
            var grid = new NavGrid
            {
                Origin = new float3(-1f, -0.5f, -1f),
                VoxelSize = 0.5f,
                Dimensions = new int3(dimX, dimY, dimZ),
                TileSize = 8,
            };
            CollisionDimension dimension = dimZ == 1 ? CollisionDimension.XY
                : dimY == 1 ? CollisionDimension.XZ
                : CollisionDimension.XYZ;
            var input = MakeInput(dimension);
            var colliders = MakeColliders();

            // 防白测：这些网格必须真能切出 >= 2 个 slab，否则下面的「并行」其实是串行。
            NavVoxelizer.ChooseSlabAxis(in grid, out int sliceAxis, out _, out int maxSlabs);
            Assert.That(sliceAxis, Is.GreaterThanOrEqualTo(0),
                $"({dimX},{dimY},{dimZ}) 必须能选出切片轴");
            Assert.That(maxSlabs, Is.GreaterThanOrEqualTo(2),
                $"({dimX},{dimY},{dimZ}) 必须能切出 >= 2 个 slab，否则并行路径未被覆盖");

            using Result serial = Bake(in input, in grid, colliders, 1);
            using Result parallel = Bake(in input, in grid, colliders, 3);
            using Result wide = Bake(in input, in grid, colliders, 32);

            AssertBitwiseEqual(serial, parallel, $"slabs=3 dims=({dimX},{dimY},{dimZ})");
            AssertBitwiseEqual(serial, wide, $"slabs=32 dims=({dimX},{dimY},{dimZ})");
        }

        [Test]
        public void ParallelBake_EmptyColliderSet_MatchesSerial()
        {
            var grid = new NavGrid
            {
                Origin = float3.zero,
                VoxelSize = 0.5f,
                Dimensions = new int3(16, 8, 16),
                TileSize = 8,
            };
            var input = MakeInput(CollisionDimension.XYZ);

            using Result serial = Bake(in input, in grid, Array.Empty<NavBakeCollider>(), 1);
            using Result parallel = Bake(in input, in grid, Array.Empty<NavBakeCollider>(), 8);

            AssertBitwiseEqual(serial, parallel, "empty collider set");
            for (long i = 0; i < serial.VoxelCount; i++)
                Assert.That(serial.Distance[i], Is.EqualTo(float.MaxValue));
            for (long i = 0; i < serial.ByteCount; i++)
                Assert.That(serial.Occupancy[i], Is.EqualTo(0));
        }

        /// <summary>
        /// slab 切分不变量：每个 slab 起点的体素线性下标必须是 8 的倍数（否则相邻 slab
        /// 会共享占据位集的一个字节），slab 区间必须首尾相接且铺满切片轴。
        /// </summary>
        [Test]
        public void SlabPartition_IsEightAlignedAndContiguous()
        {
            for (int dimX = 1; dimX <= 13; dimX++)
            for (int dimY = 1; dimY <= 13; dimY++)
            for (int dimZ = 1; dimZ <= 13; dimZ++)
            {
                var grid = new NavGrid
                {
                    Origin = float3.zero,
                    VoxelSize = 1f,
                    Dimensions = new int3(dimX, dimY, dimZ),
                    TileSize = 8,
                };

                NavVoxelizer.ChooseSlabAxis(in grid, out int axis, out int alignment, out int maxSlabs);
                if (axis < 0)
                {
                    Assert.That(maxSlabs, Is.EqualTo(1),
                        $"({dimX},{dimY},{dimZ}) 无切片轴时必须返回 maxSlabs=1");
                    continue;
                }

                long stride = axis == 0 ? 1L : axis == 1 ? dimX : (long)dimX * dimY;
                int axisCount = axis == 0 ? dimX : axis == 1 ? dimY : dimZ;
                long previousEnd = -1;
                for (int slab = 0; slab < maxSlabs; slab++)
                {
                    NavVoxelizer.SlabCoordinateRange(slab, axisCount, alignment, maxSlabs,
                        out int lo, out int hi);
                    Assert.That(hi, Is.GreaterThanOrEqualTo(lo),
                        $"({dimX},{dimY},{dimZ}) axis={axis} slab {slab}/{maxSlabs} 不能为空");
                    long startIndex = lo * stride;
                    long endIndex = (hi + 1) * stride - 1;
                    Assert.That(startIndex % 8, Is.Zero,
                        $"({dimX},{dimY},{dimZ}) axis={axis} slab {slab} 起点下标 {startIndex} 必须 8 对齐");
                    Assert.That(startIndex, Is.EqualTo(previousEnd + 1),
                        $"({dimX},{dimY},{dimZ}) axis={axis} slab {slab} 必须紧接上一个 slab");
                    previousEnd = endIndex;
                }

                Assert.That(previousEnd, Is.EqualTo(axisCount * stride - 1),
                    $"({dimX},{dimY},{dimZ}) axis={axis} 最后一层必须铺到轴尾");
            }
        }
    }
}
