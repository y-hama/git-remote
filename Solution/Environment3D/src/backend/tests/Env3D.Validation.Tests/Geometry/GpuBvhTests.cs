using ILGPU;
using ILGPU.Runtime;
using Env3D.Compute;
using Env3D.Geometry.Bvh;
using Box = Env3D.Geometry.Bvh.GpuLbvh.GpuBox;

namespace Env3D.Validation.Tests.Geometry;

public class GpuBvhTests
{
    [Theory]
    [InlineData(1)]
    [InlineData(255)]
    [InlineData(1000)]
    [InlineData(70_000)]
    public void RadixSort_IsStableAndMatchesCpu(int n)
    {
        using var dev = ComputeDevice.Create(DevicePreference.Cpu);
        var rng = new Random(7);
        var keys = new uint[n];
        for (int i = 0; i < n; i++) keys[i] = (uint)rng.Next(0, 5000);   // 重複を多く
        var vals = Enumerable.Range(0, n).ToArray();
        using var dk = dev.Accelerator.Allocate1D(keys);
        using var dv = dev.Accelerator.Allocate1D(vals);
        new RadixSort(dev.Accelerator).Sort(dk.View, dv.View);
        var gotK = dk.GetAsArray1D(); var gotV = dv.GetAsArray1D();
        var expect = Enumerable.Range(0, n).OrderBy(i => keys[i]).ThenBy(i => i).ToArray();   // 安定な基準
        Assert.Equal(expect, gotV);
        Assert.Equal(expect.Select(i => keys[i]).ToArray(), gotK);
    }

    private static Box[] RandomBoxes(int n, int seed, bool clustered)
    {
        var rng = new Random(seed);
        var r = new Box[n];
        for (int i = 0; i < n; i++)
        {
            float x = (float)(rng.NextDouble() * 100 - 50), y = (float)(rng.NextDouble() * 100 - 50), z = (float)(rng.NextDouble() * 100 - 50);
            if (clustered && i % 3 == 0) { x = 1; y = 2; z = 3; }   // 同じ重心が多い
            float e = (float)(rng.NextDouble() * 2 + 0.01);
            r[i] = new Box(x - e, y - e, z - e, x + e, y + e, z + e);
        }
        return r;
    }

    [Theory]
    [InlineData(1, false)]
    [InlineData(2, false)]
    [InlineData(777, false)]
    [InlineData(5000, true)]
    public void GpuLbvh_MatchesCpuReference_Bitwise(int n, bool clustered)
    {
        using var dev = ComputeDevice.Create(DevicePreference.Cpu);
        var boxes = RandomBoxes(n, 11 + n, clustered);
        var gpu = new GpuLbvh(dev.Accelerator);
        var (nodes, order) = gpu.Build(boxes);
        var (refNodes, refOrder) = GpuLbvh.BuildReference(boxes);
        Assert.Equal(refOrder, order);
        Assert.Equal(refNodes.Length, nodes.Length);
        for (int i = 0; i < nodes.Length; i++) Assert.Equal(refNodes[i], nodes[i]);
        // 根の箱は全体を覆う
        var root = nodes[0];
        foreach (var b in boxes)
            Assert.True(root.MinX <= b.MinX && root.MaxX >= b.MaxX && root.MinY <= b.MinY && root.MaxY >= b.MaxY && root.MinZ <= b.MinZ && root.MaxZ >= b.MaxZ);
        // 構築を繰り返しても同じ
        var (again, againOrder) = gpu.Build(boxes);
        Assert.Equal(order, againOrder);
        Assert.Equal(nodes, again);
    }
}
