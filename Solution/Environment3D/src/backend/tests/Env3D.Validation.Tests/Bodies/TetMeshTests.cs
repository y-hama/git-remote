using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Deformable.Bodies;

namespace Env3D.Validation.Tests.Bodies;

/// <summary>S05-T02: 四面体メッシュ生成 (体積が形の体積に収束、反転なし、表面が閉じている)。</summary>
public sealed class TetMeshTests
{
    public static TheoryData<string> Kinds => new() { "sphere", "box", "cylinder", "capsule" };

    private static ShapeComponent Shape(string kind) => new() { Kind = kind, Radius = 0.5, HalfHeight = 0.6, HalfExtents = new Vec3d(0.5, 0.3, 0.7) };

    [Theory]
    [MemberData(nameof(Kinds))]
    public void Volume_ConvergesToShape_NoInvertedTets_ClosedSurface(string kind)
    {
        var s = Shape(kind);
        double exact = MassProperties.Volume(s);
        double prevErr = double.PositiveInfinity;
        foreach (int res in new[] { 4, 8, 16 })
        {
            var m = TetMesher.Build(s, res);
            for (int t = 0; t < m.TetCount; t++) Assert.True(m.TetVolume(t) > 0, $"{kind} res {res}: 四面体 {t} が反転");
            double err = Math.Abs(m.Volume() - exact) / exact;
            Assert.True(err <= prevErr * 1.05 + 1e-12, $"{kind}: 分割 {res} で誤差が減らない ({err} > {prevErr})");
            prevErr = err;
            // 表面: どの辺もちょうど 2 つの三角形に共有され、向きが逆 (閉じていて向きがそろう)
            var edges = new Dictionary<(int, int), int>();
            for (int i = 0; i < m.Surface.Length; i += 3)
                for (int e = 0; e < 3; e++)
                {
                    int a = m.Surface[i + e], b = m.Surface[i + (e + 1) % 3];
                    edges[(a, b)] = edges.GetValueOrDefault((a, b)) + 1;
                }
            foreach (var ((a, b), n) in edges)
            {
                Assert.Equal(1, n);
                Assert.True(edges.ContainsKey((b, a)), $"{kind}: 辺 {a}-{b} が閉じていない");
            }
            // 表面の頂点は形の表面にある
            foreach (int v in m.Surface.Distinct())
                Assert.True(Math.Abs(ShapeSdf.Distance(s, m.Nodes[v], out _)) < 1e-6, $"{kind}: 表面の頂点 {v} が表面にない");
        }
        Assert.True(prevErr < (kind == "box" ? 1e-9 : 0.03), $"{kind}: 体積の誤差 {prevErr}");
    }

    [Fact]
    public void Deterministic()
    {
        var a = TetMesher.Build(Shape("capsule"), 7);
        var b = TetMesher.Build(Shape("capsule"), 7);
        Assert.Equal(a.Tets, b.Tets);
        Assert.Equal(a.Nodes, b.Nodes);
    }
}
