using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Fields;

/// <summary>釣り合った星から、時空と気体の計算を始める。</summary>
public static class StarStart
{
    /// <summary>始めの時空と気体。</summary>
    /// <param name="push">星を外向きに押す速さ（表面で、光速を 1）。負なら押し縮める。</param>
    public static Func<Vector3D, SpacetimePoint> Of(RelativisticStar star, double push) => p =>
    {
        var radius = Math.Max(p.Length, 1e-9);
        var (stretch, lapse, density, pressure) = star.At(radius);
        return new(Math.Pow(stretch, -4), [1, 0, 0, 1, 0, 1], lapse, Vector3D.Zero, 0, [0, 0, 0, 0, 0, 0], 0)
        {
            Gas = new(density, pressure, density > 0 ? p * (push * Math.Sin(Math.PI / 2 * radius / star.Even) / (radius * stretch * stretch)) : Vector3D.Zero),
        };
    };

    /// <summary>星を解くソルバ。上下、左右、前後に対称とみなして、8分の1だけを計算する。</summary>
    /// <param name="cells">端から端までの格子の数。中心から端までの半分を、星の中に使う。</param>
    public static SpacetimeSolver Solve(Accelerator accelerator, RelativisticStar star, int cells, double push)
    {
        var grid = new SpacetimeGrid(cells, star.Even / (cells / 4), 5 * star.Even, star.Even, true, true, true);
        var floor = star.Density * 1e-7;
        // κ₁ が大きすぎると、星の中で拘束条件のずれが育つ。0.1 では、星もブラックホールも保たれる。
        return new(accelerator, grid, Of(star, push), slowing: 1, damping: 0.1, gas: new(star.Index, floor, star.Stiffness * Math.Pow(floor, star.Index - 1)));
    }

    /// <summary>ぶつかる2つの星を解くソルバ。上下に対称とみなして、半分だけを計算する。</summary>
    public static SpacetimeSolver Solve(Accelerator accelerator, StarPair pair, StarPairData data)
    {
        var large = Math.Max(pair.First.Even, pair.Second.Even);
        // 2つとも入る範囲を等間隔にし、波が離れていく所まで、外へ広げる。
        var grid = SpacetimeGrid.Fitted(pair.Cells, 100, Math.Max(pair.FirstPlace.Length, pair.SecondPlace.Length) + large, large, 0.12, false);
        return Solve(accelerator, pair, grid, data.At);
    }

    /// <summary>つぶれ始めた所から、中央を細かくした格子で続きを解くソルバ。できるブラックホールは、始めの星よりずっと小さい。</summary>
    public static SpacetimeSolver Finer(Accelerator accelerator, StarPair pair, SpacetimeSnapshot now)
    {
        var core = 1.4 * pair.Mass;
        return Solve(accelerator, pair, SpacetimeGrid.Fitted(pair.Cells, 100, core, core, 0.16, false), now.Point);
    }

    private static SpacetimeSolver Solve(Accelerator accelerator, StarPair pair, SpacetimeGrid grid, Func<Vector3D, SpacetimePoint> start)
    {
        var floor = Math.Max(pair.First.Density, pair.Second.Density) * 1e-7;
        return new(accelerator, grid, start, slowing: 1, damping: 0.1, gas: new(pair.First.Index, floor, pair.First.Stiffness * Math.Pow(floor, pair.First.Index - 1)));
    }
}
