using UniPhys.Core;

namespace UniPhys.Physics.Fields;

/// <summary>粒のうち、自分たちの重力でまとまっている分。</summary>
/// <param name="Mass">まとまっている質量。無ければ 0。</param>
public readonly record struct GasCore(Vector3D Center, Vector3D Velocity, double Mass)
{
    /// <summary>これより少ない粒は、まとまりとみなさない。</summary>
    private const int least = 32;

    /// <summary>最も濃い所から始め、粒どうしの重力で捕まえている粒を数えることを、答えが変わらなくなるまでくり返す。</summary>
    /// <param name="softening">これより近い粒の、重力の深さは、この距離の値とする。</param>
    public static GasCore Of(GasState[] grains, double gamma, double softening)
    {
        if (grains.Length == 0)
            return default;
        var dense = grains.MaxBy(g => g.Density);
        var (place, drift, mass) = (dense.Position, dense.Velocity, 0.0);
        var (items, distances) = (grains.ToArray(), new double[grains.Length]);
        for (var turn = 0; turn < 8; turn++)
        {
            for (var i = 0; i < items.Length; i++)
                distances[i] = (items[i].Position - place).Length;
            Array.Sort(distances, items);
            var (inside, held, center, flow) = (0.0, 0.0, Vector3D.Zero, Vector3D.Zero);
            // 外側の粒による、重力の深さ。
            var outside = 0.0;
            for (var i = 0; i < items.Length; i++)
                outside += items[i].Mass / Math.Max(distances[i], softening);
            for (var i = 0; i < items.Length; i++)
            {
                var g = items[i];
                inside += g.Mass;
                outside -= g.Mass / Math.Max(distances[i], softening);
                // 捕まえていない粒の方が多くなったら、その外は、まとまっていない。
                if (held + least * g.Mass < 0.5 * inside)
                    break;
                var move = g.Velocity - drift;
                var warm = g.Stiffness * Math.Pow(g.Density, gamma - 1) / (gamma - 1);
                if (Vector3D.Dot(move, move) / 2 + warm > inside / Math.Max(distances[i], softening) + outside)
                    continue;
                (held, center, flow) = (held + g.Mass, center + g.Position * g.Mass, flow + g.Velocity * g.Mass);
            }
            if (held < least * dense.Mass)
                return new(place, drift, 0);
            var settled = Math.Abs(held - mass) < 1e-3 * held;
            (mass, place, drift) = (held, center * (1 / held), flow * (1 / held));
            if (settled)
                break;
        }
        return new(place, drift, mass);
    }
}
