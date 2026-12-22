using System.Collections.Immutable;
using UniPhys.Core;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Continuum;

/// <summary>まわりに電波を遮る物が無いアンテナ。場は厳密解の式で求まるので、範囲の広さと周波数に制限が無い。</summary>
public sealed class AntennaWorld : IWorld
{
    /// <summary>1周期の間のステップの数。</summary>
    private const int fineness = 48;

    private readonly SceneObject[] antennas;
    private readonly WireAntenna[] wires;
    private readonly FieldSections sections;
    private readonly ImmutableArray<Approximation> approximations;
    private readonly double power;
    /// <summary>場の、時刻によらない複素数の振幅。点の並びごとに1回だけ求める。</summary>
    private readonly Dictionary<(Vector3D[] At, bool Electric), (Vector3D Real, Vector3D Imaginary)[]> amplitudes = [];
    private long steps;
    private (long Step, WorldView View)? seen;

    public static bool Fits(Scene scene) => RadioWorld.Fits(scene) && !scene.Nodes.Values.OfType<SceneObject>().Any(n => SceneAntennas.Role(n) == "matter");

    /// <exception cref="WorldException">一緒に解けない物があるか、形や周波数がそろっていない。</exception>
    public AntennaWorld(Scene scene)
    {
        (antennas, wires) = SceneAntennas.Of(scene);
        TimeStep = wires[0].Wavelength / Electromagnetism.LightSpeed / fineness;
        sections = new(scene, most: 256);
        power = wires.Sum(w => w.Power(wires));
        approximations =
        [
            new(new("電波", "Radio waves"), new("Maxwell 方程式の厳密解を式で求める。ずっと前から振動しているとみなす", "Exact solution of Maxwell's equations; the antennas have always been on"), new("電波を遮る物が無い", "Nothing blocks the waves")),
            .. SceneAntennas.Approximations(scene, wires),
        ];
    }

    public double TimeStep { get; }
    public LocalizedText? Halt => null;

    public void Dispose()
    {
    }

    public void Step() => steps++;

    /// <summary>場の値。電場は V/m、磁束密度は T。</summary>
    public Vector3D[] Field(Vector3D[] at, bool electric)
    {
        if (!amplitudes.TryGetValue((at, electric), out var found))
        {
            found = new (Vector3D, Vector3D)[at.Length];
            Parallel.For(0, at.Length, i => found[i] = wires.Select(w => w.Field(at[i], electric)).Aggregate((a, b) => (a.Real + b.Real, a.Imaginary + b.Imaginary)));
            amplitudes[(at, electric)] = found;
        }
        var angle = 2 * Math.PI * (steps % fineness) / fineness;
        var (cos, sin) = (Math.Cos(angle), Math.Sin(angle));
        return Array.ConvertAll(found, f => f.Real * sin + f.Imaginary * cos);
    }

    public WorldView Look()
    {
        if (seen is { } s && s.Step == steps)
            return s.View;
        var view = new WorldView(ImmutableDictionary<Guid, Pose>.Empty, antennas.ToImmutableDictionary(a => a.Id, _ => new BodyReport(Vector3D.Zero, Vector3D.Zero, 0, 0, 0) { Radiated = power }),
            new(0, 0, 0, double.NaN, double.NaN, double.NaN, 0))
        {
            Surfaces = sections.Look(Field), Approximations = approximations,
        };
        seen = (steps, view);
        return view;
    }
}
