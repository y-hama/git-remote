using UniPhys.Core;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Continuum;

/// <summary>帯電した物体どうしに働く電気の力（クーロンの法則）。材質や硬さによらず、電荷だけで決まる。</summary>
/// <remarks>電荷は物体の中に一様に分布し、動かないとみなす。引力と同じ逆2乗の力なので、質量を電荷に置き換えた同じ式（四重極まで）を使う。</remarks>
public sealed class ChargeField : IRemoteForces
{
    private const double strength = -1 / (4 * Math.PI * Electromagnetism.Permittivity);

    private readonly (int Index, double Charge)[] charges;
    private readonly RemoteBodies holders;

    public ChargeField(IReadOnlyList<(int Index, double Charge)> charges, RemoteBodies holders)
    {
        (this.charges, this.holders) = ([.. charges], holders);
        holders.Add(this);
    }

    public int Count => charges.Length;

    /// <summary>電気の力の位置エネルギー [J]。</summary>
    public double Energy
    {
        get
        {
            var now = Now();
            return Pairs().Sum(p => Newton.Pull(now[p.A], now[p.B], strength).Energy);
        }
    }

    public double LongestStep
    {
        get
        {
            var now = Now();
            return Pairs().Select(p =>
            {
                var r = (now[p.A].Center - now[p.B].Center).Length;
                var pull = Math.Abs(strength * now[p.A].Mass * now[p.B].Mass) * (holders.Lightness(charges[p.A].Index) + holders.Lightness(charges[p.B].Index));
                return pull > 0 ? 0.004 * Math.Sqrt(r * r * r / pull) : double.PositiveInfinity;
            }).DefaultIfEmpty(double.PositiveInfinity).Min();
        }
    }

    public IReadOnlyList<(int Body, Vector3D Force, Vector3D At, Vector3D Moment)> Act(double time)
    {
        var now = Now();
        var total = new (Vector3D Force, Vector3D Moment)[now.Length];
        foreach (var (a, b) in Pairs())
        {
            var (push, first, second, _) = Newton.Pull(now[a], now[b], strength);
            total[a] = (total[a].Force - push, total[a].Moment + first);
            total[b] = (total[b].Force + push, total[b].Moment + second);
        }
        return [.. now.Select((s, i) => (charges[i].Index, total[i].Force, s.Center, total[i].Moment))];
    }

    /// <summary>電場 [V/m]。物体の中では、同じ体積の一様な球とみなす。</summary>
    /// <param name="volumes">charges と同じ並びの、物体の体積。</param>
    public Vector3D[] Field(Vector3D[] at, IReadOnlyList<double> volumes)
    {
        var now = Now();
        return Array.ConvertAll(at, p => now.Select((s, i) => holders.Present(charges[i].Index) ? Field(s, volumes[i], p) : Vector3D.Zero).Aggregate(Vector3D.Zero, (a, b) => a + b));
    }

    /// <summary>質量を電荷に置き換えた物体1つが、点 at に作る電場。</summary>
    public static Vector3D Field(in Attractor source, double volume, Vector3D at)
    {
        var (r, inside) = (at - source.Center, Math.Cbrt(3 * volume / (4 * Math.PI)));
        return r.Length < inside ? r * (-strength * source.Mass / (inside * inside * inside))
            : Newton.Pull(source, new(0, 1, at, Vector3D.Zero, new(), 0), strength).Force;
    }

    /// <summary>質量を電荷に置き換えた物体の外にある、点の電荷の位置エネルギー [J]。</summary>
    public static double Potential(in Attractor source, double charge, Vector3D at) => Newton.Pull(source, new(0, charge, at, Vector3D.Zero, new(), 0), strength).Energy;

    /// <summary>時刻0の形に、電荷を一様に広げたもの。</summary>
    public static (Attractor Source, double Volume) Spread(BodyShape shape, double charge)
    {
        const int n = 32;
        var side = shape.Max - shape.Min;
        var cell = new Vector3D(side.X / n, side.Y / n, side.Z / n);
        var inside = Enumerable.Range(0, n * n * n).Select(i => shape.Min + new Vector3D(cell.X * (i % n + 0.5), cell.Y * (i / n % n + 0.5), cell.Z * (i / (n * n) + 0.5))).Where(shape.Contains).ToArray();
        if (inside.Length == 0)
            inside = [shape.Center];
        var center = inside.Aggregate(Vector3D.Zero, (a, b) => a + b) * (1.0 / inside.Length);
        var spread = inside.Aggregate(new Matrix(), (sum, p) => sum + Matrix.Inertia(p - center, charge / inside.Length, 0));
        return (new(0, charge, center, Vector3D.Zero, spread, 0), cell.X * cell.Y * cell.Z * inside.Length);
    }

    /// <summary>質量と慣性モーメントを、電荷とその広がりに置き換えた今の状態。</summary>
    private Attractor[] Now() => Array.ConvertAll(charges, c => holders.Look(c.Index) is var a ? a with { Mass = c.Charge, Inertia = a.Inertia * (c.Charge / a.Mass) } : default);

    private IEnumerable<(int A, int B)> Pairs()
    {
        for (var a = 0; a < charges.Length; a++)
        for (var b = a + 1; b < charges.Length; b++)
            if ((holders.Moves(charges[a].Index) || holders.Moves(charges[b].Index)) && !holders.Together(charges[a].Index, charges[b].Index)
                && holders.Present(charges[a].Index) && holders.Present(charges[b].Index))
                yield return (a, b);
    }
}
