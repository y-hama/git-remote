using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>
/// 「条件で現れる・消える」「条件で動く」のきまりを、力学を解く計算と切り離して判定する。
/// </summary>
/// <remarks>
/// きまりを持つ物と相手を、大きさの無い代わりの点（things）にして、たくさんの世界と同じカーネル（<see cref="BatchStep{T,TReal,TMemory}"/>）の1世界で解く。
/// 力学の側は、毎ステップの初めに、今の位置と速度を渡し、あるかどうかと、決められた位置と速度を受け取る。
/// このため、剛体、弾性体、流体のどれでも、同じきまりが同じように働く。
/// </remarks>
internal sealed class RuleDriver : IDisposable
{
    private readonly RigidBatch<double, Fp64> batch;
    private readonly bool[] held, pinned;

    /// <param name="centers">物の、時刻0の重心。</param>
    /// <param name="rules">Body と相手は、centers の番号。</param>
    public RuleDriver(IReadOnlyList<Vector3D> centers, IReadOnlyList<BodyRule> rules)
    {
        ContinuumBody[] points = [.. centers.Select(c => new ContinuumBody(new(1000, 1e11, 0.3), _ => false, c - Vector3D.One * 0.05, c + Vector3D.One * 0.05, _ => Vector3D.Zero)
        {
            Exact = (SolidShape.Sphere(0.05), new Pose(c, QuaternionD.Identity)),
        })];
        batch = new(ScreenBatch.Device, 1, points, rules: rules);
        (held, pinned) = (new bool[centers.Count], new bool[centers.Count]);
        foreach (var r in rules)
            held[r.Body] = r.Hold;
    }

    public bool Present(int thing) => batch.Present(0, thing);

    /// <summary>前の <see cref="Step"/> で、位置と速度をきまりが決めたか。力学の側は、それに従う。</summary>
    public bool Pinned(int thing) => pinned[thing];

    /// <summary>時刻0からの移動と回転。</summary>
    public Pose Placement(int thing) => batch.Placement(0, thing);
    public Vector3D Velocity(int thing) => batch.Speed(0, thing).Velocity;

    /// <summary>力学の側の、今の状態を知らせる。今は無い物は、呼んでも変えない。</summary>
    public void Observe(int thing, Pose placement, Vector3D velocity)
    {
        if (Present(thing))
            batch.Place(0, thing, placement, velocity);
    }

    /// <summary>time だけ進む前の、きまりを判定する。</summary>
    public void Step(double time)
    {
        var before = Enumerable.Range(0, held.Length).Select(Present).ToArray();
        batch.Apply(time);
        for (var i = 0; i < held.Length; i++)
            pinned[i] = held[i] || !before[i] || !Present(i);
    }

    public void Dispose() => batch.Dispose();
}
