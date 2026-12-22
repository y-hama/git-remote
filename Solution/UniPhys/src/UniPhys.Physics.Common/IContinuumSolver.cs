using UniPhys.Core;

namespace UniPhys.Physics;

/// <summary>物質の1つの点（粒子、または格子の1つ）。SI 単位。</summary>
public readonly record struct MaterialSample(int Body, double Mass, double Volume, Vector3D Position, Vector3D Velocity);

/// <summary>連続体のソルバ。GPR と検証用の MPM を、同じ手順で動かして比べる。</summary>
public interface IContinuumSolver : IDisposable
{
    double TimeStep { get; }
    double Time { get; }
    long Steps { get; }
    void Step(int count = 1);

    /// <summary>物体ごとの保存量。</summary>
    ConservedTotals[] Totals();
    IEnumerable<MaterialSample> Samples();
}

public delegate IContinuumSolver ContinuumSolverFactory(ContinuumGrid grid, IReadOnlyList<ContinuumBody> bodies);

/// <param name="gravity">一様な重力加速度 [m/s²]。</param>
/// <param name="obstacles">触れる相手の剛体。</param>
public delegate IContinuumSolver ContactSolverFactory(ContinuumGrid grid, IReadOnlyList<ContinuumBody> bodies, Vector3D gravity, IObstacles obstacles);

/// <summary>領域を満たす流体のソルバ。</summary>
public interface IFluidSolver : IContinuumSolver
{
    /// <summary>格子ごとの状態。</summary>
    FluidPoint[] Read();
}
