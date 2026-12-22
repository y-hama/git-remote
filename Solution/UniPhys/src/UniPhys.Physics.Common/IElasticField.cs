using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics;

/// <summary>弾性体1つを、初めの姿勢からの移動と回転、保存量で表したもの。SI 単位、角運動量は原点のまわり。</summary>
/// <param name="Center">重心の位置。</param>
/// <param name="Turn">初めの向きからの回転。物体全体の平均の角速度を積み重ねたもの。</param>
public sealed record ElasticBodyState(Vector3D Center, QuaternionD Turn, Vector3D AngularVelocity, ConservedTotals Totals)
{
    /// <summary>今の表面。まだ計算せずに動かしている、変形していない物体では null。</summary>
    public Surface? Surface { get; init; }
}

/// <summary>広い空間を動き回り、ぶつかり合う弾性体の計算。</summary>
public interface IElasticField : IDisposable
{
    /// <summary>解き方の名前と、採っている極限。</summary>
    LocalizedText Method { get; }
    double TimeStep { get; }
    /// <summary>格子の幅 [m]。</summary>
    double CellSize { get; }
    /// <summary>物体を解いている格子の数と、粒子の数。</summary>
    long Cells { get; }
    long Particles { get; }
    /// <summary>計算が壊れて、値が有限でなくなったか。</summary>
    bool Failed { get; }
    void Step();
    /// <summary>物体ごとの、今の状態。</summary>
    ElasticBodyState[] Look();
    /// <summary>球の中に入っている、物体の表面に近い点。球が物体から離れていれば空。</summary>
    IEnumerable<Vector3D> Near(int body, Vector3D center, double radius);
}

/// <param name="spins">物体ごとに、初めから回っているか。</param>
/// <param name="cellSize">格子の幅 [m]。すべての物体で共通。</param>
/// <param name="outlines">描画のための、物体ごとの時刻0の表面。無ければ表面を求めない。</param>
public delegate IElasticField ElasticFieldFactory(Accelerator accelerator, IReadOnlyList<ContinuumBody> bodies, IReadOnlyList<bool> spins, double cellSize, IReadOnlyList<Surface>? outlines);
