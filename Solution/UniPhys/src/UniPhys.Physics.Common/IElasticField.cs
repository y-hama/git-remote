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
    /// <summary>重心のまわりの慣性モーメント。</summary>
    public Matrix Inertia { get; init; }
}

/// <summary>広い空間を動き回り、ぶつかり合う弾性体の計算。</summary>
public interface IElasticField : IDisposable
{
    /// <summary>解き方の名前と、採っている極限。</summary>
    LocalizedText Method { get; }

    /// <summary>
    /// 物体 body の中の温度を渡し、温度で硬さと降伏応力が変わる材料（<see cref="ElasticMaterial.Softening"/>）に反映する。
    /// temperature は、時刻0の配置での点（ワールド座標）の温度 [K]。対応しない解き方は、何もしない。
    /// </summary>
    void Warm(int body, Func<Vector3D, double> temperature) { }

    /// <summary>周りの媒質を決める。low から high の直方体は、格子で流体を計算しているので、式の力を働かせない。</summary>
    void Surround(Medium around, Vector3D low, Vector3D high) { }
    double TimeStep { get; }
    /// <summary>格子の幅 [m]。</summary>
    double CellSize { get; }
    /// <summary>物体を解いている格子の数と、粒子の数。</summary>
    long Cells { get; }
    long Particles { get; }
    /// <summary>計算が壊れて、値が有限でなくなったか。</summary>
    bool Failed { get; }
    /// <summary>状態を壊す前に止めた。今の状態はまだ正しく読める。</summary>
    bool Rushed => false;
    /// <summary>重さの割に柔らかすぎる物体がぶつかり、その先の変形を計算できないか。</summary>
    bool Crushed { get; }
    /// <summary>1ステップ進める。触れる相手の剛体も、同じだけ進める。</summary>
    void Step();
    /// <summary>物体ごとの、今の状態。</summary>
    ElasticBodyState[] Look();
    /// <summary>摩擦で熱になったエネルギー。剛体との摩擦も含む。</summary>
    double Heat { get; }
    /// <summary>摩擦の熱が出た場所を覚えておくか。覚えた分は TakeHeat で受け取る。</summary>
    bool KeepsHeat { get => false; set { } }
    /// <summary>前に呼んだ後に、弾性体の表面で出た熱。Rigid は触れた剛体の番号、Soft は触れた弾性体の番号で、当てはまらない方は −1。</summary>
    IReadOnlyList<(int Body, int Rigid, int Soft, Vector3D Point, double Heat)> TakeHeat() => [];
    /// <summary>条件で動かす物体を、重心が center にあって velocity で動くようにする。近くは、物体全体を同じだけ加速して向かわせ、形は変形の計算に任せる。</summary>
    void Steer(int body, Vector3D center, Vector3D velocity) => throw new NotSupportedException();
    /// <summary>物体を、変形していない形で、重心が center にあって velocity で動く状態に置き直す。</summary>
    void Put(int body, Vector3D center, Vector3D velocity) => throw new NotSupportedException();
    /// <summary>物体が、今あるか。無い間は、重力も置き直しも、出入りに数えない。</summary>
    void SetPresent(int body, bool present) => throw new NotSupportedException();
    /// <summary>条件で置き直し、向かわせたことで、ある物体に外から入った量。エネルギーは KineticEnergy にまとめる。</summary>
    ConservedTotals Driven => default;
    /// <summary>重心の速度。物体の位置を最後に調べた時の値。</summary>
    Vector3D Velocity(int body)
    {
        var totals = Look()[body].Totals;
        return totals.Momentum * (1 / totals.Mass);
    }
    /// <summary>重心の位置と、初めの向きからの回転。物体の位置を最後に調べた時の値。</summary>
    (Vector3D Center, QuaternionD Turn) Place(int body)
    {
        var state = Look()[body];
        return (state.Center, state.Turn);
    }
    /// <summary>一様な重力から受けた、運動量と原点のまわりの角運動量。</summary>
    (Vector3D Momentum, Vector3D Angular) Outside { get; }
    /// <summary>最後に Look を呼んだ時の、弾性体が関わる引力の位置エネルギーと、最も深い重力ポテンシャルの大きさ [m²/s²]。</summary>
    (double Energy, double Depth) Attraction { get; }
}

/// <param name="spins">物体ごとに、初めから回っているか。</param>
/// <param name="cellSize">格子の幅 [m]。すべての物体で共通。</param>
/// <param name="outlines">描画のための、物体ごとの時刻0の表面。無ければ表面を求めない。</param>
/// <param name="gravity">一様な重力加速度 [m/s²]。</param>
/// <param name="obstacles">触れる相手の剛体。無ければ null。</param>
public delegate IElasticField ElasticFieldFactory(Accelerator accelerator, IReadOnlyList<ContinuumBody> bodies, IReadOnlyList<bool> spins, double cellSize, IReadOnlyList<Surface>? outlines, Vector3D gravity, IObstacles? obstacles);
