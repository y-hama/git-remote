using System.Numerics;
using ILGPU;
using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>1つの要素が、節点へ返す値。</summary>
public struct FemCorner<T> where T : unmanaged, INumber<T>
{
    /// <summary>ずれの応力の力と、要素の体積の節点の位置についての勾配。</summary>
    public Vec3<T> Force, Gradient;
}

/// <summary>節点の接触。押し合っている間は、法線の向きの速度を Target にする。</summary>
public struct FemContact<T> where T : unmanaged, INumber<T>
{
    public Vec3<T> Normal, Arm;
    /// <summary>法線の向きの速度の下限（相手の速度と、すき間から決まる）。</summary>
    public T Target;
    /// <summary>相手の番号（<see cref="ObstacleBuffer{T, TReal}.View"/> の順）+ 1。0 は触れていない。</summary>
    public int Held;
    public int Sliding;
    /// <summary>解いた接触の力積（中ほどの速度に与えた分）。</summary>
    public T Push;
}

/// <summary>相手ごとの、静止している時と滑っている時の摩擦係数。</summary>
public struct FemFriction<T> where T : unmanaged, INumber<T>
{
    public T Static, Sliding;
}

public struct FemStep<T> where T : unmanaged, INumber<T>
{
    public T Half, Quarter, Lambda;
}

public struct FemViews<T> where T : unmanaged, INumber<T>
{
    /// <summary>要素の8つの節点の番号。</summary>
    public ArrayView<int> Nodes;
    /// <summary>節点を使う要素の角（要素 × 8 + 角）の並びと、節点ごとの始まり。</summary>
    public ArrayView<int> Corners, Starts;
    /// <summary>積分点（要素ごとに8つ）の、形の関数の勾配と重み。変形していない形で決まる。</summary>
    public ArrayView<Vec3<T>> Shape;
    public ArrayView<T> Weight, Rest, Mass;
    /// <summary>変形していない形の節点の位置。</summary>
    public ArrayView<Vec3<T>> Origin;
}

/// <summary>
/// 形が戻る物体（弾性体）を、材料に固定した網目（8節点の要素）で解く。流れる物や壊れる物を空間の格子で解く <see cref="GprSolver{T, TReal}"/> と、同じ材料の式を、
/// 材料の座標で書いたものである。物と一緒に網目が動くので、表面はいつも網目の面で、移動による誤差が無い。
/// </summary>
/// <remarks>
/// ずれの力は跳び蛙の方法で陽的に、体積の力（要素の平均）は前後の平均で陰的に解く。刻みは横波の速さと、今の要素の大きさで決まる。
/// 値は、長さは一番短い辺、速さは横波の速さ、密度は物体の密度を単位にして持つ。位置は変形していない形からの変位で持ち、FP32 で小さな変形が失われないようにする。
/// </remarks>
public sealed partial class FemSolver<T, TReal> : IDisposable where T : unmanaged, INumber<T> where TReal : struct, IReal<T>
{
    private const double Courant = 0.4;
    private const int MostIterations = 500;

    private readonly Accelerator accelerator;
    private readonly int elements, nodes, block;
    private readonly double length, speed, density, lambda;
    private readonly FemViews<T> views;
    private readonly List<MemoryBuffer> owned = [];
    private readonly MemoryBuffer1D<Vec3<T>, Stride1D.Dense> displacement, velocity, middle, trial, force, residual, solution, direction, image, precondition;
    private readonly MemoryBuffer1D<FemCorner<T>, Stride1D.Dense> present, halfway, ahead;
    private readonly MemoryBuffer1D<Vec3<T>, Stride1D.Dense> contributions;
    private readonly MemoryBuffer1D<T, Stride1D.Dense> pressure, stiffness, strained, newer, scalar, sums, edges;
    private readonly Reduction<T> reduction;
    private readonly ObstacleBuffer<T, TReal> obstacles;
    private readonly MemoryBuffer1D<FemContact<T>, Stride1D.Dense> contacts;
    private readonly MemoryBuffer1D<Vec3<T>, Stride1D.Dense> wanted, external;
    private readonly MemoryBuffer1D<FemFriction<T>, Stride1D.Dense> friction;
    private readonly MemoryBuffer1D<T, Stride1D.Dense> changed;
    private readonly Action<Index1D, FemViews<T>, ArrayView<Obstacle<T>>, ArrayView<T>, int, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, T, ArrayView<FemContact<T>>> detect;
    private readonly Action<Index1D, ArrayView<FemContact<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>> hold, filter;
    private readonly Action<Index1D, FemViews<T>, ArrayView<Obstacle<T>>, ArrayView<T>, int, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, T, ArrayView<FemContact<T>>, ArrayView<Vec3<T>>, ArrayView<T>> review;
    private readonly Action<Index1D, FemViews<T>, ArrayView<Obstacle<T>>, ArrayView<FemFriction<T>>, ArrayView<FemContact<T>>, ArrayView<Vec3<T>>, ArrayView<long>, int> finish;
    private readonly Action<Index1D, FemViews<T>, T, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, T, ArrayView<FemCorner<T>>, ArrayView<T>, ArrayView<T>> measure;
    private readonly Action<Index1D, FemViews<T>, ArrayView<FemCorner<T>>, ArrayView<Vec3<T>>, Vec3<T>> gather;
    private readonly Action<Index1D, FemViews<T>, T, ArrayView<T>, ArrayView<T>> pressed, stiffened;
    private readonly Action<Index1D, FemViews<T>, ArrayView<FemCorner<T>>, ArrayView<T>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>> squeeze;
    private readonly Action<Index1D, FemViews<T>, ArrayView<FemCorner<T>>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, FemStep<T>> prepare;
    private readonly Action<Index1D, FemViews<T>, T, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>> add;
    private readonly Action<Index1D, int, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<T>> dot;
    private readonly Action<Index1D, T, T, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>> blend;
    private readonly Action<Index1D, FemViews<T>, T, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>> spread;
    private readonly Action<Index1D, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>> scale;
    private double edge;

    /// <param name="positions">変形していない形の節点の位置 [m]。</param>
    /// <param name="cells">要素の節点の番号。要素ごとに8つで、下の面の4つを反時計回り、次に上の面の4つ。</param>
    public FemSolver(Accelerator accelerator, IReadOnlyList<Vector3D> positions, int[] cells, ElasticMaterial material, Func<Vector3D, Vector3D> initial, Vector3D gravity = default,
        IObstacles? obstacles = null, ContactRule? contact = null, (Vector3D Low, Vector3D High) domain = default)
    {
        this.accelerator = accelerator;
        nodes = positions.Count;
        elements = cells.Length / 8;
        length = double.MaxValue;
        for (var e = 0; e < elements; e++)
            foreach (var (a, b) in Edges)
                length = Math.Min(length, (positions[cells[8 * e + a]] - positions[cells[8 * e + b]]).Length);
        density = material.Density;
        speed = Math.Sqrt(material.Shear / material.Density);
        lambda = material.Lambda / material.Shear;
        Gravity = gravity * (length / (speed * speed));
        block = BlockSize.For(accelerator, nodes, 3);

        var shape = new Vec3<T>[elements * 64];
        var weight = new T[elements * 8];
        var rest = new T[elements];
        var mass = new double[nodes];
        for (var e = 0; e < elements; e++)
        {
            double volume = 0;
            for (var g = 0; g < 8; g++)
            {
                var at = Corner(g) * (1 / Math.Sqrt(3));
                var local = new Vector3D[8];
                var values = new double[8];
                Vector3D u = default, v = default, w = default;
                for (var a = 0; a < 8; a++)
                {
                    var s = Corner(a);
                    double x = 1 + s.X * at.X, y = 1 + s.Y * at.Y, z = 1 + s.Z * at.Z;
                    values[a] = x * y * z / 8;
                    local[a] = new(s.X * y * z / 8, s.Y * x * z / 8, s.Z * x * y / 8);
                    var p = positions[cells[8 * e + a]] * (1 / length);
                    u += p * local[a].X;
                    v += p * local[a].Y;
                    w += p * local[a].Z;
                }
                var det = Vector3D.Dot(u, Vector3D.Cross(v, w));
                if (det <= 0)
                    throw new ArgumentException($"要素 {e} が裏返っています。節点の順序を確かめてください。", nameof(cells));
                Vector3D i = Vector3D.Cross(v, w) * (1 / det), j = Vector3D.Cross(w, u) * (1 / det), k = Vector3D.Cross(u, v) * (1 / det);
                for (var a = 0; a < 8; a++)
                {
                    var grad = i * local[a].X + j * local[a].Y + k * local[a].Z;
                    shape[e * 64 + g * 8 + a] = new(TReal.From(grad.X), TReal.From(grad.Y), TReal.From(grad.Z));
                    mass[cells[8 * e + a]] += det * values[a];
                }
                weight[e * 8 + g] = TReal.From(det);
                volume += det;
            }
            rest[e] = TReal.From(volume);
        }
        var starts = new int[nodes + 1];
        foreach (var n in cells)
            starts[n + 1]++;
        for (var n = 0; n < nodes; n++)
            starts[n + 1] += starts[n];
        var corners = new int[cells.Length];
        var filled = (int[])starts.Clone();
        for (var c = 0; c < cells.Length; c++)
            corners[filled[cells[c]]++] = c;

        views = new()
        {
            Nodes = Upload(cells), Corners = Upload(corners), Starts = Upload(starts), Shape = Upload(shape), Weight = Upload(weight), Rest = Upload(rest),
            Mass = Upload([.. mass.Select(TReal.From)]),
            Origin = Upload(positions.Select(p => (p - domain.Low) * (1 / length)).Select(p => new Vec3<T>(TReal.From(p.X), TReal.From(p.Y), TReal.From(p.Z))).ToArray()),
        };
        displacement = Keep<Vec3<T>>(nodes);
        velocity = Hold(positions.Select(p => initial(p) * (1 / speed)).Select(v => new Vec3<T>(TReal.From(v.X), TReal.From(v.Y), TReal.From(v.Z))).ToArray()).Buffer;
        (middle, trial, force, residual, solution) = (Keep<Vec3<T>>(nodes), Keep<Vec3<T>>(nodes), Keep<Vec3<T>>(nodes), Keep<Vec3<T>>(nodes), Keep<Vec3<T>>(nodes));
        (direction, image, precondition) = (Keep<Vec3<T>>(nodes), Keep<Vec3<T>>(nodes), Keep<Vec3<T>>(nodes));
        (present, halfway, ahead) = (Keep<FemCorner<T>>(cells.Length), Keep<FemCorner<T>>(cells.Length), Keep<FemCorner<T>>(cells.Length));
        contributions = Keep<Vec3<T>>(cells.Length);
        (pressure, stiffness, strained, newer, edges) = (Keep<T>(elements), Keep<T>(elements), Keep<T>(elements), Keep<T>(elements), Keep<T>(elements));
        scalar = Keep<T>(elements);
        sums = Keep<T>((nodes + block - 1) / block);
        reduction = new(accelerator);

        measure = accelerator.LoadKernel<FemViews<T>, T, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, T, ArrayView<FemCorner<T>>, ArrayView<T>, ArrayView<T>>(MeasureKernel);
        gather = accelerator.LoadKernel<FemViews<T>, ArrayView<FemCorner<T>>, ArrayView<Vec3<T>>, Vec3<T>>(GatherKernel);
        pressed = accelerator.LoadKernel<FemViews<T>, T, ArrayView<T>, ArrayView<T>>(PressureKernel);
        stiffened = accelerator.LoadKernel<FemViews<T>, T, ArrayView<T>, ArrayView<T>>(StiffnessKernel);
        squeeze = accelerator.LoadKernel<FemViews<T>, ArrayView<FemCorner<T>>, ArrayView<T>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>>(SqueezeKernel);
        prepare = accelerator.LoadKernel<FemViews<T>, ArrayView<FemCorner<T>>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, FemStep<T>>(PrepareKernel);
        add = accelerator.LoadKernel<FemViews<T>, T, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>>(AddKernel);
        dot = accelerator.LoadKernel<int, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<T>>(DotKernel);
        blend = accelerator.LoadKernel<T, T, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>>(BlendKernel);
        spread = accelerator.LoadKernel<FemViews<T>, T, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>>(ApplyKernel);
        scale = accelerator.LoadKernel<ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>>(ScaleKernel);

        domainLow = domain.Low;
        var units = new ContinuumUnits(length, speed, density);
        source = obstacles;
        this.obstacles = new(accelerator, units, obstacles, domain.Low, domain.High - domain.Low) { Unbounded = true };
        contact ??= new();
        friction = Hold(this.obstacles.Contacts.Select(c => new FemFriction<T> { Static = TReal.From(c.StaticWith(contact)), Sliding = TReal.From(c.FrictionWith(contact)) }).DefaultIfEmpty().ToArray()).Buffer;
        external = Keep<Vec3<T>>(nodes);
        (contacts, wanted, changed) = (Keep<FemContact<T>>(nodes), Keep<Vec3<T>>(nodes), Keep<T>((nodes + block - 1) / block));
        detect = accelerator.LoadKernel<FemViews<T>, ArrayView<Obstacle<T>>, ArrayView<T>, int, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, T, ArrayView<FemContact<T>>>(DetectKernel);
        hold = accelerator.LoadKernel<ArrayView<FemContact<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>>(HoldKernel);
        filter = accelerator.LoadKernel<ArrayView<FemContact<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>>(FilterKernel);
        review = accelerator.LoadKernel<FemViews<T>, ArrayView<Obstacle<T>>, ArrayView<T>, int, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, T, ArrayView<FemContact<T>>, ArrayView<Vec3<T>>, ArrayView<T>>(ReviewKernel);
        finish = accelerator.LoadKernel<FemViews<T>, ArrayView<Obstacle<T>>, ArrayView<FemFriction<T>>, ArrayView<FemContact<T>>, ArrayView<Vec3<T>>, ArrayView<long>, int>(FinishKernel);

        // 始めの状態の力、圧力、要素の大きさ。
        Evaluate(displacement, velocity, 0, present, strained);
        pressed(elements, views, TReal.From(lambda), strained.View, pressure.View);
        gather(nodes, views, present.View, force.View, Down);
        Smallest();
    }

    private readonly IObstacles? source;
    private readonly Vector3D domainLow;
    private Vector3D Gravity { get; }
    private Vec3<T> Down => new(TReal.From(Gravity.X + extra.X), TReal.From(Gravity.Y + extra.Y), TReal.From(Gravity.Z + extra.Z));
    private Vector3D extra;

    /// <summary>重力に加えて、すべての節点に一様に加える加速度 [m/s²]。</summary>
    public Vector3D Push
    {
        set => extra = value * (length / (speed * speed));
    }

    /// <summary>摩擦で熱になったエネルギー [J]。</summary>
    public double Heat => obstacles.Heat;

    public double Time { get; private set; }
    public long Steps { get; private set; }
    /// <summary>陰解法の反復の合計。</summary>
    public long Iterations { get; private set; }
    /// <summary>次の1ステップの長さ [s]。</summary>
    public double TimeStep => Courant * edge * length / speed;

    /// <summary>時刻 time まで進める。</summary>
    public void RunUntil(double time)
    {
        // 残りを等分して進める。最後にだけ極端に短い刻みができると、食い込みを戻す速さが大きくなる。
        while (time - Time > 1e-9 * TimeStep)
            Step((time - Time) / Math.Ceiling((time - Time) / TimeStep - 1e-9));
    }

    /// <param name="alone">剛体も同じだけ進めるか。複数の網目で同じ剛体を共有する時は false にして、呼ぶ側が1回だけ進める。</param>
    public void Step(double seconds, bool alone = true)
    {
        obstacles.Send();
        var dt = seconds / (length / speed);
        var half = TReal.From(dt / 2);
        // 速度を半ステップ、今のずれの力と重力で進める。
        add(nodes, views, half, force.View, velocity.View);
        add(nodes, views, half, external.View, velocity.View);
        velocity.View.CopyTo(middle.View);
        // 中ほどの形で体積の力の向きを決め、圧力は前と後の平均にする。
        Evaluate(displacement, middle, dt / 2, halfway, scalar);
        Evaluate(displacement, middle, dt, ahead, newer);
        stiffened(elements, views, TReal.From(lambda), newer.View, stiffness.View);
        // residual = dt/2 Gᵀ (p 前 + p 後)/2、precondition = 対角の逆数
        prepare(nodes, views, halfway.View, pressure.View, newer.View, stiffness.View, residual.View, precondition.View, new() { Half = half, Quarter = TReal.From(dt * dt / 4), Lambda = TReal.From(lambda) });
        if (obstacles.Count == 0)
            Solve(dt);
        else
            SolveTouching(dt);
        blend(nodes, T.One, T.One, solution.View, middle.View);
        // 位置を中ほどの速度で進め、速度を後の時刻に直す。
        blend(nodes, TReal.From(dt), T.One, middle.View, displacement.View);
        blend(nodes, TReal.From(2), TReal.From(-1), middle.View, velocity.View);
        Evaluate(displacement, velocity, 0, present, strained);
        pressed(elements, views, TReal.From(lambda), strained.View, pressure.View);
        gather(nodes, views, present.View, force.View, Down);
        add(nodes, views, half, force.View, velocity.View);
        add(nodes, views, half, external.View, velocity.View);
        if (obstacles.Count > 0)
        {
            // 押し合う節点は相手へ向かう速度を残さず、摩擦をかけて、受けた力積を相手に返す。
            finish(nodes, views, obstacles.View, friction.View, contacts.View, velocity.View, obstacles.Sums, obstacles.Count);
            obstacles.React();
        }
        if (alone)
            source?.Advance(seconds);
        // 次の半ステップは、この時刻の速度から始める。
        Smallest();
        Time += seconds;
        Steps++;
    }

    /// <summary>位置 + ahead × 速度 の形で、力と体積を求める。</summary>
    private void Evaluate(MemoryBuffer1D<Vec3<T>, Stride1D.Dense> from, MemoryBuffer1D<Vec3<T>, Stride1D.Dense> moving, double time,
        MemoryBuffer1D<FemCorner<T>, Stride1D.Dense> corners, MemoryBuffer1D<T, Stride1D.Dense> volumes) =>
        measure(elements, views, T.One, from.View, moving.View, TReal.From(time), corners.View, volumes.View, edges.View);

    private void Smallest()
    {
        var found = reduction.Read(edges.View, elements, 1, 1, 1, largest: true)[0];
        edge = Math.Sqrt(-found);
        if (!(edge > 0) || !double.IsFinite(edge))
            throw new InvalidOperationException("網目がつぶれて、計算を続けられません。");
    }

    /// <summary>(M + dt²/4 Gᵀ D G) solution = residual を、対角で前処理した共役勾配法で解く。接触している節点の法線の向きは、解かずに決めた値にする。</summary>
    private void Solve(double dt, bool held = false)
    {
        var quarter = TReal.From(dt * dt / 4);
        if (held)
        {
            hold(nodes, contacts.View, middle.View, solution.View);
            Multiply(solution, quarter);
            blend(nodes, -T.One, T.One, image.View, residual.View);
            filter(nodes, contacts.View, residual.View, residual.View);
        }
        else
            solution.View.MemSetToZero();
        scale(nodes, precondition.View, residual.View, direction.View);
        if (held)
            filter(nodes, contacts.View, direction.View, direction.View);
        var rz = Dot(residual, direction);
        var goal = rz * 1e-10;
        for (var turn = 0; turn < MostIterations && rz > goal && rz > 1e-24; turn++)
        {
            Multiply(direction, quarter);
            if (held)
                filter(nodes, contacts.View, image.View, image.View);
            var curve = Dot(direction, image);
            if (!(curve > 0))
                break;
            var step = rz / curve;
            blend(nodes, TReal.From(step), T.One, direction.View, solution.View);
            blend(nodes, TReal.From(-step), T.One, image.View, residual.View);
            scale(nodes, precondition.View, residual.View, trial.View);
            if (held)
                filter(nodes, contacts.View, trial.View, trial.View);
            var next = Dot(residual, trial);
            blend(nodes, T.One, TReal.From(next / rz), trial.View, direction.View);
            rz = next;
            Iterations++;
        }
    }

    private void Multiply(MemoryBuffer1D<Vec3<T>, Stride1D.Dense> of, T quarter)
    {
        squeeze(elements, views, halfway.View, stiffness.View, of.View, contributions.View);
        spread(nodes, views, quarter, of.View, contributions.View, image.View);
    }

    /// <summary>
    /// 接触を含めて解く。触れそうな節点の法線の速度を固定して解き、相手が引っ張る向きになった節点は放し、新しく食い込む節点は加えて解き直す。
    /// </summary>
    private void SolveTouching(double dt)
    {
        detect(nodes, views, obstacles.View, obstacles.Samples, obstacles.Count, displacement.View, middle.View, TReal.From(dt), contacts.View);
        residual.View.CopyTo(wanted.View);
        for (var round = 0; ; round++)
        {
            wanted.View.CopyTo(residual.View);
            Solve(dt, held: true);
            // impulses = A·解 − 右辺。固定した節点で相手が与えた力積になる。
            Multiply(solution, TReal.From(dt * dt / 4));
            changed.View.MemSetToZero();
            review(nodes, views, obstacles.View, obstacles.Samples, obstacles.Count, displacement.View, middle.View, solution.View, image.View, TReal.From(dt), contacts.View, wanted.View, changed.View);
            if (round >= 3 || reduction.Read(changed.View, (nodes + block - 1) / block, 1, 1, 1)[0] == 0)
                break;
        }
    }

    private double Dot(MemoryBuffer1D<Vec3<T>, Stride1D.Dense> a, MemoryBuffer1D<Vec3<T>, Stride1D.Dense> b)
    {
        dot((nodes + block - 1) / block, block, a.View, b.View, sums.View);
        return reduction.Read(sums.View, (nodes + block - 1) / block, 1, 1, 1)[0];
    }

    /// <summary>節点の位置 [m]。</summary>
    public Vector3D[] Displacements() => [.. displacement.GetAsArray1D().Select(v => new Vector3D(TReal.ToDouble(v.X), TReal.ToDouble(v.Y), TReal.ToDouble(v.Z)) * length)];

    /// <summary>節点の速度を置き換える。ほかの網目との接触に使う。</summary>
    public void SetVelocities(IReadOnlyList<Vector3D> values) =>
        velocity.CopyFromCPU([.. values.Select(v => v * (1 / speed)).Select(v => new Vec3<T>(TReal.From(v.X), TReal.From(v.Y), TReal.From(v.Z)))]);

    /// <summary>節点の速度 [m/s]。</summary>
    public Vector3D[] Velocities() => [.. velocity.GetAsArray1D().Select(v => new Vector3D(TReal.ToDouble(v.X), TReal.ToDouble(v.Y), TReal.ToDouble(v.Z)) * speed)];

    /// <summary>節点に集めた質量 [kg]。</summary>
    public double[] Masses() => [.. views.Mass.GetAsArray().Select(m => TReal.ToDouble(m) * density * length * length * length)];

    /// <summary>運動エネルギーと弾性エネルギーの和 [J]。重力の位置のエネルギーは含まない。</summary>
    public double Energy()
    {
        var u = displacement.GetAsArray1D();
        var v = velocity.GetAsArray1D();
        var mass = views.Mass.GetAsArray();
        var cells = views.Nodes.GetAsArray();
        var shape = views.Shape.GetAsArray();
        var weight = views.Weight.GetAsArray();
        var rest = views.Rest.GetAsArray();
        double D(T x) => TReal.ToDouble(x);
        double total = 0;
        for (var n = 0; n < nodes; n++)
            total += D(mass[n]) * D(Vec3<T>.Dot(v[n], v[n])) / 2;
        for (var e = 0; e < elements; e++)
        {
            double change = 0;
            for (var g = 0; g < 8; g++)
            {
                var h = new Mat3<T>();
                for (var a = 0; a < 8; a++)
                    h += Mat3<T>.Outer(u[cells[8 * e + a]], shape[e * 64 + g * 8 + a]);
                var j1 = D(h.DeterminantMinusOne());
                var trace = D((h + h.Transposed() + h * h.Transposed()).M00 + (h + h.Transposed() + h * h.Transposed()).M11 + (h + h.Transposed() + h * h.Transposed()).M22);
                var w = D(weight[e * 8 + g]);
                total += (trace / 2 - Math.Log(1 + j1)) * w;
                change += j1 * w;
            }
            var volume = D(rest[e]);
            var x = change / volume;
            total += lambda * (x * (2 + x) / 4 - Math.Log(1 + x) / 2) * volume;
        }
        return total * density * speed * speed * length * length * length;
    }

    public void Dispose()
    {
        foreach (var buffer in owned)
            buffer.Dispose();
        reduction.Dispose();
    }

    private (ArrayView<TItem> View, MemoryBuffer1D<TItem, Stride1D.Dense> Buffer) Hold<TItem>(TItem[] values) where TItem : unmanaged
    {
        var buffer = accelerator.Allocate1D(values);
        owned.Add(buffer);
        return (buffer.View.AsContiguous(), buffer);
    }

    private ArrayView<TItem> Upload<TItem>(TItem[] values) where TItem : unmanaged => Hold(values).View;

    private MemoryBuffer1D<TItem, Stride1D.Dense> Keep<TItem>(long count) where TItem : unmanaged
    {
        var buffer = accelerator.AllocateZeroed<TItem>(count);
        buffer.MemSetToZero();
        owned.Add(buffer);
        return buffer;
    }

    private static readonly (int, int)[] Edges = [(0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4), (0, 4), (1, 5), (2, 6), (3, 7)];

    private static Vector3D Corner(int a) => new((a + 1) / 2 % 2 * 2 - 1, a / 2 % 2 * 2 - 1, a / 4 * 2 - 1);

    /// <summary>位置 + time × 速度 の形で、要素のずれの力、体積の勾配、体積の変化の割合（J − 1）、一番短い辺の長さの2乗の符号を変えた値を求める。</summary>
    private static void MeasureKernel(Index1D e, FemViews<T> views, T shear, ArrayView<Vec3<T>> from, ArrayView<Vec3<T>> moving, T time,
        ArrayView<FemCorner<T>> corners, ArrayView<T> volumes, ArrayView<T> edges)
    {
        var change = T.Zero;
        for (var a = 0; a < 8; a++)
            corners[8 * e + a] = new();
        for (var g = 0; g < 8; g++)
        {
            var h = new Mat3<T>();
            for (var a = 0; a < 8; a++)
            {
                var n = views.Nodes[8 * e + a];
                h += Mat3<T>.Outer(from[n] + moving[n] * time, views.Shape[e * 64 + g * 8 + a]);
            }
            var j1 = h.DeterminantMinusOne();
            var j = T.One + j1;
            var w = views.Weight[e * 8 + g];
            change += j1 * w;
            // F⁻ᵀ = 余因子 / J。F = I + H。
            var f = h.PlusDiagonal(T.One);
            var inverse = Cofactor(f) * (T.One / j);
            // μ (F − F⁻ᵀ) = μ F⁻ᵀ (Fᵀ F − I)。小さな変形で桁落ちしないように、H から作る。
            var strain = h + h.Transposed() + h.Transposed() * h;
            var piola = inverse * strain * shear;
            var volume = inverse * j;
            for (var a = 0; a < 8; a++)
            {
                var grad = views.Shape[e * 64 + g * 8 + a];
                var c = corners[8 * e + a];
                c.Force -= piola * grad * w;
                c.Gradient += volume * grad * w;
                corners[8 * e + a] = c;
            }
        }
        volumes[e] = change / views.Rest[e];
        var shortest = T.Zero;
        for (var k = 0; k < 12; k++)
        {
            // 下の面の4辺、上の面の4辺、縦の4辺。
            var a = k < 8 ? k / 4 * 4 + k % 4 : k - 8;
            var b = k < 8 ? k / 4 * 4 + (k + 1) % 4 : k - 4;
            int na = views.Nodes[8 * e + a], nb = views.Nodes[8 * e + b];
            var pa = views.Origin[na] + from[na] + moving[na] * time;
            var pb = views.Origin[nb] + from[nb] + moving[nb] * time;
            var d = pa - pb;
            var square = Vec3<T>.Dot(d, d);
            if (k == 0 || square < shortest)
                shortest = square;
        }
        edges[e] = -shortest;
    }

    private static Mat3<T> Cofactor(Mat3<T> m) => new()
    {
        M00 = m.M11 * m.M22 - m.M12 * m.M21, M01 = m.M12 * m.M20 - m.M10 * m.M22, M02 = m.M10 * m.M21 - m.M11 * m.M20,
        M10 = m.M02 * m.M21 - m.M01 * m.M22, M11 = m.M00 * m.M22 - m.M02 * m.M20, M12 = m.M01 * m.M20 - m.M00 * m.M21,
        M20 = m.M01 * m.M12 - m.M02 * m.M11, M21 = m.M02 * m.M10 - m.M00 * m.M12, M22 = m.M00 * m.M11 - m.M01 * m.M10,
    };

    /// <summary>体積の力の式。J − 1 = x の時の圧力 −λ/2 (J − 1/J)。</summary>
    private static T Pressure(T lambda, T x) => lambda * TReal.From(-0.5) * x * (TReal.From(2) + x) / (T.One + x);

    private static void PressureKernel(Index1D e, FemViews<T> views, T lambda, ArrayView<T> change, ArrayView<T> result) => result[e] = Pressure(lambda, change[e]);

    /// <summary>圧力が体積の変化に抗う強さ λ/2 (1 + 1/J²) を、要素の体積で割った値。</summary>
    private static void StiffnessKernel(Index1D e, FemViews<T> views, T lambda, ArrayView<T> change, ArrayView<T> result)
    {
        var j = T.One + change[e];
        result[e] = lambda * TReal.From(0.5) * (T.One + T.One / (j * j)) / views.Rest[e];
    }

    private static void GatherKernel(Index1D n, FemViews<T> views, ArrayView<FemCorner<T>> corners, ArrayView<Vec3<T>> force, Vec3<T> gravity)
    {
        var sum = gravity * views.Mass[n];
        for (var k = views.Starts[n]; k < views.Starts[n + 1]; k++)
            sum += corners[views.Corners[k]].Force;
        force[n] = sum;
    }

    /// <summary>右辺 dt/2 Gᵀ (p 前 + p 後)/2 と、対角の逆数。</summary>
    private static void PrepareKernel(Index1D n, FemViews<T> views, ArrayView<FemCorner<T>> corners, ArrayView<T> before, ArrayView<T> change, ArrayView<T> stiffness,
        ArrayView<Vec3<T>> residual, ArrayView<Vec3<T>> inverse, FemStep<T> step)
    {
        var sum = new Vec3<T>();
        var diagonal = new Vec3<T>(views.Mass[n], views.Mass[n], views.Mass[n]);
        for (var k = views.Starts[n]; k < views.Starts[n + 1]; k++)
        {
            var corner = views.Corners[k];
            var e = corner / 8;
            var g = corners[corner].Gradient;
            sum += g * ((before[e] + Pressure(step.Lambda, change[e])) * TReal.From(0.5));
            var weight = step.Quarter * stiffness[e];
            diagonal += new Vec3<T>(g.X * g.X * weight, g.Y * g.Y * weight, g.Z * g.Z * weight);
        }
        residual[n] = sum * step.Half;
        inverse[n] = new(T.One / diagonal.X, T.One / diagonal.Y, T.One / diagonal.Z);
    }

    private static void SqueezeKernel(Index1D e, FemViews<T> views, ArrayView<FemCorner<T>> corners, ArrayView<T> stiffness, ArrayView<Vec3<T>> direction, ArrayView<Vec3<T>> result)
    {
        var change = T.Zero;
        for (var a = 0; a < 8; a++)
            change += Vec3<T>.Dot(corners[8 * e + a].Gradient, direction[views.Nodes[8 * e + a]]);
        change *= stiffness[e];
        for (var a = 0; a < 8; a++)
            result[8 * e + a] = corners[8 * e + a].Gradient * change;
    }

    private static void ApplyKernel(Index1D n, FemViews<T> views, T quarter, ArrayView<Vec3<T>> direction, ArrayView<Vec3<T>> contributions, ArrayView<Vec3<T>> image)
    {
        var sum = new Vec3<T>();
        for (var k = views.Starts[n]; k < views.Starts[n + 1]; k++)
            sum += contributions[views.Corners[k]];
        image[n] = direction[n] * views.Mass[n] + sum * quarter;
    }

    private static void ScaleKernel(Index1D n, ArrayView<Vec3<T>> factor, ArrayView<Vec3<T>> from, ArrayView<Vec3<T>> to) =>
        to[n] = new(factor[n].X * from[n].X, factor[n].Y * from[n].Y, factor[n].Z * from[n].Z);

    private static void AddKernel(Index1D n, FemViews<T> views, T factor, ArrayView<Vec3<T>> force, ArrayView<Vec3<T>> velocity) =>
        velocity[n] += force[n] * (factor / views.Mass[n]);

    /// <summary>y = a x + b y。</summary>
    private static void BlendKernel(Index1D n, T a, T b, ArrayView<Vec3<T>> x, ArrayView<Vec3<T>> y) => y[n] = x[n] * a + y[n] * b;

    private static void DotKernel(Index1D block, int size, ArrayView<Vec3<T>> a, ArrayView<Vec3<T>> b, ArrayView<T> sums)
    {
        var sum = T.Zero;
        var end = IntrinsicMath.Min((block + 1) * size, a.IntLength);
        for (var i = block * size; i < end; i++)
            sum += Vec3<T>.Dot(a[i], b[i]);
        sums[block] = sum;
    }

    private static FemContact<T> Nearest(FemViews<T> views, ArrayView<Obstacle<T>> obstacles, ArrayView<T> samples, int count, Vec3<T> x, Vec3<T> moving, T dt)
    {
        var found = new FemContact<T>();
        var least = T.Zero;
        for (var o = 0; o < count; o++)
        {
            var solid = obstacles[o];
            var (distance, normal) = ObstacleDistance<T, TReal>.Look(solid, x, samples);
            var along = Vec3<T>.Dot(normal, solid.VelocityAt(x));
            var gap = distance + (Vec3<T>.Dot(normal, moving) - along) * dt;
            if (gap >= least)
                continue;
            least = gap;
            // 食い込んでいる分は、横波の速さの1割を上限に押し戻す。
            found = new() { Normal = normal, Arm = x - solid.Center, Target = along + T.Min(-distance / dt, TReal.From(0.1)), Held = o + 1 };
        }
        return found;
    }

    private static void DetectKernel(Index1D n, FemViews<T> views, ArrayView<Obstacle<T>> obstacles, ArrayView<T> samples, int count, ArrayView<Vec3<T>> displacement, ArrayView<Vec3<T>> moving, T dt, ArrayView<FemContact<T>> contacts)
    {
        var found = Nearest(views, obstacles, samples, count, views.Origin[n] + displacement[n], moving[n], dt);
        found.Sliding = contacts[n].Sliding;
        contacts[n] = found;
    }

    private static void HoldKernel(Index1D n, ArrayView<FemContact<T>> contacts, ArrayView<Vec3<T>> moving, ArrayView<Vec3<T>> solution)
    {
        var c = contacts[n];
        solution[n] = c.Held == 0 ? new() : c.Normal * (c.Target - Vec3<T>.Dot(c.Normal, moving[n]));
    }

    private static void FilterKernel(Index1D n, ArrayView<FemContact<T>> contacts, ArrayView<Vec3<T>> from, ArrayView<Vec3<T>> to)
    {
        var (c, v) = (contacts[n], from[n]);
        to[n] = c.Held == 0 ? v : v - c.Normal * Vec3<T>.Dot(c.Normal, v);
    }

    private static void ReviewKernel(Index1D n, FemViews<T> views, ArrayView<Obstacle<T>> obstacles, ArrayView<T> samples, int count, ArrayView<Vec3<T>> displacement,
        ArrayView<Vec3<T>> moving, ArrayView<Vec3<T>> solution, ArrayView<Vec3<T>> image, T dt, ArrayView<FemContact<T>> contacts, ArrayView<Vec3<T>> wanted, ArrayView<T> changed)
    {
        var c = contacts[n];
        if (c.Held != 0)
        {
            c.Push = Vec3<T>.Dot(c.Normal, image[n] - wanted[n]);
            if (c.Push < T.Zero)
            {
                c.Held = 0;
                changed[n / (int)((contacts.IntLength + changed.IntLength - 1) / changed.IntLength)] = T.One;
            }
            contacts[n] = c;
            return;
        }
        var found = Nearest(views, obstacles, samples, count, views.Origin[n] + displacement[n], moving[n] + solution[n], dt);
        if (found.Held == 0)
            return;
        found.Sliding = c.Sliding;
        contacts[n] = found;
        changed[n / (int)((contacts.IntLength + changed.IntLength - 1) / changed.IntLength)] = T.One;
    }

    /// <summary>相手へ向かう速度を消し、クーロンの摩擦をかけ、節点が受けた力積の逆を相手に加える。</summary>
    private static void FinishKernel(Index1D n, FemViews<T> views, ArrayView<Obstacle<T>> obstacles, ArrayView<FemFriction<T>> friction, ArrayView<FemContact<T>> contacts, ArrayView<Vec3<T>> velocity, ArrayView<long> sums, int count)
    {
        var c = contacts[n];
        if (c.Held == 0)
        {
            c.Sliding = 0;
            contacts[n] = c;
            return;
        }
        var o = c.Held - 1;
        var solid = obstacles[o];
        var mass = views.Mass[n];
        var relative = velocity[n] - solid.VelocityAt(solid.Center + c.Arm);
        var approach = T.Min(Vec3<T>.Dot(c.Normal, relative), T.Zero);
        // 中ほどの速度への力積の2倍が、1ステップで受けた力積。
        var normal = T.Max(c.Push, T.Zero) * TReal.From(2) - approach * mass;
        var slide = relative - c.Normal * Vec3<T>.Dot(c.Normal, relative);
        var need = TReal.Sqrt(Vec3<T>.Dot(slide, slide)) * mass;
        var pair = friction[solid.Id];
        var limit = (c.Sliding != 0 ? pair.Sliding : pair.Static) * normal;
        var drag = new Vec3<T>();
        c.Sliding = 0;
        if (need > T.Zero)
        {
            var share = T.One;
            if (need > limit)
            {
                share = pair.Sliding * normal / need;
                c.Sliding = 1;
            }
            drag = slide * (-share * mass);
            // 摩擦で減る運動エネルギーは熱になる。
            ObstacleBuffer<T, TReal>.AddHeat(sums, count, need * TReal.Sqrt(Vec3<T>.Dot(slide, slide)) * share * (T.One - share * TReal.From(0.5)));
        }
        velocity[n] += (c.Normal * (-approach * mass) + drag) * (T.One / mass);
        ObstacleBuffer<T, TReal>.Add(sums, o, c.Arm, (c.Normal * normal + drag) * -T.One);
        contacts[n] = c;
    }
}
