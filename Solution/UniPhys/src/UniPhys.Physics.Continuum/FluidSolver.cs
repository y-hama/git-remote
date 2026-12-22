using System.Numerics;
using ILGPU;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>1つの格子が持つ量。FluidSolver の単位で、格子の体積あたりで表す。</summary>
public struct FluidState<T> where T : unmanaged, INumber<T>
{
    /// <summary>密度の、基準との差。水のわずかな圧縮を FP32 の丸めで失わないよう、差で持つ。</summary>
    public T Excess;
    public Vec3<T> Momentum;
    /// <summary>全エネルギー。基準の状態を 0 とし、基準の圧力がする仕事を除く。</summary>
    public T Energy;
    /// <summary>密度 ×（A から体積の変化と回転を除いた行列 − I）。</summary>
    public Mat3<T> Strain;
    /// <summary>力の段の途中で、格子の流体が膨らんだ割合。段の始めでは 0。</summary>
    public T Swell;
}

/// <summary>密度で割った量。</summary>
/// <remarks>
/// ILGPU 1.5.3 は、入れ子を解いた並びが同じ構造体を同じ型とみなし、入れ子の位置を取り違えてカーネルの変換に失敗する。
/// 要素の数を FluidState と違えておく必要がある。
/// </remarks>
public struct FluidCell<T> where T : unmanaged, INumber<T>
{
    /// <summary>密度と、基準との差で表した圧力。</summary>
    public T Density, Pressure;
    /// <summary>縦波の速さ。</summary>
    public T Sound;
    /// <summary>内部エネルギー。ひずみの分を含まない。</summary>
    public T Heat;
    public Vec3<T> Velocity;
    public Mat3<T> Strain;
}

public struct FluidRules<T> where T : unmanaged, INumber<T>
{
    public int X, Y, Z;
    public FluidEdge EdgeX, EdgeY, EdgeZ;
    /// <summary>基準の密度、γ − 1、音速の2乗、横波の速さの2乗、粘性率。</summary>
    public T Rest, Gruneisen, SoundSpeed2, ShearSpeed2, Viscosity;
    public Vec3<T> Acceleration;

    public readonly int Index(int x, int y, int z) => (z * Y + y) * X + x;
    public readonly int Size(int axis) => axis == 0 ? X : axis == 1 ? Y : Z;
    public readonly FluidEdge Edge(int axis) => axis == 0 ? EdgeX : axis == 1 ? EdgeY : EdgeZ;
    public readonly bool IsFlat(int axis) => Size(axis) == 1 && Edge(axis) == FluidEdge.Periodic;
}

/// <summary>
/// 領域を満たす流体を、GPR（ニュートン極限）の方程式で解く。ひずみを短い時間 θ で緩和させると、粘性のある流体になる。
/// </summary>
/// <remarks>
/// GprSolver と同じく、1ステップを力の段（中点法）と移動の段（1方向ずつ）に分ける。違いは、圧力を状態方程式から求めることと、
/// 力の段でひずみを緩和させることだけである。緩和で減ったひずみのエネルギーは、全エネルギーを変えないので熱になる。
/// 自由表面と、他の物体との接触は扱わない。
/// </remarks>
public sealed class FluidSolver<T, TReal> : IFluidSolver where T : unmanaged, INumber<T> where TReal : struct, IReal<T>
{
    // CPU では呼び出しの手間が大きいため、格子をまとめて解く（GprSolver と同じ）。
    private const int CpuBlockSize = 256;
    private readonly Accelerator accelerator;
    private readonly int blockSize, blocks;
    private readonly FluidGrid grid;
    private readonly FluidMaterial material;
    private readonly ContinuumUnits units;
    private readonly FluidRules<T> rules;
    private readonly T step;
    private readonly MemoryBuffer1D<FluidCell<T>, Stride1D.Dense> cells;
    private readonly MemoryBuffer1D<Vec3<T>, Stride1D.Dense> faces;
    private readonly Action<Index1D, int, FluidRules<T>, ArrayView<FluidState<T>>, ArrayView<FluidCell<T>>> divide;
    private readonly Action<Index1D, int, FluidRules<T>, T, ArrayView<FluidCell<T>>, ArrayView<FluidState<T>>, ArrayView<FluidState<T>>, ArrayView<Vec3<T>>> push;
    private readonly Action<Index1D, int, FluidRules<T>, int, T, ArrayView<FluidCell<T>>, ArrayView<Vec3<T>>, ArrayView<FluidState<T>>, ArrayView<FluidState<T>>> advect;
    private MemoryBuffer1D<FluidState<T>, Stride1D.Dense> state, next;

    /// <param name="initial">位置ごとの、時刻0の状態。</param>
    /// <param name="acceleration">流体全体に働く一様な加速度（重力など）。</param>
    /// <param name="courant">基準の状態で最も速い波が1ステップに進む距離。格子の幅を1とする。</param>
    public FluidSolver(Accelerator accelerator, FluidGrid grid, FluidMaterial material, Func<Vector3D, FluidPoint> initial, Vector3D acceleration = default, double courant = 0.25)
    {
        this.accelerator = accelerator;
        this.grid = grid;
        this.material = material;
        blockSize = accelerator.AcceleratorType == AcceleratorType.CPU ? CpuBlockSize : 1;
        blocks = (grid.Cells + blockSize - 1) / blockSize;
        units = new(grid.CellSize, material.LongitudinalSpeed, material.Density);
        TimeStep = courant * units.Time;
        step = TReal.From(courant);
        var a = acceleration * (units.Time / units.Speed);
        rules = new()
        {
            X = grid.X, Y = grid.Y, Z = grid.Z, EdgeX = grid.EdgeX, EdgeY = grid.EdgeY, EdgeZ = grid.EdgeZ,
            Rest = T.One, Gruneisen = TReal.From(material.Gamma - 1), SoundSpeed2 = TReal.From(Math.Pow(material.SoundSpeed / units.Speed, 2)),
            ShearSpeed2 = TReal.From(Math.Pow(material.ShearSpeed / units.Speed, 2)), Viscosity = TReal.From(material.Viscosity / (units.Stress * units.Time)),
            Acceleration = ToReal(a),
        };
        state = accelerator.Allocate1D([.. Enumerable.Range(0, grid.Cells).Select(i => Start(initial(grid.Center(i))))]);
        next = accelerator.Allocate1D<FluidState<T>>(grid.Cells);
        cells = accelerator.Allocate1D<FluidCell<T>>(grid.Cells);
        faces = accelerator.Allocate1D<Vec3<T>>(grid.Cells);
        divide = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, FluidRules<T>, ArrayView<FluidState<T>>, ArrayView<FluidCell<T>>>(DivideBlock);
        push = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, FluidRules<T>, T, ArrayView<FluidCell<T>>, ArrayView<FluidState<T>>, ArrayView<FluidState<T>>, ArrayView<Vec3<T>>>(PushBlock);
        advect = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, FluidRules<T>, int, T, ArrayView<FluidCell<T>>, ArrayView<Vec3<T>>, ArrayView<FluidState<T>>, ArrayView<FluidState<T>>>(AdvectBlock);
    }

    public double TimeStep { get; }
    public double Time => Steps * TimeStep;
    public long Steps { get; private set; }

    public void Step(int count = 1)
    {
        for (var n = 0; n < count; n++)
        {
            // 力による変化を中点法で求める。
            divide(blocks, blockSize, rules, state.View, cells.View);
            push(blocks, blockSize, rules, step * TReal.From(0.5), cells.View, state.View, next.View, faces.View);
            divide(blocks, blockSize, rules, next.View, cells.View);
            push(blocks, blockSize, rules, step, cells.View, state.View, next.View, faces.View);
            (state, next) = (next, state);
            // 流体を1方向ずつ動かす。順番をステップごとに逆にして、偏りを打ち消す。
            for (var k = 0; k < 3; k++)
            {
                var axis = Steps % 2 == 0 ? k : 2 - k;
                if (rules.IsFlat(axis))
                    continue;
                divide(blocks, blockSize, rules, state.View, cells.View);
                advect(blocks, blockSize, rules, axis, step, cells.View, faces.View, state.View, next.View);
                (state, next) = (next, state);
            }
            Steps++;
        }
        accelerator.Synchronize();
    }

    /// <summary>格子ごとの状態。</summary>
    public FluidPoint[] Read()
    {
        divide(blocks, blockSize, rules, state.View, cells.View);
        return [.. cells.GetAsArray1D().Select(c => new FluidPoint(TReal.ToDouble(c.Density) * units.Density, TReal.ToDouble(c.Pressure) * units.Stress, ToVector(c.Velocity) * units.Speed))];
    }

    public IEnumerable<MaterialSample> Samples() => Read().Select((p, i) =>
        new MaterialSample(0, p.Density * Math.Pow(grid.CellSize, 3), Math.Pow(grid.CellSize, 3), grid.Center(i), p.Velocity));

    public ConservedTotals[] Totals()
    {
        var sum = new ConservedTotals();
        var values = state.GetAsArray1D();
        for (var i = 0; i < values.Length; i++)
        {
            var mass = (1 + TReal.ToDouble(values[i].Excess)) * units.Mass;
            var momentum = ToVector(values[i].Momentum) * (units.Mass * units.Speed);
            var kinetic = Vector3D.Dot(momentum, momentum) / (2 * mass);
            sum += new ConservedTotals(mass, momentum, Vector3D.Cross(grid.Center(i), momentum), kinetic, TReal.ToDouble(values[i].Energy) * units.Mass * units.Speed * units.Speed - kinetic);
        }
        return [sum];
    }

    public void Dispose()
    {
        state.Dispose();
        next.Dispose();
        cells.Dispose();
        faces.Dispose();
    }

    private FluidState<T> Start(FluidPoint p)
    {
        var (excess, pressure, v) = (p.Density / units.Density - 1, p.Pressure / units.Stress, p.Velocity * (1 / units.Speed));
        var heat = (pressure - Math.Pow(material.SoundSpeed / units.Speed, 2) * excess) / (material.Gamma - 1);
        return new() { Excess = TReal.From(excess), Momentum = ToReal(v * (1 + excess)), Energy = TReal.From(heat + (1 + excess) * Vector3D.Dot(v, v) / 2) };
    }

    private static Vec3<T> ToReal(Vector3D v) => new(TReal.From(v.X), TReal.From(v.Y), TReal.From(v.Z));
    private static Vector3D ToVector(Vec3<T> v) => new(TReal.ToDouble(v.X), TReal.ToDouble(v.Y), TReal.ToDouble(v.Z));

    private static void DivideBlock(Index1D block, int size, FluidRules<T> rules, ArrayView<FluidState<T>> states, ArrayView<FluidCell<T>> cells)
    {
        var end = IntrinsicMath.Min((block + 1) * size, cells.IntLength);
        for (var i = block * size; i < end; i++)
            cells[i] = Divide(states[i], rules);
    }

    private static FluidCell<T> Divide(FluidState<T> q, FluidRules<T> rules)
    {
        var inverse = T.One / (rules.Rest + q.Excess);
        var volume = T.One / (T.One + q.Swell);
        var (density, velocity, strain) = ((rules.Rest + q.Excess) * volume, q.Momentum * inverse, q.Strain * inverse);
        var heat = q.Energy * inverse - Vec3<T>.Dot(velocity, velocity) * TReal.From(0.5) - StrainEnergy(strain, rules);
        // 状態方程式を基準の状態との差で書くと p = (γ − 1) ρ e + c² (ρ − ρ₀) になり、大きな P∞ どうしの引き算が要らない。
        var excess = (q.Excess - rules.Rest * q.Swell) * volume;
        var pressure = rules.Gruneisen * density * heat + rules.SoundSpeed2 * excess;
        var sound2 = T.Max(T.Zero, (rules.Gruneisen + T.One) * pressure + rules.Rest * rules.SoundSpeed2) / density;
        return new()
        {
            Density = density, Pressure = pressure, Sound = TReal.Sqrt(sound2 + rules.ShearSpeed2 * TReal.From(4.0 / 3)), Heat = heat, Velocity = velocity, Strain = strain,
        };
    }

    private static void PushBlock(Index1D block, int size, FluidRules<T> rules, T dt, ArrayView<FluidCell<T>> cells, ArrayView<FluidState<T>> from, ArrayView<FluidState<T>> to, ArrayView<Vec3<T>> faces)
    {
        var end = IntrinsicMath.Min((block + 1) * size, cells.IntLength);
        for (var i = block * size; i < end; i++)
            PushKernel(i, rules, dt, cells, from, to, faces);
    }

    /// <summary>cells の値から応力を求め、from に dt の分だけ力とひずみを加えて to に書く。</summary>
    private static void PushKernel(int index, FluidRules<T> rules, T dt, ArrayView<FluidCell<T>> cells, ArrayView<FluidState<T>> from, ArrayView<FluidState<T>> to, ArrayView<Vec3<T>> faces)
    {
        int x = index % rules.X, y = index / rules.X % rules.Y, z = index / (rules.X * rules.Y);
        Vec3<T> force = new();
        var power = T.Zero;
        var gradient = new Mat3<T>();
        T faceX = T.Zero, faceY = T.Zero, faceZ = T.Zero;
        for (var axis = 0; axis < 3; axis++)
        {
            // 1格子だけで反対側とつながる方向には、何も変化しない。
            if (rules.IsFlat(axis))
                continue;
            var (below, vBelow) = Face(cells, rules, x, y, z, axis, 0);
            var (above, vAbove) = Face(cells, rules, x, y, z, axis, 1);
            force += above - below;
            power += Vec3<T>.Dot(above, vAbove) - Vec3<T>.Dot(below, vBelow);
            gradient += Mat3<T>.Outer(vAbove - vBelow, Unit(axis));
            if (axis == 0) faceX = vBelow.X;
            else if (axis == 1) faceY = vBelow.Y;
            else faceZ = vBelow.Z;
        }
        faces[index] = new(faceX, faceY, faceZ);
        to[index] = Pushed(from[index], cells[index], force, power, gradient, dt, rules);
    }

    /// <summary>面から受ける力 force と仕事率 power を、一様な加速度と合わせて dt の間だけ受けた後の状態。</summary>
    private static FluidState<T> Pushed(FluidState<T> q, FluidCell<T> c, Vec3<T> force, T power, Mat3<T> gradient, T dt, FluidRules<T> rules)
    {
        var density = rules.Rest + q.Excess;
        var weight = rules.Acceleration * density;
        force += weight;
        power += Vec3<T>.Dot(weight, c.Velocity);
        q.Momentum += force * dt;
        q.Energy += power * dt;
        q.Swell = gradient.Trace() * dt;
        q.Strain = Relaxed(c, q.Strain * (T.One / density), gradient, dt, rules) * density;
        return q;
    }

    /// <summary>
    /// dt の後のひずみ。DA/Dt = −A ∇v − (A − I) / θ のうち、体積を変えない部分を解く。
    /// </summary>
    /// <remarks>θ が dt よりずっと短くても、つり合った値（応力 = 粘性率 × 速度の勾配）になるよう、緩和を陰的に解く。</remarks>
    private static Mat3<T> Relaxed(FluidCell<T> c, Mat3<T> strain, Mat3<T> gradient, T dt, FluidRules<T> rules)
    {
        if (rules.Viscosity == T.Zero)
            return new();
        var ratio = dt * c.Density * rules.ShearSpeed2 / rules.Viscosity;
        var half = TReal.From(0.5);
        // exp(−ratio) と、その平均の、2次の近似。
        var scale = T.One / (T.One + ratio + ratio * ratio * half);
        gradient = gradient.PlusDiagonal(gradient.Trace() * TReal.From(-1.0 / 3));
        var a = Unrotated(strain * scale + (gradient + strain * gradient) * (-dt * (T.One + ratio * half) * scale));
        return a.PlusDiagonal(a.DeterminantMinusOne() * TReal.From(-1.0 / 3));
    }

    /// <summary>A から回転を除く（GprSolver と同じ）。</summary>
    private static Mat3<T> Unrotated(Mat3<T> a)
    {
        var quarter = TReal.From(-0.25);
        T x = (a.M21 - a.M12) * quarter, y = (a.M02 - a.M20) * quarter, z = (a.M10 - a.M01) * quarter;
        var skew = new Mat3<T> { M01 = -z, M02 = y, M10 = z, M12 = -x, M20 = -y, M21 = x };
        var turn = (skew + skew * skew) * (TReal.From(2) / (T.One + x * x + y * y + z * z));
        return a + turn + turn * a;
    }

    /// <summary>F Fᵀ の、体積を変えない部分から I を引いた行列（偏差）。F = A⁻¹。</summary>
    private static Mat3<T> Stretch(Mat3<T> a)
    {
        // 流体のひずみは小さいので、逆行列は2次まで展開すれば足りる。
        var s = a * a + a * -T.One;
        var b = s + s.Transposed() + s * s.Transposed();
        return b.PlusDiagonal(b.Trace() * TReal.From(-1.0 / 3));
    }

    /// <summary>ひずみのエネルギー cs²/4 · |dev F Fᵀ|²（質量あたり）。小さなひずみでは Neo-Hookean と同じになる。</summary>
    private static T StrainEnergy(Mat3<T> a, FluidRules<T> rules)
    {
        var b = Stretch(a);
        return (b * b).Trace() * rules.ShearSpeed2 * TReal.From(0.25);
    }

    /// <summary>格子 (x, y, z) の axis に垂直な面のうち、下側（side = 0）か上側（side = 1）の面にかかる力と、面の速度。</summary>
    private static (Vec3<T> Traction, Vec3<T> Velocity) Face(ArrayView<FluidCell<T>> cells, FluidRules<T> rules, int x, int y, int z, int axis, int side)
    {
        var half = TReal.From(0.5);
        var (inner, outer) = (Neighbor(rules, x, y, z, axis, side - 1), Neighbor(rules, x, y, z, axis, side));
        if (inner < 0 || outer < 0)
        {
            var up = inner < 0;
            return (Wall(Extrapolate(cells, rules, x, y, z, axis, 0, up ? -half : half), axis, up, rules), new());
        }
        return Between(Extrapolate(cells, rules, x, y, z, axis, side - 1, half), Extrapolate(cells, rules, x, y, z, axis, side, -half), axis, rules);
    }

    /// <summary>壁にかかる力。壁は動かないので、壁の位置での流体の速度を 0 に引き戻す力が加わる。</summary>
    /// <param name="up">流体が壁の上側にあるか。</param>
    private static Vec3<T> Wall(FluidCell<T> c, int axis, bool up, FluidRules<T> rules) =>
        Traction(c, axis, rules) + Resistance(c, c, c.Velocity * TReal.From(up ? 2 : -2), axis, rules);

    /// <summary>2つの格子の間の面にかかる力と、面の速度。</summary>
    private static (Vec3<T> Traction, Vec3<T> Velocity) Between(FluidCell<T> l, FluidCell<T> r, int axis, FluidRules<T> rules)
    {
        var half = TReal.From(0.5);
        return ((Traction(l, axis, rules) + Traction(r, axis, rules)) * half + Resistance(l, r, r.Velocity - l.Velocity, axis, rules), (l.Velocity + r.Velocity) * half);
    }

    /// <summary>応力のうち、axis に垂直な面にかかる力。</summary>
    private static Vec3<T> Traction(FluidCell<T> c, int axis, FluidRules<T> rules) =>
        Stretch(c.Strain) * Unit(axis) * (c.Density * rules.ShearSpeed2) - Unit(axis) * c.Pressure;

    /// <summary>速度の差 jump を打ち消す力（リーマン問題の解）。衝撃波では、強さに応じて音速より速く伝わる分を足す。</summary>
    private static Vec3<T> Resistance(FluidCell<T> l, FluidCell<T> r, Vec3<T> jump, int axis, FluidRules<T> rules)
    {
        var half = TReal.From(0.5);
        var normal = Component(jump, axis);
        var density = (l.Density + r.Density) * half;
        var shock = T.Max(T.Zero, -normal) * (rules.Gruneisen + TReal.From(2)) * half;
        var across = density * TReal.Sqrt(rules.ShearSpeed2);
        var along = density * ((l.Sound + r.Sound) * half + shock);
        return (jump * across + Unit(axis) * (normal * (along - across))) * half;
    }

    private static void AdvectBlock(Index1D block, int size, FluidRules<T> rules, int axis, T dt, ArrayView<FluidCell<T>> cells, ArrayView<Vec3<T>> faces, ArrayView<FluidState<T>> from, ArrayView<FluidState<T>> to)
    {
        var end = IntrinsicMath.Min((block + 1) * size, cells.IntLength);
        for (var i = block * size; i < end; i++)
        {
            int x = i % rules.X, y = i / rules.X % rules.Y, z = i / (rules.X * rules.Y);
            to[i] = Moved(from[i], Passing(cells, faces, rules, x, y, z, axis, 0, dt), Passing(cells, faces, rules, x, y, z, axis, 1, dt));
        }
    }

    private static FluidState<T> Moved(FluidState<T> q, FluidState<T> enter, FluidState<T> leave) => new()
    {
        Excess = q.Excess + enter.Excess - leave.Excess, Momentum = q.Momentum + enter.Momentum - leave.Momentum,
        Energy = q.Energy + enter.Energy - leave.Energy, Strain = q.Strain + enter.Strain + leave.Strain * -T.One,
    };

    /// <summary>下側（side = 0）か上側（side = 1）の面を、1ステップで上向きに通る量。</summary>
    private static FluidState<T> Passing(ArrayView<FluidCell<T>> cells, ArrayView<Vec3<T>> faces, FluidRules<T> rules, int x, int y, int z, int axis, int side, T dt)
    {
        var speed = FaceSpeed(faces, rules, x, y, z, axis, side);
        if (speed == T.Zero)
            return new();
        // 流れの上流側の格子は、このステップの間に伸び縮みする。通り抜けるのは、伸び縮みした後の流体である。
        var source = speed > T.Zero ? side - 1 : side;
        var width = T.One + (FaceSpeed(faces, rules, x, y, z, axis, source + 1) - FaceSpeed(faces, rules, x, y, z, axis, source)) * dt;
        var shift = (T.One - T.Abs(speed) * dt / width) * TReal.From(0.5);
        return Times(Extrapolate(cells, rules, x, y, z, axis, source, speed > T.Zero ? shift : -shift), speed * dt / width, rules);
    }

    /// <summary>c の状態の流体が、体積 volume だけ持つ量。</summary>
    private static FluidState<T> Times(FluidCell<T> c, T volume, FluidRules<T> rules)
    {
        var mass = c.Density * volume;
        return new()
        {
            Excess = mass, Momentum = c.Velocity * mass, Strain = c.Strain * mass,
            Energy = (c.Heat + Vec3<T>.Dot(c.Velocity, c.Velocity) * TReal.From(0.5) + StrainEnergy(c.Strain, rules)) * mass,
        };
    }

    /// <summary>axis の方向に offset だけ離れた格子の、下側の面の速度。壁では 0。</summary>
    private static T FaceSpeed(ArrayView<Vec3<T>> faces, FluidRules<T> rules, int x, int y, int z, int axis, int offset)
    {
        var at = Neighbor(rules, x, y, z, axis, offset);
        return at < 0 ? T.Zero : Component(faces[at], axis);
    }

    /// <summary>axis の方向に offset だけ離れた格子の番号。壁の向こうは −1。</summary>
    private static int Neighbor(FluidRules<T> rules, int x, int y, int z, int axis, int offset)
    {
        int at = (axis == 0 ? x : axis == 1 ? y : z) + offset, size = rules.Size(axis);
        if (rules.Edge(axis) == FluidEdge.Periodic)
            // 1格子だけの方向でも、2つ先の隣が範囲に入るようにする。
            at = (at + 2 * size) % size;
        if (at < 0 || at >= size)
            return -1;
        return axis == 0 ? rules.Index(at, y, z) : axis == 1 ? rules.Index(x, at, z) : rules.Index(x, y, at);
    }

    /// <summary>axis の方向に offset だけ離れた格子の中の分布を両隣から決め、中心から shift だけ離れた位置での値を求める。</summary>
    private static FluidCell<T> Extrapolate(ArrayView<FluidCell<T>> cells, FluidRules<T> rules, int x, int y, int z, int axis, int offset, T shift)
    {
        var c = cells[Neighbor(rules, x, y, z, axis, offset)];
        var (below, above) = (Neighbor(rules, x, y, z, axis, offset - 1), Neighbor(rules, x, y, z, axis, offset + 1));
        if (below < 0 && above < 0)
            return c;
        // 壁の隣では、内側の傾きをそのまま延ばす。
        if (below < 0)
            return Sloped(c, Difference(c, cells[above]), Difference(c, cells[above]), shift);
        if (above < 0)
            return Sloped(c, Difference(cells[below], c), Difference(cells[below], c), shift);
        return Sloped(c, Difference(cells[below], c), Difference(c, cells[above]), shift);
    }

    private static FluidCell<T> Sloped(FluidCell<T> c, FluidCell<T> l, FluidCell<T> r, T shift)
    {
        c.Density += Smooth(l.Density, r.Density) * shift;
        c.Pressure += Smooth(l.Pressure, r.Pressure) * shift;
        c.Sound += Smooth(l.Sound, r.Sound) * shift;
        c.Heat += Smooth(l.Heat, r.Heat) * shift;
        c.Velocity += new Vec3<T>(Smooth(l.Velocity.X, r.Velocity.X), Smooth(l.Velocity.Y, r.Velocity.Y), Smooth(l.Velocity.Z, r.Velocity.Z)) * shift;
        var (p, q) = (l.Strain, r.Strain);
        c.Strain += new Mat3<T>
        {
            M00 = Smooth(p.M00, q.M00), M01 = Smooth(p.M01, q.M01), M02 = Smooth(p.M02, q.M02),
            M10 = Smooth(p.M10, q.M10), M11 = Smooth(p.M11, q.M11), M12 = Smooth(p.M12, q.M12),
            M20 = Smooth(p.M20, q.M20), M21 = Smooth(p.M21, q.M21), M22 = Smooth(p.M22, q.M22),
        } * shift;
        return c;
    }

    private static FluidCell<T> Difference(FluidCell<T> l, FluidCell<T> r) => new()
    {
        Density = r.Density - l.Density, Pressure = r.Pressure - l.Pressure, Sound = r.Sound - l.Sound, Heat = r.Heat - l.Heat, Velocity = r.Velocity - l.Velocity, Strain = r.Strain + l.Strain * -T.One,
    };

    /// <summary>両隣との差から決める傾き（GprSolver と同じ）。</summary>
    private static T Smooth(T l, T r)
    {
        var small = TReal.From(1e-3);
        var (l2, r2) = (l * l, r * r);
        return ((r2 + small) * l + (l2 + small) * r) / (l2 + r2 + small + small);
    }

    private static Vec3<T> Unit(int axis) => new(axis == 0 ? T.One : T.Zero, axis == 1 ? T.One : T.Zero, axis == 2 ? T.One : T.Zero);
    private static T Component(Vec3<T> v, int axis) => axis == 0 ? v.X : axis == 1 ? v.Y : v.Z;
}
