using ILGPU;
using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>
/// 体積の変化に抗う圧力を、陰的に解く（圧力の増分の式）。ゴムのようにほとんど縮まない材料では、圧力の波が横波の何倍も速いので、
/// 陽的に解く分（応力の偏差と、今の圧力）の速さで時間の刻みを決められる。
/// </summary>
/// <remarks>
/// 陽的に求めた後の速度 u* から、格子ごとの圧力の増分 δp を
/// Fill/(K dt²) δp − ∇·(∇δp/ρ) = −(流れ出る量)/dt で解き、面と格子の速度を −dt ∇δp/ρ だけ直す。
/// 体積は、直した面の速度の流れ出る量から求め、物を運ぶ面の速度にも同じ値を使う。表面では δp = 0。
/// 圧力の波は、時間に1次の精度で減衰する（刻みより細かい振動は再現しない）。
/// </remarks>
public sealed partial class GprSolver<T, TReal>
{
    /// <summary>圧力を除いた、ずれの分だけの縦波の速さ。</summary>
    private static double Explicit(ElasticMaterial k) => Math.Sqrt(4.0 / 3) * k.ShearSpeed;

    private sealed class Pressure
    {
        public required MemoryBuffer1D<T, Stride1D.Dense> P, R, Z, D, Q, Diagonal, Volume, Partial;
        public required MemoryBuffer1D<Vec3<T>, Stride1D.Dense> Lower, Flow;
        public required Action<Index1D, int, GprGrid, T, ArrayView<GprMaterial<T>>, ArrayView<GprCell<T>>, ArrayView<GprState<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<T>, ArrayView<T>> Assemble;
        public required Action<Index1D, int, GprGrid, ArrayView<Vec3<T>>, ArrayView<T>, ArrayView<T>, ArrayView<T>> Apply;
        public required Action<Index1D, int, T, ArrayView<T>, ArrayView<T>> Add;
        public required Action<Index1D, int, T, ArrayView<T>, ArrayView<T>> Scale;
        public required Action<Index1D, int, ArrayView<T>, ArrayView<T>, ArrayView<T>> Divide, Dot;
        public required Action<Index1D, int, GprGrid, T, ArrayView<GprMaterial<T>>, ArrayView<GprCell<T>>, ArrayView<T>, ArrayView<Vec3<T>>, ArrayView<T>, ArrayView<GprLoad<T>>, ArrayView<GprState<T>>> Correct;
        public required Action<Index1D, int, ArrayView<T>, ArrayView<GprCell<T>>> Keep;
        public required Action<Index1D, int, ArrayView<GprCell<T>>, ArrayView<T>> Note;
    }

    private Pressure? pressure;
    /// <summary>直近のステップの、圧力の反復の回数。</summary>
    public int PressureIterations { get; private set; }

    private void Prepare()
    {
        var n = (int)state.Length;
        MemoryBuffer1D<T, Stride1D.Dense> New(int length) => accelerator.Allocate1D(new T[length]);
        pressure = new()
        {
            P = New(n), R = New(n), Z = New(n), D = New(n), Q = New(n), Diagonal = New(n), Volume = New(n), Partial = New((n + blockSize - 1) / blockSize),
            Lower = accelerator.Allocate1D(new Vec3<T>[n]), Flow = accelerator.Allocate1D(new Vec3<T>[n]),
            Assemble = accelerator.LoadKernel<int, GprGrid, T, ArrayView<GprMaterial<T>>, ArrayView<GprCell<T>>, ArrayView<GprState<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<T>, ArrayView<T>>(AssembleBlock),
            Apply = accelerator.LoadKernel<int, GprGrid, ArrayView<Vec3<T>>, ArrayView<T>, ArrayView<T>, ArrayView<T>>(MatrixBlock),
            Add = accelerator.LoadKernel<int, T, ArrayView<T>, ArrayView<T>>(AddBlock),
            Scale = accelerator.LoadKernel<int, T, ArrayView<T>, ArrayView<T>>(ScaleBlock),
            Divide = accelerator.LoadKernel<int, ArrayView<T>, ArrayView<T>, ArrayView<T>>(QuotientBlock),
            Dot = accelerator.LoadKernel<int, ArrayView<T>, ArrayView<T>, ArrayView<T>>(DotBlock),
            Correct = accelerator.LoadKernel<int, GprGrid, T, ArrayView<GprMaterial<T>>, ArrayView<GprCell<T>>, ArrayView<T>, ArrayView<Vec3<T>>, ArrayView<T>, ArrayView<GprLoad<T>>, ArrayView<GprState<T>>>(CorrectBlock),
            Keep = accelerator.LoadKernel<int, ArrayView<T>, ArrayView<GprCell<T>>>(KeepBlock),
            Note = accelerator.LoadKernel<int, ArrayView<GprCell<T>>, ArrayView<T>>(NoteBlock),
        };
    }

    /// <summary>ステップの初めの体積を覚える。</summary>
    private void Note(int blocks) => pressure!.Note(blocks, blockSize, cells.View, pressure.Volume.View);

    /// <summary>予測の半ステップの値でも、圧力はステップの初めの体積から求める。</summary>
    private void KeepVolume(int blocks) => pressure!.Keep(blocks, blockSize, pressure.Volume.View, cells.View);

    private double Dot(ArrayView<T> a, ArrayView<T> b)
    {
        var p = pressure!;
        var blocks = (int)p.Partial.Length;
        p.Dot(blocks, blockSize, a, b, p.Partial.View);
        accelerator.Synchronize();
        var sum = 0.0;
        foreach (var v in p.Partial.GetAsArray1D())
            sum += TReal.ToDouble(v);
        return sum;
    }

    private void Press(int blocks, T dt)
    {
        var p = pressure!;
        // 右辺を R に、行列の対角と結び付きを Diagonal と Lower に作る。Flow は、直す前の面の速度。
        p.Assemble(blocks, blockSize, grid, dt, materials.View, cells.View, stage.View, p.Flow.View, p.Lower.View, p.Diagonal.View, p.R.View);
        p.P.MemSetToZero();
        p.Divide(blocks, blockSize, p.R.View, p.Diagonal.View, p.Z.View);
        p.D.View.CopyFrom(p.Z.View);
        var rz = Dot(p.R.View, p.Z.View);
        var goal = rz * 1e-6;
        var k = 0;
        for (; k < 500 && rz > goal && rz > 0; k++)
        {
            p.Apply(blocks, blockSize, grid, p.Lower.View, p.Diagonal.View, p.D.View, p.Q.View);
            var curve = Dot(p.D.View, p.Q.View);
            if (!(curve > 0))
                break;
            var move = TReal.From(rz / curve);
            p.Add(blocks, blockSize, move, p.D.View, p.P.View);
            p.Add(blocks, blockSize, -move, p.Q.View, p.R.View);
            p.Divide(blocks, blockSize, p.R.View, p.Diagonal.View, p.Z.View);
            var next = Dot(p.R.View, p.Z.View);
            p.Scale(blocks, blockSize, TReal.From(next / rz), p.Z.View, p.D.View);
            rz = next;
        }
        PressureIterations = k;
        p.Correct(blocks, blockSize, grid, dt, materials.View, cells.View, p.P.View, p.Flow.View, p.Volume.View, loads.View, stage.View);
        accelerator.Synchronize();
    }

    // ---- カーネル ----

    private static void NoteBlock(Index1D block, int size, ArrayView<GprCell<T>> cells, ArrayView<T> volume)
    {
        var end = IntrinsicMath.Min((block + 1) * size, cells.IntLength);
        for (var i = block * size; i < end; i++)
            volume[i] = cells[i].Mass > T.Zero ? cells[i].Distortion.DeterminantMinusOne() : T.Zero;
    }

    private static void KeepBlock(Index1D block, int size, ArrayView<T> volume, ArrayView<GprCell<T>> cells)
    {
        var end = IntrinsicMath.Min((block + 1) * size, cells.IntLength);
        for (var i = block * size; i < end; i++)
            if (cells[i].Mass > T.Zero)
                cells[i].Distortion = WithVolume(cells[i].Distortion, volume[i]);
    }

    /// <summary>I + a を、det(I + a) − 1 が volume になるように、同じ割合で伸び縮みさせる（差が小さいので1次の式で足りる）。</summary>
    private static Mat3<T> WithVolume(Mat3<T> a, T volume)
    {
        var now = a.DeterminantMinusOne();
        var stretch = (volume - now) / (TReal.From(3) * (T.One + now));
        return (a * (T.One + stretch)).PlusDiagonal(stretch);
    }

    /// <summary>格子 (x, y, z) と axis の side の側の隣の間の、圧力の差と、両側の格子の中心の勾配の平均の差。軸の正の向き。</summary>
    private static T Ripple(ArrayView<GprCell<T>> cells, GprGrid grid, int x, int y, int z, int axis, int side, GprMaterial<T> material)
    {
        int low = side < 0 ? -1 : 0, high = low + 1;
        T a = T.Zero, b = T.Zero, c = T.Zero, d = T.Zero;
        for (var k = 0; k < 4; k++)
        {
            var cell = Read(cells, grid, x, y, z, axis, low - 1 + k);
            // 4つの格子のどれかに物が少なければ、勾配が求まらないので、足さない。
            if (cell.Fill < TReal.From(0.99))
                return T.Zero;
            var pressure = ElasticLaw.Pressure<T, TReal>(cell.Distortion, material);
            if (k == 0) a = pressure;
            else if (k == 1) b = pressure;
            else if (k == 2) c = pressure;
            else d = pressure;
        }
        return c - b - (c - a + d - b) * TReal.From(0.25);
    }

    /// <summary>面を挟む2つの格子の、密度の逆数 × 面の開き。</summary>
    private static T Coupling(GprCell<T> below, GprCell<T> own, int axis, T density) => Aperture(below, own, axis) / density;

    private static void AssembleBlock(Index1D block, int size, GprGrid grid, T dt, ArrayView<GprMaterial<T>> materials, ArrayView<GprCell<T>> all, ArrayView<GprState<T>> states, ArrayView<Vec3<T>> flow, ArrayView<Vec3<T>> lower, ArrayView<T> diagonal, ArrayView<T> right)
    {
        var end = IntrinsicMath.Min((block + 1) * size, all.IntLength);
        for (var index = block * size; index < end; index++)
        {
            int body = index / grid.Cells, i = index % grid.Cells, x = i % grid.X, y = i / grid.X % grid.Y, z = i / (grid.X * grid.Y);
            var c = all[index];
            var (w, f) = (new Vec3<T>(), new Vec3<T>());
            var (own, out_) = (T.Zero, T.Zero);
            if (c.Mass > T.Zero && states[index].Mass > T.Zero && c.Fill >= TReal.From(0.5))
            {
                var material = materials[body];
                var velocity = states[index].Momentum * (T.One / states[index].Mass);
                var area = Length(c.Surface);
                for (var axis = 0; axis < 3; axis++)
                for (var side = -1; side <= 1; side += 2)
                {
                    var at = Neighbor(grid, x, y, z, axis, side);
                    if (at < 0)
                        continue;
                    var other = all[body * grid.Cells + at];
                    var q = states[body * grid.Cells + at];
                    if (other.Mass <= T.Zero || q.Mass <= T.Zero)
                        continue;
                    var (below, above) = side < 0 ? (other, c) : (c, other);
                    var open = Coupling(below, above, axis, material.Density);
                    // 格子の中心に置いた値どうしの平均だけでは、1格子おきの圧力の振動に力が働かない。
                    // 面をはさむ圧力の差と、格子ごとの勾配の平均の差を、面の速度に加える（Rhie と Chow の方法）。
                    var face = (Component(velocity, axis) + Component(q.Momentum, axis) / q.Mass) * TReal.From(0.5)
                        - Ripple(all.SubView(body * grid.Cells, grid.Cells), grid, x, y, z, axis, side, material) * dt / material.Density;
                    out_ += face * Aperture(below, above, axis) * TReal.From(side);
                    own += open;
                    if (side < 0)
                    {
                        w += Unit(axis) * open;
                        f += Unit(axis) * face;
                    }
                }
                // 表面は、圧力の増分が 0 の面。格子の中の物体の重心から表面までの距離で割る。
                if (area > T.Zero)
                {
                    out_ += Vec3<T>.Dot(velocity, c.Surface);
                    own += area / (material.Density * T.Max(c.Fill * TReal.From(0.5), TReal.From(0.25)));
                }
                own += c.Fill / (material.Bulk * dt * dt);
            }
            flow[index] = f;
            lower[index] = w;
            diagonal[index] = own;
            right[index] = own > T.Zero ? -out_ / dt : T.Zero;
        }
    }

    private static void MatrixBlock(Index1D block, int size, GprGrid grid, ArrayView<Vec3<T>> lower, ArrayView<T> diagonal, ArrayView<T> p, ArrayView<T> q)
    {
        var end = IntrinsicMath.Min((block + 1) * size, p.IntLength);
        for (var index = block * size; index < end; index++)
        {
            int body = index / grid.Cells, i = index % grid.Cells, x = i % grid.X, y = i / grid.X % grid.Y, z = i / (grid.X * grid.Y);
            if (diagonal[index] <= T.Zero)
            {
                q[index] = T.Zero;
                continue;
            }
            var sum = diagonal[index] * p[index];
            for (var axis = 0; axis < 3; axis++)
            {
                var below = Neighbor(grid, x, y, z, axis, -1);
                if (below >= 0)
                    sum -= Component(lower[index], axis) * p[body * grid.Cells + below];
                var above = Neighbor(grid, x, y, z, axis, 1);
                if (above >= 0)
                    sum -= Component(lower[body * grid.Cells + above], axis) * p[body * grid.Cells + above];
            }
            q[index] = sum;
        }
    }

    private static void CorrectBlock(Index1D block, int size, GprGrid grid, T dt, ArrayView<GprMaterial<T>> materials, ArrayView<GprCell<T>> all, ArrayView<T> p, ArrayView<Vec3<T>> flow, ArrayView<T> volume, ArrayView<GprLoad<T>> loads, ArrayView<GprState<T>> states)
    {
        var end = IntrinsicMath.Min((block + 1) * size, all.IntLength);
        for (var index = block * size; index < end; index++)
        {
            int body = index / grid.Cells, i = index % grid.Cells, x = i % grid.X, y = i / grid.X % grid.Y, z = i / (grid.X * grid.Y);
            var c = all[index];
            var q = states[index];
            if (c.Mass <= T.Zero || q.Mass <= T.Zero)
                continue;
            var material = materials[body];
            var (change, weight) = (new Vec3<T>(), new Vec3<T>());
            var faces = loads[index].Face;
            var out_ = T.Zero;
            var velocity = q.Momentum * (T.One / q.Mass);
            var area = Length(c.Surface);
            var reach = T.Max(c.Fill * TReal.From(0.5), TReal.From(0.25));
            for (var axis = 0; axis < 3; axis++)
            for (var side = -1; side <= 1; side += 2)
            {
                var at = Neighbor(grid, x, y, z, axis, side);
                var other = at < 0 ? new GprCell<T>() : all[body * grid.Cells + at];
                if (other.Mass <= T.Zero || states[body * grid.Cells + at].Mass <= T.Zero)
                    continue;
                var (below, above) = side < 0 ? (other, c) : (c, other);
                var open = Aperture(below, above, axis);
                var (low, high) = side < 0 ? (p[body * grid.Cells + at], p[index]) : (p[index], p[body * grid.Cells + at]);
                var push = -(high - low) * dt / material.Density;
                var face = side < 0 ? Component(flow[index], axis) + push : Component(flow[body * grid.Cells + at], axis) + push;
                out_ += face * open * TReal.From(side);
                change += Unit(axis) * (push * open);
                weight += Unit(axis) * open;
                if (side < 0)
                    faces += Unit(axis) * (face - Component(faces, axis));
            }
            // 表面の側は、圧力の増分が表面で 0 になる勾配。
            if (area > T.Zero)
            {
                var normal = c.Surface * (T.One / area);
                var push = normal * (p[index] * dt / (material.Density * reach));
                for (var axis = 0; axis < 3; axis++)
                {
                    var share = T.Abs(Component(normal, axis)) * T.Min(T.One, area);
                    change += Unit(axis) * (Component(push, axis) * T.Abs(Component(normal, axis)));
                    weight += Unit(axis) * share;
                }
                out_ += Vec3<T>.Dot(velocity + push, c.Surface);
            }
            var added = new Vec3<T>(weight.X > T.Zero ? change.X / weight.X : T.Zero, weight.Y > T.Zero ? change.Y / weight.Y : T.Zero, weight.Z > T.Zero ? change.Z / weight.Z : T.Zero);
            // 片側が真空の面は、隣の格子の速度の直しだけ進む。
            for (var axis = 0; axis < 3; axis++)
                if (Component(faces, axis) != Unknown && MassAt(all.SubView(body * grid.Cells, grid.Cells), grid, x, y, z, axis, -1) <= T.Zero)
                    faces += Unit(axis) * Component(added, axis);
            loads[index].Face = faces;
            var next = velocity + added;
            q.Energy += (Vec3<T>.Dot(next, next) - Vec3<T>.Dot(velocity, velocity)) * TReal.From(0.5) * q.Mass;
            q.Momentum = next * q.Mass;
            // det A = 1 / J。流れ出た分だけ J が増える。
            var old = volume[index];
            // 半分より少ない格子は、圧力を解かず、体積は陽的に求めた値のまま。
            if (c.Fill >= TReal.From(0.5))
            {
                var det = (T.One + old) / (T.One + dt * out_ / c.Fill);
                q.Distortion = WithVolume(q.Distortion * (T.One / q.Mass), det - T.One) * q.Mass;
            }
            states[index] = q;
        }
    }

    private static void AddBlock(Index1D block, int size, T scale, ArrayView<T> from, ArrayView<T> to)
    {
        var end = IntrinsicMath.Min((block + 1) * size, to.IntLength);
        for (var i = block * size; i < end; i++)
            to[i] += from[i] * scale;
    }

    /// <summary>to = from + keep × to。</summary>
    private static void ScaleBlock(Index1D block, int size, T keep, ArrayView<T> from, ArrayView<T> to)
    {
        var end = IntrinsicMath.Min((block + 1) * size, to.IntLength);
        for (var i = block * size; i < end; i++)
            to[i] = from[i] + to[i] * keep;
    }

    private static void QuotientBlock(Index1D block, int size, ArrayView<T> a, ArrayView<T> b, ArrayView<T> to)
    {
        var end = IntrinsicMath.Min((block + 1) * size, to.IntLength);
        for (var i = block * size; i < end; i++)
            to[i] = b[i] > T.Zero ? a[i] / b[i] : T.Zero;
    }

    private static void DotBlock(Index1D block, int size, ArrayView<T> a, ArrayView<T> b, ArrayView<T> sums)
    {
        var (sum, end) = (T.Zero, IntrinsicMath.Min((block + 1) * size, a.IntLength));
        for (var i = block * size; i < end; i++)
            sum += a[i] * b[i];
        sums[block] = sum;
    }
}
