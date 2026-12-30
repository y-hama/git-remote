using System.Numerics;
using System.Runtime.CompilerServices;
using ILGPU;

namespace UniPhys.Physics.Continuum;

/// <summary>周りの媒質が物体に働かせる力。式は <see cref="Aerodynamics{T, TReal}"/> で、画面の剛体の計算と同じ。</summary>
internal static partial class BatchStep<T, TReal, TMemory>
{
    /// <summary>物体 p の表面の小片を、世界の向きで渡す。</summary>
    /// <remarks>世界の全体（<see cref="BatchCell{T,TMemory}"/>）は持たない。CPU では小片を読むたびに全体が写され、空気の計算の大半がその写しになる。</remarks>
    private readonly struct Skin : IPanels<T>
    {
        public ArrayView<T> Fixed { get; init; }
        public long Pointer { get; init; }
        /// <summary>小片の置き場所の先頭。</summary>
        public int Panels { get; init; }
        public WettedShape<T> Shape { get; init; }
        public Quat<T> Turn { get; init; }
        public int First { get; init; }
        public int Count { get; init; }
        /// <summary>円柱の抗力の危機を見るレイノルズ数。</summary>
        public T Reynolds { get; init; }

        private Vec3<T> Read(int i) => new(TMemory.At(Fixed, Pointer, i), TMemory.At(Fixed, Pointer, i + 1), TMemory.At(Fixed, Pointer, i + 2));

        public void Get(int index, out Vec3<T> arm, out Vec3<T> area)
        {
            var from = Panels + (First + index) * BatchSize.Sample;
            arm = Turn.Rotate(Read(from));
            area = Turn.Rotate(Read(from + 3));
        }

        public T Drag(int index)
        {
            var normal = Read(Panels + (First + index) * BatchSize.Sample + 3);
            var size = TReal.Sqrt(Vec3<T>.Dot(normal, normal));
            return Aerodynamics<T, TReal>.PanelDrag(Shape, normal * (T.One / T.Max(size, TReal.From(1e-30))), Reynolds);
        }
    }

    internal static MediumData<T> MediumOf(in BatchCell<T, TMemory> c)
    {
        var at = c.At.AirAt;
        return new()
        {
            Kind = c.At.Air, Temperature = c.F(at), Pressure = c.F(at + 1), Density = c.F(at + 2), Viscosity = c.F(at + 3), Roughness = c.F(at + 4),
            Flow = c.FV(at + 5), Low = c.FV(at + 8), High = c.FV(at + 11),
        };
    }

    /// <summary>媒質の力がこの刻みに与えた運動量を「外から受けた分」に、した仕事を仕事に数える。動かした後の速さを求めてから呼ぶ。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Count(in BatchCell<T, TMemory> c, T time)
    {
        // 刻みの始めの速さは、力の後ろに置いてある。
        var work = T.Zero;
        for (var b = 0; b < c.At.Bodies; b++)
        {
            var from = c.At.BlownAt + b * 6;
            var (force, moment) = (c.WV(from), c.WV(from + 3));
            work += (Vec3<T>.Dot(force, Velocity(c, b) + c.WV(c.At.BlownAt + (c.At.Bodies + b) * 6)) + Vec3<T>.Dot(moment, Angular(c, b) + c.WV(c.At.BlownAt + (c.At.Bodies + b) * 6 + 3))) * N(0.5) * time;
            var given = force * time;
            var turned = Vec3<T>.Cross(Center(c, b) + Fraction(c, b), given) + moment * time;
            for (var i = 0; i < 3; i++)
            {
                var (g, t) = i == 0 ? (given.X, turned.X) : i == 1 ? (given.Y, turned.Y) : (given.Z, turned.Z);
                AddTo(c, Wall + i, g);
                AddTo(c, Wall + 3 + i, t);
            }
        }
        AddTo(c, Work, work);
    }

    /// <summary>何にも触れず、つながれていない1つだけの物。付加質量は、この時だけ入れる。触れているかは、前の刻みの接触で見る。</summary>
    private static bool Loose(in BatchCell<T, TMemory> c, int b, int p)
    {
        if (Linked(c, b))
            return false;
        for (var other = 0; other < c.At.Bodies; other++)
            if (Joint(c, other) >= 0 && (First(c, other) == b || Second(c, other) == b))
                return false;
        for (var k = 0; k < c.SI(c.At.CountWhole + OldCount); k++)
            if (c.SI(c.At.OldWhole + k * 2) == p || c.SI(c.At.OldWhole + k * 2 + 1) == p)
                return false;
        return true;
    }

    /// <summary>媒質の力と浮力を OutsideAt に足す。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Blow(in BatchCell<T, TMemory> c, Vec3<T> gravity)
    {
        var medium = MediumOf(c);
        var step = c.S(c.At.SumAt + LastStep);
        for (var b = 0; b < c.At.Bodies; b++)
        {
            var to = c.At.BlownAt + b * 6;
            c.WV(to, Zero);
            c.WV(to + 3, Zero);
            c.WV(to + c.At.Bodies * 6, Velocity(c, b));
            c.WV(to + c.At.Bodies * 6 + 3, Angular(c, b));
        }
        for (var p = 0; p < c.At.Parts; p++)
        {
            var (at, a) = (PartAt(c, p), BodyOf(c, p));
            if (!Moves(c, a))
                continue;
            var wet = c.At.AirPartAt + p * BatchSize.AirPart;
            var turn = Turn(c, a);
            var own = turn * new Quat<T>(c.F(at + 3), c.F(at + 4), c.F(at + 5), c.F(at + 6));
            var arm = turn.Rotate(c.FV(at)) + own.Rotate(c.FV(wet));
            var center = Center(c, a) + Fraction(c, a) + arm;
            var (low, high) = (medium.Low, medium.High);
            if (center.X > low.X && center.X < high.X && center.Y > low.Y && center.Y < high.Y && center.Z > low.Z && center.Z < high.Z)
                continue;
            var around = Aerodynamics<T, TReal>.At(medium, center.Z);
            var relative = Velocity(c, a) + Vec3<T>.Cross(Angular(c, a), arm) - around.Flow;
            var size = c.FV(at + 7);
            var shape = new WettedShape<T> { Kind = c.FI(c.At.PartWhole + p * BatchSize.PartWhole), Size = size, Volume = c.F(wet + 3), Area = c.F(wet + 4) };
            var speed = Length(relative);
            shape.AxisX = own.Rotate(new(T.One, T.Zero, T.Zero));
            shape.AxisY = own.Rotate(new(T.Zero, T.One, T.Zero));
            shape.AxisZ = own.Rotate(new(T.Zero, T.Zero, T.One));
            var skin = new Skin
            {
                Fixed = c.Fixed, Pointer = c.FixedPointer, Panels = c.At.PanelAt, Shape = shape, Turn = own, First = TReal.ToInt(c.F(wet + 5)), Count = TReal.ToInt(c.F(wet + 6)),
                Reynolds = around.Density * speed * size.X * N(2) / T.Max(around.Viscosity, N(1e-30)),
            };
            Vec3<T> force, moment;
            if (Aerodynamics<T, TReal>.IsPlate(shape) && Loose(c, a, p))
                Aerodynamics<T, TReal>.Ahead(shape, around, c.F(wet + 7), gravity, relative, Angular(c, a), step, out force, out moment);
            else
            {
                Aerodynamics<T, TReal>.Act(shape, around, relative, Angular(c, a), skin, out force, out moment);
                if (speed > T.Zero)
                    force = force * Aerodynamics<T, TReal>.Average(Length(force) * step / (c.F(wet + 7) * speed));
                force += gravity * (-around.Density * shape.Volume);
            }
            var slot = c.At.OutsideAt + a * 6;
            c.WV(slot, c.WV(slot) + force);
            var turning = moment + Vec3<T>.Cross(arm, force);
            c.WV(slot + 3, c.WV(slot + 3) + turning);
            var own2 = c.At.BlownAt + a * 6;
            c.WV(own2, c.WV(own2) + force);
            c.WV(own2 + 3, c.WV(own2 + 3) + turning);
        }
    }
}
