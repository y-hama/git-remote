using System.Numerics;
using System.Runtime.CompilerServices;

namespace UniPhys.Physics.Continuum;

/// <summary>周りの媒質が物体に働かせる力。式は <see cref="Aerodynamics{T, TReal}"/> で、画面の剛体の計算と同じ。</summary>
internal static partial class BatchStep<T, TReal, TMemory>
{
    /// <summary>物体 p の表面の小片を、世界の向きで渡す。</summary>
    private readonly struct Skin : IPanels<T>
    {
        public BatchCell<T, TMemory> Cell { get; init; }
        public WettedShape<T> Shape { get; init; }
        public Quat<T> Turn { get; init; }
        public int First { get; init; }
        public int Count { get; init; }
        /// <summary>円柱の抗力の危機を見るレイノルズ数。</summary>
        public T Reynolds { get; init; }

        public void Get(int index, out Vec3<T> arm, out Vec3<T> area, out T drag)
        {
            var from = Cell.At.PanelAt + (First + index) * BatchSize.Sample;
            var normal = Cell.FV(from + 3);
            var size = TReal.Sqrt(Vec3<T>.Dot(normal, normal));
            drag = Aerodynamics<T, TReal>.PanelDrag(Shape, normal * (T.One / T.Max(size, TReal.From(1e-30))), Reynolds);
            arm = Turn.Rotate(Cell.FV(from));
            area = Turn.Rotate(normal);
        }
    }

    private static MediumData<T> MediumOf(in BatchCell<T, TMemory> c)
    {
        var at = c.At.AirAt;
        return new()
        {
            Kind = c.At.Air, Temperature = c.F(at), Pressure = c.F(at + 1), Density = c.F(at + 2), Viscosity = c.F(at + 3), Roughness = c.F(at + 4),
            Flow = c.FV(at + 5), Low = c.FV(at + 8), High = c.FV(at + 11),
        };
    }

    /// <summary>媒質の力と浮力を OutsideAt に足す。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Blow(in BatchCell<T, TMemory> c, Vec3<T> gravity)
    {
        var medium = MediumOf(c);
        var step = c.S(LastStep);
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
            var skin = new Skin
            {
                Cell = c, Shape = shape, Turn = own, First = TReal.ToInt(c.F(wet + 5)), Count = TReal.ToInt(c.F(wet + 6)),
                Reynolds = around.Density * speed * size.X * N(2) / T.Max(around.Viscosity, N(1e-30)),
            };
            Aerodynamics<T, TReal>.Act(shape, around, relative, Angular(c, a), skin, out var force, out var moment);
            if (speed > T.Zero)
                force = force * Aerodynamics<T, TReal>.Average(Length(force) * step / (c.F(wet + 7) * speed));
            force += gravity * (-around.Density * shape.Volume);
            var slot = c.At.OutsideAt + a * 6;
            c.WV(slot, c.WV(slot) + force);
            c.WV(slot + 3, c.WV(slot + 3) + moment + Vec3<T>.Cross(arm, force));
        }
    }
}
