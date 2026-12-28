using System.Numerics;
using System.Runtime.CompilerServices;
using UniPhys.Physics;

namespace UniPhys.Physics.Continuum;

/// <summary>2つの形が触れる点を求める。考え方は RigidContacts と同じで、GPU で動くように、決まった大きさの場所だけを使う。</summary>
/// <remarks>位置は、組の1つ目の物の動きの中心から測る。遠くにある物でも、FP32 の桁を失わないようにするため。</remarks>
internal static class BatchContacts<T, TReal, TMemory> where T : unmanaged, INumber<T> where TReal : struct, IReal<T> where TMemory : struct, IBatchMemory
{
    /// <summary>円を調べる時の点の数。</summary>
    private const int around = 24;
    private const int point = 0, line = 1, circle = 2;
    /// <summary>Along が返す値の種類。相手の物体までのすき間、面からのずれ。</summary>
    private const int off = 0, aside = 1;

    private static T N(double v) => TReal.From(v);
    private static T Half => TReal.From(0.5);
    public static T Length(Vec3<T> v) => TReal.Sqrt(Vec3<T>.Dot(v, v));
    private static Vec3<T> Unit(int axis) => new(axis == 0 ? T.One : T.Zero, axis == 1 ? T.One : T.Zero, axis == 2 ? T.One : T.Zero);

    /// <summary>法線に垂直な、2つの向き。</summary>
    public static (Vec3<T> U, Vec3<T> V) Plane(Vec3<T> n)
    {
        var u = Vec3<T>.Cross(n, T.Abs(n.X) < N(0.7) ? Unit(0) : Unit(1));
        u *= T.One / Length(u);
        return (u, Vec3<T>.Cross(n, u));
    }

    private static int Faces(int kind) => kind == (int)SolidKind.Box ? 6 : kind == (int)SolidKind.Cylinder ? 2 : kind == (int)SolidKind.Cone ? 1 : 0;

    private static Vec3<T> Face(int kind, int i)
    {
        if (kind == (int)SolidKind.Box)
            return Unit(i / 2) * (i % 2 == 0 ? T.One : -T.One);
        return Unit(2) * (kind == (int)SolidKind.Cone || i == 1 ? -T.One : T.One);
    }

    private static int Rims(int kind) => kind == (int)SolidKind.Box ? 12 : kind == (int)SolidKind.Cylinder || kind == (int)SolidKind.Cone ? 3 : 1;

    /// <summary>輪郭の線の種類。並びは SolidShape の Rims と同じでなくてよい。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static int RimKind(int kind, int i)
    {
        if (kind == (int)SolidKind.Box)
            return line;
        if (kind == (int)SolidKind.Torus)
            return circle;
        if (kind == (int)SolidKind.Sphere)
            return point;
        return i == 0 ? circle : i == 1 ? line : kind == (int)SolidKind.Cylinder ? circle : point;
    }

    /// <summary>向き n について、形の中での n·p の最大値。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static T Reach(Obstacle<T> o, Vec3<T> n)
    {
        var q = o.Axes.Transposed() * n;
        var side = TReal.Sqrt(q.X * q.X + q.Y * q.Y);
        T local;
        if (o.Kind == (int)SolidKind.Box)
            local = T.Abs(q.X) * o.Size.X + T.Abs(q.Y) * o.Size.Y + T.Abs(q.Z) * o.Size.Z;
        else if (o.Kind == (int)SolidKind.Cylinder)
            local = o.Size.X * side + o.Size.Y * T.Abs(q.Z);
        else if (o.Kind == (int)SolidKind.Cone)
            local = T.Max(o.Size.Y * q.Z, o.Size.X * side - o.Size.Y * q.Z);
        else if (o.Kind == (int)SolidKind.Torus)
            local = o.Size.X * side + o.Size.Y * Length(n);
        else
            local = o.Size.X * Length(n);
        return Vec3<T>.Dot(n, o.Center) + local;
    }

    /// <summary>輪郭の線の上の点と、その点を中心として形の内側に収まる球の半径。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static (Vec3<T> Point, T Radius) Rim(Obstacle<T> o, int rim, T t)
    {
        var (p, r) = (new Vec3<T>(T.Zero, T.Zero, T.Zero), T.Zero);
        var (a, h) = (o.Size.X, o.Size.Y);
        if (o.Kind == (int)SolidKind.Box)
        {
            var side = rim / 3;
            var along = t + t - T.One;
            T u = side % 2 == 0 ? -T.One : T.One, v = side / 2 == 0 ? -T.One : T.One;
            var axis = rim % 3;
            p = axis == 0 ? new(along * o.Size.X, u * o.Size.Y, v * o.Size.Z) : axis == 1 ? new(u * o.Size.X, along * o.Size.Y, v * o.Size.Z) : new(u * o.Size.X, v * o.Size.Y, along * o.Size.Z);
        }
        else if (o.Kind == (int)SolidKind.Sphere)
            r = a;
        else if (rim != 1 && (o.Kind != (int)SolidKind.Cone || rim == 0))
        {
            var turn = t * N(2 * Math.PI);
            p = new(a * TReal.Cos(turn), a * TReal.Sin(turn), o.Kind == (int)SolidKind.Torus ? T.Zero : rim == 0 ? -h : h);
            r = o.Kind == (int)SolidKind.Torus ? h : T.Zero;
        }
        else if (o.Kind == (int)SolidKind.Cylinder)
            (p, r) = (new(T.Zero, T.Zero, (t + t - T.One) * h), a);
        else if (rim == 2)
            p = new(T.Zero, T.Zero, h);
        else
        {
            var two = T.One + T.One;
            var sin = a / TReal.Sqrt(a * a + two * two * h * h);
            var low = two * h * sin / (T.One + sin) - h;
            var z = low + (h - low) * t;
            (p, r) = (new(T.Zero, T.Zero, z), (h - z) * sin);
        }
        return (o.Center + o.Axes * p, r);
    }

    private static (T Distance, Vec3<T> Normal) Look(in BatchCell<T, TMemory> c, Obstacle<T> o, Vec3<T> p) => ObstacleDistance<T, TReal>.Look(o, p, c.Fixed);

    /// <summary>線の上の t での値。off は、線を中心とする球から other までのすき間。aside は、向き n の平面までの距離と other までの距離との差。</summary>
    private static T Along(in BatchCell<T, TMemory> c, int kind, Obstacle<T> own, Obstacle<T> other, int rim, T t, Vec3<T> n, T plane)
    {
        var (p, r) = Rim(own, rim, t);
        if (kind == off)
            return Look(c, other, p).Distance - r;
        p += n * r;
        return Look(c, other, p).Distance - (plane - Vec3<T>.Dot(n, p));
    }

    /// <summary>1つの谷を持つ関数の、最小の位置。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static T Lowest(in BatchCell<T, TMemory> c, int kind, Obstacle<T> own, Obstacle<T> other, int rim, T low, T high, Vec3<T> n, T plane)
    {
        var ratio = N(0.6180339887498949);
        T x = high - ratio * (high - low), y = low + ratio * (high - low);
        T fx = Along(c, kind, own, other, rim, x, n, plane), fy = Along(c, kind, own, other, rim, y, n, plane);
        for (var i = 0; i < 22; i++)
        {
            var left = fx <= fy;
            if (left)
                (high, y, fy, x) = (y, x, fx, y - ratio * (y - low));
            else
                (low, x, fx, y) = (x, y, fy, x + ratio * (high - x));
            var f = Along(c, kind, own, other, rim, left ? x : y, n, plane);
            if (left)
                fx = f;
            else
                fy = f;
        }
        var best = (low + high) * Half;
        var value = Along(c, kind, own, other, rim, best, n, plane);
        // 端が最も低い時は、ちょうど端を返す。
        for (var i = 0; i < 2; i++)
        {
            var t = i == 0 ? low : high;
            var f = Along(c, kind, own, other, rim, t, n, plane);
            if (f <= value)
                (best, value) = (t, f);
        }
        return best;
    }

    /// <summary>面の真上にある点 inside と、そうでない点 outside の境目。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static T Border(in BatchCell<T, TMemory> c, Obstacle<T> own, Obstacle<T> other, int rim, T inside, T outside, Vec3<T> n, T plane, T tolerance)
    {
        for (var i = 0; i < 18; i++)
        {
            var middle = (inside + outside) * Half;
            var over = Along(c, aside, own, other, rim, middle, n, plane) <= tolerance;
            inside = over ? middle : inside;
            outside = over ? outside : middle;
        }
        return inside;
    }

    private static int PointAt(in BatchCell<T, TMemory> c, int i) => c.At.PointAt + i * BatchSize.Point;

    /// <summary>同じ所の点がまだ無ければ加える。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static int Add(in BatchCell<T, TMemory> c, int count, Vec3<T> p, Vec3<T> normal, T gap, T weight, T close, bool level)
    {
        var known = count >= BatchSize.MostPoints;
        for (var i = 0; i < count && !known; i++)
        {
            var at = PointAt(c, i);
            known = Length(c.WV(at) - p) < close && (!level || T.Abs(c.W(at + 6) - gap) < close);
        }
        if (known)
            return count;
        var to = PointAt(c, count);
        c.WV(to, p);
        c.WV(to + 3, normal);
        c.W(to + 6, gap);
        c.W(to + 7, weight);
        return count + 1;
    }

    /// <summary>すき間が margin より小さい点を PointAt に並べ、その数を返す。順番は OrderAt に置く。法線は a から b へ向く。</summary>
    /// <param name="scale">2つの形のうち、薄い方の厚さの半分。</param>
    [MethodImpl(MethodImplOptions.NoInlining)]
    public static int Find(in BatchCell<T, TMemory> c, Obstacle<T> a, Obstacle<T> b, T margin, T scale)
    {
        var single = a.Kind == (int)SolidKind.Sphere || b.Kind == (int)SolidKind.Sphere;
        if (single || a.Kind == (int)SolidKind.Torus || b.Kind == (int)SolidKind.Torus)
        {
            var found = Swept(c, a, b, margin, scale, single);
            for (var i = 0; i < found; i++)
                c.WI(c.At.PointWhole + i, i);
            return found;
        }
        return Convex(c, a, b, margin, scale);
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static int Swept(in BatchCell<T, TMemory> c, Obstacle<T> a, Obstacle<T> b, T margin, T scale, bool single)
    {
        var count = 0;
        var close = N(1e-3) * scale;
        for (var side = 0; side < 2; side++)
        {
            var (own, other) = side == 0 ? (a, b) : (b, a);
            // 相手が球なら、球の側から調べるだけで足りる。
            if (single && (own.Kind != (int)SolidKind.Sphere || side == 1 && a.Kind == (int)SolidKind.Sphere))
                continue;
            for (var rim = 0; rim < Rims(own.Kind); rim++)
            {
                var kind = RimKind(own.Kind, rim);
                if (kind == point)
                {
                    count = AddSwept(c, count, own, other, rim, T.Zero, side, margin, close, scale);
                    continue;
                }
                var step = T.One / TReal.From(around);
                var before = kind == circle ? Along(c, off, own, other, rim, T.One - step, default, T.Zero) : TReal.From(1e9);
                var here = Along(c, off, own, other, rim, T.Zero, default, T.Zero);
                var last = kind == circle ? around - 1 : around;
                for (var i = 0; i <= last; i++)
                {
                    var after = kind == line && i == around ? TReal.From(1e9) : Along(c, off, own, other, rim, TReal.From(i + 1) * step, default, T.Zero);
                    if (here <= margin)
                    {
                        count = AddSwept(c, count, own, other, rim, TReal.From(i) * step, side, margin, close, scale);
                        if (here < before && here <= after)
                        {
                            T low = TReal.From(i - 1) * step, high = TReal.From(i + 1) * step;
                            if (kind == line)
                                (low, high) = (T.Max(low, T.Zero), T.Min(high, T.One));
                            count = AddSwept(c, count, own, other, rim, Lowest(c, off, own, other, rim, low, high, default, T.Zero), side, margin, close, scale);
                        }
                    }
                    (before, here) = (here, after);
                }
            }
        }
        return count;
    }

    private static int AddSwept(in BatchCell<T, TMemory> c, int count, Obstacle<T> own, Obstacle<T> other, int rim, T t, int side, T margin, T close, T scale)
    {
        var (p, r) = Rim(own, rim, t);
        var (d, n) = Look(c, other, p);
        if (d - r > margin)
            return count;
        // 円柱の側面は軸の線で表すため、軸に垂直でない向きには、点が物体の外に出る。その向きで触れるのは縁の円である。
        if (RimKind(own.Kind, rim) == line && r > T.Zero && Look(c, own, p - n * r).Distance > N(2e-4) * scale)
            return count;
        return Add(c, count, p - n * r, side == 0 ? n * -T.One : n, d - r, T.One, close, false);
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Try(Obstacle<T> a, Obstacle<T> b, Vec3<T> n, ref Vec3<T> direction, ref T gap)
    {
        var length = Length(n);
        if (length < N(1e-6))
            return;
        n *= T.One / length;
        var g = -Reach(b, n * -T.One) - Reach(a, n);
        if (g > gap)
            (direction, gap) = (n, g);
    }

    /// <summary>凸な形どうし。2つを分ける平面の向きを決め、次に平面に沿って重なる範囲の角を求める。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static int Convex(in BatchCell<T, TMemory> c, Obstacle<T> a, Obstacle<T> b, T margin, T scale)
    {
        var (direction, gap) = (new Vec3<T>(T.Zero, T.Zero, T.Zero), TReal.From(-1e30));
        for (var i = 0; i < Faces(a.Kind); i++)
            Try(a, b, a.Axes * Face(a.Kind, i), ref direction, ref gap);
        for (var i = 0; i < Faces(b.Kind); i++)
            Try(a, b, b.Axes * Face(b.Kind, i) * -T.One, ref direction, ref gap);
        if (gap > margin)
            return 0;
        // 平らな面で触れているなら、その面の法線が答えである。物体の点がその平面まで届いているかで確かめられる。
        var count = Facing(c, a, b, direction, margin, scale);
        var least = TReal.From(1e30);
        for (var i = 0; i < count; i++)
            least = T.Min(least, c.W(PointAt(c, i) + 6));
        var size = T.Min(a.Size.X + a.Size.Y + a.Size.Z, b.Size.X + b.Size.Y + b.Size.Z);
        if (count > 0 && least <= gap + T.Max(N(1e-6) * scale, N(8) * TReal.Epsilon * size))
            return Outline(c, count, direction, N(1e-3) * scale);

        int near0 = 0, near1 = 0;
        for (var side = 0; side < 2; side++)
        {
            var (own, other) = side == 0 ? (a, b) : (b, a);
            var near = 0;
            for (var rim = 0; rim < Rims(own.Kind); rim++)
            {
                var kind = RimKind(own.Kind, rim);
                var (first, r0) = Rim(own, rim, T.Zero);
                var (middle, r1) = Rim(own, rim, Half);
                var r2 = Rim(own, rim, T.One).Radius;
                var length = kind == point ? T.Zero : kind == line ? Length(first - middle) : Length(first - (first + middle) * Half) * N(2);
                if (Look(c, other, middle).Distance - length > margin + T.Max(r0, T.Max(r1, r2)))
                    continue;
                var at = T.Zero;
                if (kind == line)
                    at = Lowest(c, off, own, other, rim, T.Zero, T.One, default, T.Zero);
                else if (kind == circle)
                {
                    var step = T.One / TReal.From(around);
                    var (best, lowest) = (0, TReal.From(1e30));
                    for (var i = 0; i < around; i++)
                    {
                        var f = Along(c, off, own, other, rim, TReal.From(i) * step, default, T.Zero);
                        if (f < lowest)
                            (best, lowest) = (i, f);
                    }
                    at = Lowest(c, off, own, other, rim, TReal.From(best - 1) * step, TReal.From(best + 1) * step, default, T.Zero);
                }
                var (p, r) = Rim(own, rim, at);
                var (d, n) = Look(c, other, p);
                if (d - r > margin)
                    continue;
                Try(a, b, side == 0 ? n * -T.One : n, ref direction, ref gap);
                if (kind == point || near >= BatchSize.MostEdges)
                    continue;
                var to = c.At.EdgeAt + (side * BatchSize.MostEdges + near) * 6;
                var along = Rim(own, rim, at + N(0.01)).Point - Rim(own, rim, at - N(0.01)).Point;
                c.WV(to, p);
                c.WV(to + 3, along * (T.One / Length(along)));
                near++;
            }
            if (side == 0)
                near0 = near;
            else
                near1 = near;
        }
        // 稜線どうしが交わる時の向き。
        for (var i = 0; i < near0; i++)
            for (var j = 0; j < near1; j++)
            {
                int p = c.At.EdgeAt + i * 6, q = c.At.EdgeAt + (BatchSize.MostEdges + j) * 6;
                if (Length(c.WV(p) - c.WV(q)) > N(2) * margin + N(0.05) * scale)
                    continue;
                var cross = Vec3<T>.Cross(c.WV(p + 3), c.WV(q + 3));
                Try(a, b, cross, ref direction, ref gap);
                Try(a, b, cross * -T.One, ref direction, ref gap);
            }
        return gap > margin ? 0 : Outline(c, Facing(c, a, b, direction, margin, scale), direction, N(1e-3) * scale);
    }

    /// <summary>法線が direction の平面に沿って、2つの凸な形が向かい合う範囲の角。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static int Facing(in BatchCell<T, TMemory> c, Obstacle<T> a, Obstacle<T> b, Vec3<T> direction, T margin, T scale)
    {
        var count = 0;
        var tolerance = N(2e-4) * scale;
        for (var side = 0; side < 2; side++)
        {
            var (own, other) = side == 0 ? (a, b) : (b, a);
            var n = side == 0 ? direction : direction * -T.One;
            // n は own から other へ向く。other の手前の平面までの距離がすき間になる。
            var plane = -Reach(other, n * -T.One);
            for (var rim = 0; rim < Rims(own.Kind); rim++)
            {
                var kind = RimKind(own.Kind, rim);
                if (kind == point)
                {
                    if (Along(c, aside, own, other, rim, T.Zero, n, plane) <= tolerance)
                        count = AddFacing(c, count, own, rim, T.Zero, n, plane, direction, margin, scale);
                }
                else if (kind == line && own.Kind != (int)SolidKind.Box)
                {
                    // 側面どうしが交わる点。軸に垂直な向きでなければ、点は物体の外に出る。
                    var t = Lowest(c, off, own, other, rim, T.Zero, T.One, default, T.Zero);
                    var (p, r) = Rim(own, rim, t);
                    if (Along(c, aside, own, other, rim, t, n, plane) <= tolerance && Look(c, own, p + n * r).Distance <= tolerance)
                        count = AddFacing(c, count, own, rim, t, n, plane, direction, margin, scale);
                }
                else if (kind == line)
                {
                    if (T.Min(plane - Vec3<T>.Dot(n, Rim(own, rim, T.Zero).Point), plane - Vec3<T>.Dot(n, Rim(own, rim, T.One).Point)) > margin)
                        continue;
                    bool from = Along(c, aside, own, other, rim, T.Zero, n, plane) <= tolerance, to = Along(c, aside, own, other, rim, T.One, n, plane) <= tolerance;
                    if (from)
                        count = AddFacing(c, count, own, rim, T.Zero, n, plane, direction, margin, scale);
                    if (to)
                        count = AddFacing(c, count, own, rim, T.One, n, plane, direction, margin, scale);
                    if (from && to)
                        continue;
                    var t = from ? T.Zero : to ? T.One : Lowest(c, aside, own, other, rim, T.Zero, T.One, n, plane);
                    if (!from && !to && Along(c, aside, own, other, rim, t, n, plane) > tolerance)
                        continue;
                    if (!from)
                        count = AddFacing(c, count, own, rim, Border(c, own, other, rim, t, T.Zero, n, plane, tolerance), n, plane, direction, margin, scale);
                    if (!to)
                        count = AddFacing(c, count, own, rim, Border(c, own, other, rim, t, T.One, n, plane, tolerance), n, plane, direction, margin, scale);
                }
                else
                    count = Circle(c, count, own, other, rim, n, plane, direction, margin, scale, tolerance);
            }
        }
        return count;
    }

    private static int AddFacing(in BatchCell<T, TMemory> c, int count, Obstacle<T> own, int rim, T t, Vec3<T> n, T plane, Vec3<T> direction, T margin, T scale)
    {
        var (p, r) = Rim(own, rim, t);
        p += n * r;
        var gap = plane - Vec3<T>.Dot(n, p);
        return gap <= margin ? Add(c, count, p, direction, gap, T.Zero, N(1e-3) * scale, true) : count;
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static int Circle(in BatchCell<T, TMemory> c, int count, Obstacle<T> own, Obstacle<T> other, int rim, Vec3<T> n, T plane, Vec3<T> direction, T margin, T scale, T tolerance)
    {
        // 平面に最も近い点は、円の中心から見て、法線の向きにある。
        var q = own.Axes.Transposed() * n;
        var tilt = TReal.Sqrt(q.X * q.X + q.Y * q.Y);
        var size = own.Size.X;
        var center = own.Center + own.Axes * new Vec3<T>(T.Zero, T.Zero, rim == 0 ? -own.Size.Y : own.Size.Y);
        if (plane - Vec3<T>.Dot(n, center) - size * tilt > margin)
            return count;
        var lowest = tilt > N(1e-6) ? TReal.Atan2(q.Y, q.X) / N(2 * Math.PI) : T.Zero;
        if (Along(c, aside, own, other, rim, lowest, n, plane) <= tolerance)
            count = AddFacing(c, count, own, rim, lowest, n, plane, direction, margin, scale);
        // 円が平面にほぼ平行な時だけ、円の全体で支える。転がる時に、これから触れる点を先に支えないためである。
        var level = N(2) * size * tilt <= N(0.04) * TReal.Sqrt(size * size + own.Size.Y * own.Size.Y);
        var step = T.One / TReal.From(around);
        var first = Along(c, aside, own, other, rim, T.Zero, n, plane) <= tolerance;
        var here = first;
        for (var i = 0; i < around; i++)
        {
            T t = TReal.From(i) * step, next = TReal.From(i + 1) * step;
            var then = i == around - 1 ? first : Along(c, aside, own, other, rim, next, n, plane) <= tolerance;
            if (here && level)
                count = AddFacing(c, count, own, rim, t, n, plane, direction, margin, scale);
            if (here != then)
                count = AddFacing(c, count, own, rim, here ? Border(c, own, other, rim, t, next, n, plane, tolerance) : Border(c, own, other, rim, next, t, n, plane, tolerance), n, plane, direction, margin, scale);
            here = then;
        }
        return count;
    }

    /// <summary>平らに触れている点は、外側の角だけを残す。剛体では、面に広がる圧力は角の点の力と同じ働きをする。残した点の数を返し、番号を PointWhole に並べる。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    public static int Outline(in BatchCell<T, TMemory> c, int count, Vec3<T> normal, T flat)
    {
        var order = c.At.PointWhole;
        if (count < 3)
        {
            for (var i = 0; i < count; i++)
                c.WI(order + i, i);
            return count;
        }
        var level = TReal.From(1e30);
        for (var i = 0; i < count; i++)
            level = T.Min(level, c.W(PointAt(c, i) + 6));
        level += flat;
        var made = Hull(c, count, normal, level);
        for (var i = 0; i < count; i++)
            if (c.W(PointAt(c, i) + 6) > level)
                c.WI(order + made++, i);
        return made;
    }

    /// <summary>すき間が level 以下の点を平面に写し、囲む凸多角形の角を、順に PointWhole に並べる。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    public static int Hull(in BatchCell<T, TMemory> c, int count, Vec3<T> normal, T level)
    {
        var hull = c.At.PointWhole;
        // 端から順に並べた番号。hull の後ろに置く。
        var sorted = hull + 2 * BatchSize.MostPoints;
        var (u, v) = Plane(normal);
        var used = 0;
        for (var i = 0; i < count; i++)
        {
            var at = PointAt(c, i);
            if (c.W(at + 6) > level)
                continue;
            T x = Vec3<T>.Dot(c.WV(at), u), y = Vec3<T>.Dot(c.WV(at), v);
            c.W(at + 8, x);
            c.W(at + 9, y);
            var to = used;
            while (to > 0 && After(c, c.WI(sorted + to - 1), x, y))
            {
                c.WI(sorted + to, c.WI(sorted + to - 1));
                to--;
            }
            c.WI(sorted + to, i);
            used++;
        }
        if (used < 3)
        {
            for (var i = 0; i < used; i++)
                c.WI(hull + i, c.WI(sorted + i));
            return used;
        }
        var start = PointAt(c, c.WI(sorted));
        var size = T.Zero;
        for (var i = 0; i < used; i++)
        {
            var at = PointAt(c, c.WI(sorted + i));
            size = T.Max(size, T.Max(T.Abs(c.W(at + 8) - c.W(start + 8)), T.Abs(c.W(at + 9) - c.W(start + 9))));
        }
        var least = T.Max(N(1e-6), N(8) * TReal.Epsilon) * size * size;
        var made = 0;
        for (var pass = 0; pass < 2; pass++)
        {
            var from = made;
            for (var i = 0; i < used; i++)
            {
                var p = c.WI(sorted + (pass == 0 ? i : used - 1 - i));
                while (made >= from + 2 && Cross(c, c.WI(hull + made - 2), c.WI(hull + made - 1), p) <= least)
                    made--;
                c.WI(hull + made++, p);
            }
            made--;
        }
        return made;
    }

    private static bool After(in BatchCell<T, TMemory> c, int i, T x, T y)
    {
        var at = PointAt(c, i);
        return c.W(at + 8) > x || c.W(at + 8) == x && c.W(at + 9) > y;
    }

    private static T Cross(in BatchCell<T, TMemory> c, int p, int q, int r)
    {
        int a = PointAt(c, p), b = PointAt(c, q), d = PointAt(c, r);
        return (c.W(b + 8) - c.W(a + 8)) * (c.W(d + 9) - c.W(a + 9)) - (c.W(b + 9) - c.W(a + 9)) * (c.W(d + 8) - c.W(a + 8));
    }
}
