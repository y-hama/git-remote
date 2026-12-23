using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Rendering;

/// <summary>ブラックホールのあるシーンの描画。曲がった時空の光の道すじ（測地線）を、カメラから逆にたどる。</summary>
public sealed partial class RayTracer
{
    private Action<Index1D, int, CameraData, KerrData, ArrayView<ShapeData>, ArrayView<LightData>, ArrayView<BvhNode>, ArrayView<TriangleData>, ArrayView<float>, ArrayView<float>, ArrayView<Float3>, ArrayView<float>, ArrayView<Float3>>? bent;
    private Action<Index1D, CameraData, KerrData, int, ArrayView<ShapeData>, ArrayView<BvhNode>, ArrayView<TriangleData>, ArrayView<float>, ArrayView<int>>? bentPick;

    /// <summary>「ジェットの明るさ」が 1 で、上限で回る時に、根元のあたりの明るさが、円盤の最も明るい所と同じくらいになる値。</summary>
    private const double jetScale = 60;

    /// <summary>ブラックホールの特性を持つ、最初のオブジェクト。無ければ null。</summary>
    private static SceneObject? Hole(Scene scene) => scene.InTreeOrder().OfType<SceneObject>().FirstOrDefault(n => n.Trait(TraitKeys.BlackHole) is not null);

    /// <summary>カーネルに渡すブラックホール。カメラが、止まっていられないほど近くにある時は、質量を負にして返す（何も見えない）。</summary>
    private static KerrData Curve(Scene scene, SceneObject node, Camera camera, List<ShapeData> shapes, List<float> warmth, Surface? state)
    {
        var trait = node.Trait(TraitKeys.BlackHole)!;
        var gas = state?.Gas;
        var pose = scene.WorldPose(node.Id);
        var mass = trait.Real("mass") * Units.GravitationalRadius / camera.Focus;
        var spin = trait.Real("spin");
        var (x, y, z) = (pose.Rotation.Rotate(Vector3D.UnitX), pose.Rotation.Rotate(Vector3D.UnitY), pose.Rotation.Rotate(Vector3D.UnitZ));
        var from = (camera.Position - pose.Position) * (1 / camera.Focus);
        Fit(shapes, new(spin), Float3.From(from * -1), (x, y, z), mass);
        var (inner, outside) = Shell(shapes, Float3.From(from * -1), Math.Abs(spin * mass));
        var hole = new KerrData
        {
            Mass = (float)mass, Spin = (float)(-spin * mass), Center = Float3.From(from * -1), AxisX = Float3.From(x), AxisY = Float3.From(y), AxisZ = Float3.From(z),
            Horizon = (float)(mass * (1 + Math.Sqrt(1 - spin * spin))), ShellInner = inner, ShellOuter = outside, ShiftFirst = warmth.Count,
        };
        warmth.AddRange(DopplerTable.Values);
        if (trait.Text("disk") == "thin")
        {
            var disk = new ThinDisk(spin);
            var outer = Math.Max(trait.Real("diskRadius"), 1.1 * disk.Inner);
            var hottest = trait.Real("diskTemperature");
            (hole.DiskShift, hole.DiskDetail, hole.DiskDepth) = ((float)trait.Real("diskShift"), (float)trait.Real("diskDetail"), (float)trait.Real("diskDepth"));
            // 光の圧力が重力を支える円盤の厚み（Shakura–Sunyaev）。落ちるガスの質量のうち、最も内側の軌道までに失う分が光になる。
            hole.DiskHot = (float)(hottest / DopplerTable.White);
            hole.DiskHeight = (float)(1.5 * trait.Real("diskPower") / (1 - ThinDisk.Energy(spin, disk.Inner)));
            // 桁を失わないよう、薄い面と厚い円盤の模様が、どちらも一巡する時間で割った余りにする。
            hole.Age = (float)((state?.Age ?? 0) % (2 * DiskPattern.Life * DiskPattern.Seeds));
            hole.DiskFirst = warmth.Count;
            warmth.AddRange(disk.Temperatures(outer, KerrRay.DiskSize).Select(t => (float)(t * hottest / DopplerTable.White)));
            // 画面の明るさは、止まって見た時の最も熱い所に合わせる。
            (hole.DiskInner, hole.DiskOuter, hole.Exposure) = ((float)(disk.Inner * mass), (float)(outer * mass), (float)(1 / DopplerTable.Brightest(hottest / DopplerTable.White)));
        }
        else
            hole.DiskDetail = (float)trait.Real("diskDetail");
        if (gas is null && spin != 0)
            hole.JetGlow = (float)(jetScale * trait.Real("jet"));
        if (gas is not null)
        {
            (hole.GasRadial, hole.GasPolar, hole.GasFirst, hole.GasLow, hole.GasStep) = (gas.Radial, gas.Polar, warmth.Count, (float)gas.First, (float)gas.Step);
            hole.GasOuter = (float)(Math.Exp(gas.First + (gas.Radial - 1) * gas.Step) * mass);
            warmth.AddRange(GasGlow.Table(gas, new(-spin), camera.Focus));
        }
        // 外から来た光は、回転と同じ向きに回る光の軌道より内側へ入ると、必ず落ちる。逆向きに回る軌道（最大で 4GM/c²）より外で離れていく光は、戻らない。
        var orbit = 2 * mass * (1 + Math.Cos(2.0 / 3 * Math.Acos(-Math.Abs(spin))));
        hole.Lost = gas is not null ? hole.Horizon * 1.02f : Math.Max(hole.Horizon * 1.0005f, 0.999f * Math.Min((float)orbit, Math.Min(inner, hole.DiskOuter > 0f ? hole.DiskInner : inner)));
        // 囲む球の無い物体があれば、道すじがほぼまっすぐになるまでたどる。
        hole.Far = Math.Max((float)(5 * mass), Math.Max(outside < 1e14f ? outside : (float)(2e4 * mass), Math.Max(hole.DiskOuter, hole.GasOuter)));
        if (trait.Text("sky") == "stars" && gas is null)
        {
            hole.Sky = 1;
            // 星の見える向きが、もう変わらない所まで追う。
            hole.Far = Math.Max(hole.Far, (float)(300 * mass));
        }
        if (hole.JetGlow > 0f)
            hole.Far = Math.Max(hole.Far, (float)(200 * mass));
        return KerrRay.Begin(hole, new(Vector3D.Dot(x, from), Vector3D.Dot(y, from), Vector3D.Dot(z, from)), mass, -spin * mass) ?? hole with { Mass = -1f };
    }

    /// <summary>
    /// 物体の形と動きを、曲がった時空に合わせる。物体と一緒に動く人が、その場で測った形が元の形になるようにする。
    /// 重力による縮み、動く向きの縮み、光が届くまでの遅れが、1つの式に含まれる。
    /// </summary>
    /// <remarks>物体の中では、時空の測り方が変わらないとみなす。大きすぎる物体は、座標のままの形で描く。</remarks>
    private static void Fit(List<ShapeData> shapes, KerrSpace space, Float3 center, (Vector3D X, Vector3D Y, Vector3D Z) axes, double mass)
    {
        Vector3D To(Float3 v) => new(v.X * axes.X.X + v.Y * axes.X.Y + v.Z * axes.X.Z, v.X * axes.Y.X + v.Y * axes.Y.Y + v.Z * axes.Y.Z, v.X * axes.Z.X + v.Y * axes.Z.Y + v.Z * axes.Z.Z);
        Float3 From(Vector3D v) => Float3.From(axes.X * v.X + axes.Y * v.Y + axes.Z * v.Z);
        var back = new KerrSpace(-space.Spin);
        // Speed は順に書き換えるので、元の値を取っておく。
        var speeds = shapes.Select(s => To(s.Speed)).ToArray();
        // 区間の真ん中から終わり（古い方）までの、速度の変わり方。
        Vector3D? Bend(int i)
        {
            var own = shapes[i];
            Vector3D? Beside(int j, bool joined) => joined && speeds[j].Length > 0 ? (speeds[j] - speeds[i]) * ((own.Until - own.Since) / (own.Until - own.Since + shapes[j].Until - shapes[j].Since)) : null;
            var older = i + 1 < shapes.Count && shapes[i + 1] is var o && float.IsFinite(o.Until) ? Beside(i + 1, o.Since == own.Until) : null;
            var newer = i > 0 ? Beside(i - 1, shapes[i - 1].Until == own.Since) : null;
            return older is { } a && newer is { } b ? (a - b) * 0.5 : older ?? newer * -1;
        }
        // その場での動き。光より速ければ null。
        (double Time, Vector3D Flow, Vector3D Speed)? Motion(Vector3D at, Vector3D velocity)
        {
            if (space.Rate(at, velocity) is not { } rate)
                return null;
            var (lapse, shift, x, y, z) = space.Local(at);
            var moved = velocity + shift;
            var (time, flow) = back.ToRegular(at, rate, velocity * -rate);
            return (time, flow, new Vector3D(Vector3D.Dot(x, moved), Vector3D.Dot(y, moved), Vector3D.Dot(z, moved)) * (1 / lapse));
        }
        for (var i = 0; i < shapes.Count; i++)
        {
            var s = shapes[i];
            var ends = s.Until > 0f && float.IsFinite(s.Until);
            var moves = s.Speed.LengthSquared() > 0f;
            var middle = ends ? (s.Since + s.Until) / 2 : s.Since;
            // Prepare は、描く間が限られた物体の中心を、その間の真ん中に置いている。
            var now = moves && ends ? s.Center + s.Speed * middle : s.Center;
            var at = To(now - s.Speed * middle - center) * (1 / mass);
            var (r, reach) = (space.Radius(at), Math.Min(Math.Sqrt(s.ReachSquared), 1e14) / mass);
            if (!(r > space.Horizon + 1e-7) || s.ReachSquared < 1e29f && reach > 0.5 * r && !moves)
                continue;
            var velocity = speeds[i];
            var (lapse, shift, x, y, z) = space.Local(at);
            var moved = velocity + shift;
            var speed = new Vector3D(Vector3D.Dot(x, moved), Vector3D.Dot(y, moved), Vector3D.Dot(z, moved)) * (1 / lapse);
            // 折れ線で近似した動きは、地平面の近くで光より速くなりうる。
            if (speed.Length > 0.99999)
                speed *= 0.99999 / speed.Length;
            var gamma = 1 / Math.Sqrt(1 - Vector3D.Dot(speed, speed));
            Float3 Row(Float3 row)
            {
                // Prepare が掛けた、平らな時空での縮みを外してから、この場所の縮みを掛ける。
                var v = To(row);
                var g = (double)s.Gamma;
                if (s.InWorld == 0)
                    v -= velocity * (Vector3D.Dot(v, velocity) * g / (g + 1));
                v += speed * (Vector3D.Dot(v, speed) * gamma * gamma / (gamma + 1));
                return From(x * v.X + y * v.Y + z * v.Z);
            }
            (s.R0, s.R1, s.R2) = (Row(s.R0), Row(s.R1), Row(s.R2));
            s.T = s.ToLocal(now * -1f);
            s.Drift = s.ToLocal(s.Speed);
            // 遠くの人の時刻の進みと、位置の変わり方。描く光は時間をさかのぼるので、逆にする。
            var rate = gamma / lapse;
            var (time, flow) = back.ToRegular(at, rate, velocity * -rate);
            (s.FlowTime, s.Flow) = ((float)time, Float3.From(flow));
            if (ends && moves && Bend(i) is { } bend)
            {
                // 両端での動きを、隣の区間の速さから求める。
                var half = velocity * ((s.Until - s.Since) / 2 / mass);
                if (Motion(at + half, velocity - bend) is { } first && Motion(at - half, velocity + bend) is { } last)
                    (s.FlowTurn, s.FlowTimeTurn, s.SpeedTurn) = (Float3.From(last.Flow - first.Flow), (float)(last.Time - first.Time), From(last.Speed - first.Speed));
            }
            (s.Speed, s.Gamma) = (From(speed), (float)gamma);
            shapes[i] = s;
        }
    }

    /// <summary>物体がある半径の範囲。</summary>
    private static (float Inner, float Outer) Shell(List<ShapeData> shapes, Float3 center, double spin)
    {
        var (inner, outer) = (double.PositiveInfinity, 0.0);
        foreach (var s in shapes)
        {
            // 動き続ける物体は、囲む球が無いのと同じ大きさになっている。
            var (distance, reach) = ((double)(s.Center - center).Length(), Math.Sqrt(s.ReachSquared));
            inner = Math.Min(inner, distance - reach);
            outer = Math.Max(outer, distance + reach);
        }
        // Boyer–Lindquist 座標の r は、中心からの距離より、最大で回転の分だけ小さい。
        return ((float)Math.Sqrt(Math.Max(inner > 0 ? inner * inner - spin * spin : 0, 0)), (float)outer);
    }

    /// <summary>光線が行き着いた所。</summary>
    /// <param name="id">物体の番号。円盤は −2、地平面は −3、何にも当たらなければ −1。</param>
    /// <param name="from">当たった直線の部分の始まり。</param>
    /// <param name="direction">その部分の向き。</param>
    /// <param name="length">そこまでの時間（光の進む長さ）。</param>
    /// <param name="depth">物体に当たった所の、重力の深さ。円盤では、当たった半径。</param>
    /// <param name="turn">回転軸のまわりの、変わらない角運動量。</param>
    /// <param name="momentum">物体に当たった所の、光の運動量。</param>
    /// <param name="gas">途中の気体が出した電波と、残った割合。</param>
    /// <param name="disk">途中で横切った円盤の光と、残った割合。</param>
    private readonly struct End(int id, Hit hit, Float3 from, Float3 direction, float length, float depth, float turn, Float3 momentum, GasGlow.Sum gas, DiskLight disk)
    {
        public readonly int Id = id;
        public readonly Hit Hit = hit;
        public readonly Float3 From = from, Direction = direction;
        public readonly float Length = length, Depth = depth, Turn = turn;
        public readonly Float3 Momentum = momentum;
        public readonly GasGlow.Sum Gas = gas;
        public readonly DiskLight Disk = disk;
    }

    private static End Travel(Float3 d, CameraData camera, KerrData hole, ArrayView<ShapeData> shapes, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<float> table)
    {
        var (id, found, from, direction) = (-3, new Hit { T = Intersection.Miss }, new Float3(0f, 0f, 0f), d);
        var (length, depth) = (0f, 0f);
        var impulse = new Float3(0f, 0f, 0f);
        var gas = new GasGlow.Sum(0f, 1f);
        var jitter = DiskPattern.Dice((int)(d.X * 1e6f), (int)(d.Y * 1e6f), (int)(d.Z * 1e6f));
        var sheet = new DiskLight(new(0f, 0f, 0f), 1f, 0);
        var look = hole.ToHole(d);
        var ray = new KerrRay(hole.Start, hole.P0 + hole.P1 * look.X + hole.P2 * look.Y + hole.P3 * look.Z, 0f, KerrRay.RadiusAt(hole.Start, hole.Spin));
        var (x, p) = (ray.X, ray.P);
        var turn = x.X * p.Y - x.Y * p.X;
        var r = ray.Radius;
        var begin = KerrRay.Lag(r, hole);
        // カメラの所では、丸め誤差の無い原点から始める。
        var next = from;
        for (var k = 0; k < KerrRay.MostSteps && hole.Mass > 0f; k++)
        {
            var (last, start, before) = (ray, x, r);
            var step = KerrRay.Step(r, hole) / XMath.Max(p.Length(), hole.Energy);
            ray = KerrRay.Advanced(ray, step, hole);
            (x, p) = (ray.X, ray.P);
            r = ray.Radius;
            from = next;
            next = new(Intersection.Miss, 0f, 0f);
            if (hole.GasRadial > 0 && XMath.Min(before, r) < hole.GasOuter)
                gas = GasGlow.Through(gas, last, ray, step, camera.Shift(d), hole, table);
            // 気体が濃くて、もう奥が見えない。
            if (gas.Left < 1e-3f)
            {
                id = -1;
                break;
            }
            if (hole.JetGlow > 0f)
                sheet = PolarJet.Through(sheet, last, ray, step, camera.Shift(d), begin, jitter, hole, table);
            // 円盤の面（z = 0）を横切ったか。横切る所は、両端の位置と速さをつなぐ3次式で求める。
            var disk = 2f;
            var radius = 0f;
            if (hole.DiskHeight > 0f)
            {
                sheet = DiskGas.Through(sheet, last, ray, step, turn, camera.Shift(d), begin, jitter, camera, hole, table);
                if (sheet.Left < 0.004f)
                {
                    id = -2;
                    break;
                }
            }
            else if (hole.DiskOuter > 0f && start.Z * x.Z <= 0f && start.Z != x.Z)
            {
                var share = Crossing(last, ray, step, hole);
                radius = KerrRay.RadiusAt(Between(last, ray, step, share, hole), hole.Spin);
                if (radius >= hole.DiskInner && radius <= hole.DiskOuter)
                    disk = share;
            }
            // 両端を結ぶ線分は、両端より少し内側を通ることがある。
            if (XMath.Max(before, r) >= hole.ShellInner && XMath.Min(before, r) * 0.8f <= hole.ShellOuter)
            {
                if (from.X == Intersection.Miss)
                    from = hole.Center + hole.FromHole(KerrRay.ToWorld(start, before, hole));
                next = hole.Center + hole.FromHole(KerrRay.ToWorld(x, r, hole));
                var way = next - from;
                var size = way.Length();
                direction = way * (1f / size);
                length = last.Time - (KerrRay.Lag(before, hole) - begin);
                // 遠くの人の時計で、光がこの線分を進むのにかかった時間。
                var pace = (ray.Time - (KerrRay.Lag(r, hole) - begin) - length) / size;
                var (hit, other) = Nearest(from, direction, length, camera, shapes, nodes, triangles, size * XMath.Min(disk, 1f), pace);
                if (other >= 0)
                {
                    // これより後は、光が出た時刻までの時間として使う。
                    length += hit.T * pace;
                    impulse = last.P + (p - last.P) * (hit.T / size);
                    var place = hole.ToHole(from + direction * hit.T - hole.Center);
                    (id, found, depth) = (other, hit, KerrRay.Depth(place, KerrRay.RadiusAt(place, hole.Spin), hole));
                    break;
                }
            }
            if (disk <= 1f)
            {
                var place = KerrRay.ToWorld(Between(last, ray, step, disk, hole), radius, hole);
                var speed = KerrRay.Velocity(last, hole) * (1f - disk) + KerrRay.Velocity(ray, hole) * disk;
                var spent = last.Time + (ray.Time - last.Time) * disk - (KerrRay.Lag(radius, hole) - begin);
                sheet = sheet.Through(Glow(radius, turn, place, XMath.Abs(speed.Z) / speed.Length(), spent, camera, camera.Shift(d), hole, table));
                if (sheet.Left < 0.004f)
                {
                    id = -2;
                    break;
                }
            }
            if (!(r > hole.Lost))
                break;
            if (r > hole.Far && r > before)
            {
                id = -1;
                direction = hole.FromHole(KerrRay.ToWorld(KerrRay.Velocity(ray, hole), r, hole)).Normalized();
                break;
            }
        }
        return new(id, found, from, direction, length, depth, turn, impulse, gas, sheet);
    }

    /// <summary>1歩の間の、始めから share の割合だけ進んだ所の位置。</summary>
    private static Float3 Between(KerrRay a, KerrRay b, float step, float share, KerrData hole)
    {
        var (u, v) = (KerrRay.Velocity(a, hole) * step, KerrRay.Velocity(b, hole) * step);
        var (s, t) = (share, 1f - share);
        return a.X * (t * t * (1f + 2f * s)) + b.X * (s * s * (3f - 2f * s)) + u * (s * t * t) - v * (s * s * t);
    }

    private static float Crossing(KerrRay a, KerrRay b, float step, KerrData hole)
    {
        var (low, high) = (0f, 1f);
        var from = a.X;
        for (var i = 0; i < 16; i++)
        {
            var middle = (low + high) * 0.5f;
            if (Between(a, b, step, middle, hole).Z * from.Z > 0f)
                low = middle;
            else
                high = middle;
        }
        return (low + high) * 0.5f;
    }

    /// <summary>円盤の光。温度と、ガスの動きと重力による振動数のずれから求める。</summary>
    /// <param name="radius">横切った所の r。</param>
    /// <param name="turn">光の、回転軸のまわりの角運動量。</param>
    /// <param name="place">横切った所の、遠くの人の座標での位置。</param>
    /// <param name="steep">光線と円盤の面の法線がなす角の余弦。</param>
    /// <param name="spent">そこからカメラまで光が進んだ時間。</param>
    private static DiskLight Glow(float radius, float turn, Float3 place, float steep, float spent, CameraData camera, float arriving, KerrData hole, ArrayView<float> table)
    {
        // 時間を逆にした時空では、ガスも逆に回る。
        var (a, r) = (-hole.Spin / hole.Mass, radius / hole.Mass);
        var slow = 1f / (r * XMath.Sqrt(r));
        var time = (1f + a * slow) / XMath.Sqrt(1f - 3f / r + 2f * a * slow);
        var rate = 1f / (1f / slow + a);
        var factor = arriving / (time * (hole.Energy + rate * turn / hole.Mass));
        if (hole.DiskShift < 1f)
            factor = XMath.Exp(XMath.Log(factor) * hole.DiskShift);
        var spot = XMath.Log(radius / hole.DiskInner) / XMath.Log(hole.DiskOuter / hole.DiskInner) * (KerrRay.DiskSize - 1);
        var cell = XMath.Clamp((int)spot, 0, KerrRay.DiskSize - 2);
        var share = XMath.Clamp(spot - cell, 0f, 1f);
        var heat = (table[hole.DiskFirst + cell] * (1f - share) + table[hole.DiskFirst + cell + 1] * share) * factor;
        var thick = hole.DiskDepth;
        if (hole.DiskDetail > 0f)
        {
            // 1画素が覆う、半径の対数の幅。
            var width = spent * camera.PixelSize / (radius * XMath.Max(steep, 0.05f));
            var uneven = DiskPattern.At(XMath.Log(radius / hole.DiskInner), XMath.Atan2(place.Y, place.X), rate, hole.Age - spent / hole.Mass, width);
            heat *= 1f + hole.DiskDetail * (0.68f + 0.5f * uneven - 1f);
            // 外の縁では、ガスがだんだん薄くなる。
            var edge = XMath.Clamp((hole.DiskOuter - radius) / (0.5f * (hole.DiskOuter - hole.DiskInner)), 0f, 1f);
            thick *= 1f + hole.DiskDetail * ((0.05f + 2.4f * uneven * uneven) * edge * edge * (3f - 2f * edge) - 1f);
        }
        var left = XMath.Exp(-thick / XMath.Max(steep, 0.02f));
        return new(heat > 1e-3f ? DopplerTable.Tinted(hole.ShiftFirst, heat, heat, new(hole.Exposure, hole.Exposure, hole.Exposure), table) * (1f - left) : new(0f, 0f, 0f), left);
    }

    private static void BentPickKernel(Index1D index, CameraData camera, KerrData hole, int pixel, ArrayView<ShapeData> shapes, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<float> table, ArrayView<int> result) =>
        result[index] = Travel(Ray(camera, pixel), camera, hole, shapes, nodes, triangles, table) is var end && end.Disk.Left < 0.5f ? -2 : end.Id;

    private static void BentBlock(Index1D block, int size, CameraData camera, KerrData hole, ArrayView<ShapeData> shapes, ArrayView<LightData> lights,
        ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<float> warmth, ArrayView<float> sky, ArrayView<Float3> color, ArrayView<float> depth, ArrayView<Float3> normal)
    {
        var end = XMath.Min((block + 1) * size, color.IntLength);
        for (var i = block * size; i < end; i++)
            BentTrace(i, camera, hole, shapes, lights, nodes, triangles, warmth, sky, color, depth, normal);
    }

    private static void BentTrace(int index, CameraData camera, KerrData hole, ArrayView<ShapeData> shapes, ArrayView<LightData> lights,
        ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<float> warmth, ArrayView<float> sky, ArrayView<Float3> color, ArrayView<float> depth, ArrayView<Float3> normal)
    {
        var d = Ray(camera, index);
        var end = Travel(d, camera, hole, shapes, nodes, triangles, warmth);
        var seen = new Float3(0f, 0f, 0f);
        depth[index] = Intersection.Miss;
        if (end.Id == -1 && hole.Sky != 0)
            seen = Starlight.Seen(end.Direction, camera.PixelSize, camera.Shift(d) / hole.Energy, hole.ShiftFirst, warmth, sky);
        if (end.Id >= 0)
        {
            var (n, shade) = Facing(end.Hit, end.Direction);
            var length = end.Length;
            (depth[index], normal[index]) = (length, n);
            // 光を出した時の振動数を、物体と一緒に動く人が測ったもの。
            var shape = shapes[end.Id];
            var share = shape.Share(length);
            var sent = shape.FlowTime > 0f ? hole.Energy * (shape.FlowTime + shape.FlowTimeTurn * share) - Float3.Dot(end.Momentum, shape.Flow + shape.FlowTurn * share) : hole.Energy / XMath.Sqrt(XMath.Max(1f - end.Depth, 1e-6f));
            var speed = shape.Speed + shape.SpeedTurn * share;
            // Shade は、動きによる振動数の変わり方を自分で掛けるので、先に割っておく。
            var arriving = camera.Shift(d) / sent * Aberrated(end.Direction, speed, 1f / XMath.Sqrt(1f - speed.LengthSquared())).Factor;
            // 物体の近くでは、照明の光はまっすぐ進むとみなす。
            seen = Shade(end.Id, end.From + end.Direction * end.Hit.T, n * (length * camera.PixelSize * 0.5f), shade, end.Direction, length, arriving, shapes, lights, nodes, triangles, warmth);
        }
        seen = end.Disk.Light + seen * end.Disk.Left;
        if (hole.GasRadial > 0)
        {
            // 電波の強さを表す色を、後ろの物に重ねる。
            var glow = GasGlow.Color(end.Gas.Glow);
            seen *= end.Gas.Left;
            seen = new(Linear(XMath.Min(Srgb(seen.X) + glow.X, 1f)), Linear(XMath.Min(Srgb(seen.Y) + glow.Y, 1f)), Linear(XMath.Min(Srgb(seen.Z) + glow.Z, 1f)));
        }
        color[index] = seen;
    }
}
