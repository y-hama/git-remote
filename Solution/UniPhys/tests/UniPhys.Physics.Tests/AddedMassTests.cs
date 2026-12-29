using UniPhys.Physics.Validation;
using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

/// <summary>式の水の、向きによる付加質量。理想流体の理論の値と比べる。</summary>
public class AddedMassTests
{
    private static void Near(double actual, double expected, double tolerance) => Assert.InRange(actual, expected - tolerance, expected + tolerance);

    [Fact]
    public void 球と細長い楕円体と円板の付加質量は理論の値になる()
    {
        var sphere = AddedMass.Of(SolidKind.Sphere, new(0.1, 0.1, 0.1), 4.0 / 3 * Math.PI * 1e-3, 1000);
        var water = 1000 * 4.0 / 3 * Math.PI * 1e-3;
        Near(sphere.Mass.X, 0.5 * water, 1e-9);
        Near(sphere.Inertia.X, 0, 1e-12);

        // 長軸と短軸が 2:1 の回転楕円体（Lamb の表: 長軸の向き 0.2100、横向き 0.7040、回転 0.2394 倍）。
        var spheroid = AddedMass.Of(SolidKind.Box, new(0.2, 0.1, 0.1), 4.0 / 3 * Math.PI * 0.002, 1000);
        var displaced = 1000 * 4.0 / 3 * Math.PI * 0.002;
        Near(spheroid.Mass.X / displaced, 0.2100, 5e-4);
        Near(spheroid.Mass.Y / displaced, 0.7040, 5e-4);
        Near(spheroid.Mass.Z, spheroid.Mass.Y, 1e-9);
        Near(spheroid.Inertia.Y / (displaced * (0.04 + 0.01) / 5), 0.2394, 5e-4);
        Near(spheroid.Inertia.X, 0, 1e-12);

        // 厚さのとても薄い円板（楕円体）の面に垂直な向きは 8/3 ρa³。
        var disc = AddedMass.Of(SolidKind.Sphere, new(0.1, 0, 0), 1, 1000);
        Assert.True(disc.Mass.X > 0);
        var thin = AddedMass.Of(SolidKind.Box, new(0.1, 0.1, 1e-5), 4.0 / 3 * Math.PI * 1e-7, 1000);
        Near(thin.Mass.Z, 8.0 / 3 * 1000 * 1e-3, 0.01);
    }

    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    public void 式の水の中の細長い体は向きごとの付加質量で加速する(int axis)
    {
        // 重力の無い水の中で、体を一定の力で押す。抵抗が効く前の速さは、力 ÷ (質量 + その向きの付加質量) × 時間。
        var half = new Vector3D(0.2, 0.05, 0.05);
        using var devices = new ComputeDevices(cpuOnly: true);
        using var batch = Water(devices, half, 500, Vector3D.Zero, Vector3D.Zero);
        var volume = 8 * half.X * half.Y * half.Z;
        var added = AddedMass.Of(SolidKind.Box, half, volume, 1000).Mass;
        // 短い時間なら、抵抗はまだ効かない。付加質量の力は約1刻み遅れるので、刻みを細かくする。
        const double force = 0.5, time = 0.05;
        var push = axis == 0 ? new Vector3D(force, 0, 0) : new(0, force, 0);
        for (var i = 0; i < 200; i++)
        {
            batch.Push(0, 0, push * (time / 200), new Vector3D(push.X, push.Y, 0) * 0, Vector3D.Zero);
            batch.Step(time / 200);
        }
        var (velocity, _) = batch.Speed(0, 0);
        var expected = force * time / (500 * volume + (axis == 0 ? added.X : added.Y));
        Near(axis == 0 ? velocity.X : velocity.Y, expected, 0.02 * expected);
    }

    [Fact]
    public void 斜めに進む細長い体は流れに横向きになる向きに回る()
    {
        // 向きで付加質量が違う体は、回す力（Munk モーメント −速度 × 付加運動量）を受ける。
        var half = new Vector3D(0.2, 0.05, 0.05);
        const double speed = 0.05, time = 0.02;
        using var devices = new ComputeDevices(cpuOnly: true);
        using var batch = Water(devices, half, 1000, new(0, 0, 0), new(speed, speed, 0));
        for (var i = 0; i < 200; i++)
            batch.Step(time / 200);
        var volume = 8 * half.X * half.Y * half.Z;
        var (added, turning) = AddedMass.Of(SolidKind.Box, half, volume, 1000);
        var inertia = 1000 * volume * (half.X * half.X + half.Y * half.Y) / 3 + turning.Z;
        var expected = -speed * speed * (added.Y - added.X) * time / inertia;
        var (_, angular) = batch.Speed(0, 0);
        Near(angular.Z, expected, 0.03 * Math.Abs(expected));
    }

    [Fact]
    public void 水面より上の体は付加質量が無く重力の加速度で落ちる()
    {
        using var devices = new ComputeDevices(cpuOnly: true);
        using var batch = Water(devices, new(0.2, 0.05, 0.05), 500, new(0, 0, 20), Vector3D.Zero, new(0, 0, -9.80665));
        for (var i = 0; i < 240; i++)
            batch.Step(1.0 / 240);
        var (velocity, _) = batch.Speed(0, 0);
        Near(velocity.Z, -9.80665, 0.1);
    }

    [Fact]
    public void 外殻の内側の重りは水に触れず傾いた体は起き上がる向きに回る()
    {
        // 水と同じ重さの体: 700 kg/m³ の外殻の下側に、重りを入れる。重りの分の浮力は数えないので、沈みも浮きもしない。
        var half = new Vector3D(0.1, 0.05, 0.05);
        var inner = new Vector3D(0.08, 0.03, 0.01);
        var turn = QuaternionD.FromAxisAngle(Vector3D.UnitX, 0.3);
        ContinuumBody Part(Vector3D size, Vector3D offset, double density)
        {
            var shape = SolidShape.Box(size);
            var at = turn.Rotate(offset);
            var reach = Vector3D.One * shape.Radius;
            return new(Scenarios.Steel with { Density = density }, p => shape.Look(turn.Conjugate().Rotate(p - at)).Distance < 0, at - reach, at + reach, _ => Vector3D.Zero)
            {
                Exact = (shape, new(at, turn)),
            };
        }
        var share = inner.X * inner.Y * inner.Z / (half.X * half.Y * half.Z);
        var hull = Part(half, Vector3D.Zero, 700);
        // 外殻の範囲（回した直方体を囲む箱）ではなく、外殻の向きで内側かを調べる。
        var weight = Part(inner, new(0, 0, -0.035), (1000 - 700) / share);
        using var devices = new ComputeDevices(cpuOnly: true);
        using var batch = new RigidBatch<double, Fp64>(devices.AcceleratorFor(DeviceRole.Physics), 1, [hull, weight], group: [0, 0], gravity: new(0, 0, -9.80665), water: new(new(-5, -5, -5), new(5, 5, 5), 1000));
        for (var i = 0; i < 48; i++)
            batch.Step(1.0 / 240);
        var (velocity, angular) = batch.Speed(0, 0);
        Near(velocity.Z, 0, 0.01);
        Assert.True(angular.X < -0.1, $"{angular.X}");
    }

    private static RigidBatch<double, Fp64> Water(ComputeDevices devices, Vector3D half, double density, Vector3D at, Vector3D velocity, Vector3D gravity = default)
    {
        var shape = SolidShape.Box(half);
        var body = new ContinuumBody(Scenarios.Steel with { Density = density }, p => shape.Look(p - at).Distance < 0, at - half, at + half, _ => velocity)
        {
            Exact = (shape, new(at, QuaternionD.Identity)),
        };
        return new(devices.AcceleratorFor(DeviceRole.Physics), 1, [body], gravity: gravity, water: new(new(-5, -5, -5), new(5, 5, 5), 1000));
    }
}
