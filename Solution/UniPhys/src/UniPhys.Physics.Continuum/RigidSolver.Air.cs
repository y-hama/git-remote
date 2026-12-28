using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>周りの媒質が剛体に働かせる力（浮力、抗力、揚力、回転への抵抗）。式は <see cref="Aerodynamics{T, TReal}"/>。</summary>
public sealed partial class RigidSolver
{
    private MediumData<double> medium;
    private bool plates;
    private AirShape[]? shapes;
    /// <summary>まとまりごとの、今の媒質の力と、重心のまわりのモーメント。</summary>
    private (Vector3D Force, Vector3D Torque)[] air = [];

    /// <summary>周りの媒質を決める。low から high の直方体は、格子で流体を計算しているので、式の力を働かせない。</summary>
    public void Surround(Medium around, Vector3D low = default, Vector3D high = default)
    {
        medium = AirShape.Data(around, low, high);
        shapes = around.Kind == MediumKind.Vacuum ? null : [.. parts.Select(p => AirShape.Of(p.Shape))];
        plates = shapes?.Any(s => Aerodynamics<double, Fp64>.IsPlate(s.Shape)) ?? false;
        Array.Clear(air);
        FindForces(0);
        TimeStep = NextStep(longestStep).Step;
    }

    private static Vec3<double> Vec(Vector3D v) => new(v.X, v.Y, v.Z);

    /// <summary>何にも支えられず、つながれていない1つだけの物。付加質量は、この時だけ入れる。</summary>
    private bool Loose(int group) =>
        !groups[group].Pinned && parts.Count(p => p.Group == group) == 1
        && !joints.Any(j => Exists(j) && (j.A == group || j.B == group)) && !supports.Any(s => s.A == group || s.B == group);

    /// <summary>媒質の力を求めて、force と moment に加える。</summary>
    private void FindAir(double elapsed)
    {
        if (shapes is null)
            return;
        if (air.Length != groups.Length)
            air = new (Vector3D, Vector3D)[groups.Length];
        Array.Clear(air);
        var (low, high) = (new Vector3D(medium.Low.X, medium.Low.Y, medium.Low.Z), new Vector3D(medium.High.X, medium.High.Y, medium.High.Z));
        var step = elapsed > 0 ? elapsed : TimeStep;
        for (var p = 0; p < parts.Length; p++)
        {
            var i = parts[p].Group;
            var g = groups[i];
            if (!g.Moves)
                continue;
            var (shape, own) = (shapes[p], parts[p].Shape);
            var center = g.Place(own.Exact is var (solid, pose) ? pose.Transform(solid.Center) : own.MassCenter);
            if (center.X > low.X && center.X < high.X && center.Y > low.Y && center.Y < high.Y && center.Z > low.Z && center.Z < high.Z)
                continue;
            var around = Aerodynamics<double, Fp64>.At(medium, center.Z);
            var flow = new Vector3D(around.Flow.X, around.Flow.Y, around.Flow.Z);
            var relative = g.VelocityAt(center) - flow;
            var turn = own.Exact is var (_, placed) ? (g.Motion.Orientation * placed.Rotation).Normalized() : g.Motion.Orientation;
            var (force, torque) = shape.Act(turn, around, relative, g.Angular);
            // この物体の分の質量で、抵抗の強さを見る。
            var mass = own.Mass;
            if (relative.Length > 0 && mass > 0)
                force *= Aerodynamics<double, Fp64>.Average(force.Length * step / (mass * relative.Length));
            var buoyancy = gravity * (-around.Density * shape.Shape.Volume);
            force += buoyancy;
            if (Loose(i))
            {
                var (pushed, turned) = (Vec(force), Vec(torque));
                Aerodynamics<double, Fp64>.Carried(shape.Wet(turn), around.Density, mass, Vec(gravity), Vec(relative), Vec(g.Angular), ref pushed, ref turned);
                (force, torque) = (new(pushed.X, pushed.Y, pushed.Z), new(turned.X, turned.Y, turned.Z));
            }
            var middle = g.Place(g.MassCenter);
            var total = torque + Vector3D.Cross(center - middle, force);
            air[i] = (air[i].Force + force, air[i].Torque + total);
        }
        for (var i = 0; i < groups.Length; i++)
            (this.force[i], moment[i]) = (this.force[i] + air[i].Force, moment[i] + air[i].Torque);
    }

    /// <summary>刻みの前後の媒質の力の平均で、出入りした運動量と仕事を数える。運動もその平均で進むため。</summary>
    private void AccountAir((Vector3D Force, Vector3D Torque)[] before, (Motion Motion, Vector3D Velocity, Vector3D Angular)[] start, double time)
    {
        if (shapes is null || before.Length != air.Length)
            return;
        for (var i = 0; i < groups.Length; i++)
        {
            var g = groups[i];
            if (!g.Moves)
                continue;
            var (push, torque) = ((before[i].Force + air[i].Force) * 0.5, (before[i].Torque + air[i].Torque) * 0.5);
            var center = g.Place(g.MassCenter);
            var velocity = (start[i].Velocity + Vector3D.Cross(start[i].Angular, center - start[i].Motion.Position) + g.VelocityAt(center)) * 0.5;
            Work += (Vector3D.Dot(push, velocity) + Vector3D.Dot(torque, (start[i].Angular + g.Angular) * 0.5)) * time;
            if (g.Pinned)
                continue;
            outsideMomentum += push * time;
            outsideAngular += (Vector3D.Cross(center, push) + torque) * time;
        }
    }
}
