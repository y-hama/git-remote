namespace Env3D.UI.Services;

public enum GizmoMode { Translate, Rotate, Scale }
public enum GizmoSpace { World, Local }

/// <summary>位置・回転・拡大。</summary>
public sealed record Xform(V3 Position, Q4 Rotation, V3 Scale)
{
    public static readonly Xform Identity = new(new(0, 0, 0), Q4.Identity, new(1, 1, 1));
    public static Xform Of(EntityDoc e) => new(V3.From(e.Position), Q4.From(e.Rotation), V3.From(e.Scale));

    /// <summary>親の配置に子の (局所の) 配置を重ねる。拡大は成分ごとの積。</summary>
    public static Xform Compose(Xform p, Xform c)
    {
        var sp = new V3(c.Position.X * p.Scale.X, c.Position.Y * p.Scale.Y, c.Position.Z * p.Scale.Z);
        return new(p.Position + p.Rotation.Rotate(sp), (p.Rotation * c.Rotation).Normalized(),
            new(p.Scale.X * c.Scale.X, p.Scale.Y * c.Scale.Y, p.Scale.Z * c.Scale.Z));
    }

    /// <summary>Compose(p, x) = w となる x。</summary>
    public static Xform Relative(Xform p, Xform w)
    {
        var inv = p.Rotation.Conj();
        var d = inv.Rotate(w.Position - p.Position);
        return new(new(d.X / p.Scale.X, d.Y / p.Scale.Y, d.Z / p.Scale.Z), (inv * w.Rotation).Normalized(),
            new(w.Scale.X / p.Scale.X, w.Scale.Y / p.Scale.Y, w.Scale.Z / p.Scale.Z));
    }
}

public abstract record Handle
{
    public sealed record Axis(int Index) : Handle;
    public sealed record Plane(int Index) : Handle;
    public sealed record Ring(int Index) : Handle;
    public sealed record ScaleAxis(int Index) : Handle;
    public sealed record Uniform : Handle;
}

public sealed record SnapSettings(double Move = 0.1, double RotateDeg = 15, double Scale = 0.1)
{
    public static readonly SnapSettings Default = new();
}

public sealed record DragStart(Handle Handle, Xform World, V3[] Axes, V3 AnchorPoint, double AnchorT, double Size, (double U, double V) Screen, bool NonUniform);

/// <summary>選択とギズモの計算 (設計 03 §4)。値はすべて倍精度。</summary>
public static class GizmoMath
{
    private static readonly V3[] Axes3 = [new(1, 0, 0), new(0, 1, 0), new(0, 0, 1)];

    public static Xform WorldXform(SceneDoc scene, EntityDoc e)
    {
        var seen = new HashSet<long>();
        var t = Xform.Of(e);
        var cur = e;
        while (cur is not null && cur.Parent is { } pid && seen.Add(cur.Id))
        {
            cur = scene.Entities.FirstOrDefault(x => x.Id == pid);
            if (cur is not null) t = Xform.Compose(Xform.Of(cur), t);
        }
        return t;
    }

    public static Xform ParentWorld(SceneDoc scene, EntityDoc e)
        => e.Parent is { } p && scene.Entities.FirstOrDefault(x => x.Id == p) is { } pe ? WorldXform(scene, pe) : Xform.Identity;

    public static V3[] GizmoAxes(Xform w, GizmoSpace space) => space == GizmoSpace.World ? Axes3 : Axes3.Select(a => w.Rotation.Rotate(a)).ToArray();

    /// <summary>光線と直線 (点 o、方向 a) の最接近点での直線上のパラメータ。ほぼ平行なら null。</summary>
    public static double? ClosestOnLine(V3 ro, V3 rd, V3 o, V3 a)
    {
        var w = ro - o; var b = rd.Dot(a); var denom = 1 - b * b;
        if (denom < 1e-9) return null;
        var d = rd.Dot(w); var e = a.Dot(w);
        return (e - b * d) / denom;
    }

    public static V3? RayPlane(V3 ro, V3 rd, V3 o, V3 n)
    {
        var den = rd.Dot(n);
        if (Math.Abs(den) < 1e-12) return null;
        var t = (o - ro).Dot(n) / den;
        return t > 0 ? ro + rd * t : null;
    }

    public static double Snap(double x, double step) => Math.Round(x / step) * step;

    public static DragStart? BeginDrag(Handle handle, Xform world, GizmoSpace space, V3 ro, V3 rd, double size, bool nonUniform, (double, double) screen)
    {
        var localAxes = space == GizmoSpace.Local || handle is Handle.ScaleAxis or Handle.Uniform;
        var axes = GizmoAxes(world, localAxes ? GizmoSpace.Local : GizmoSpace.World);
        var o = world.Position;
        double t = 0; V3 p = default;
        switch (handle)
        {
            case Handle.Axis a: if (ClosestOnLine(ro, rd, o, axes[a.Index]) is not { } t1) return null; else t = t1; break;
            case Handle.ScaleAxis a: if (ClosestOnLine(ro, rd, o, axes[a.Index]) is not { } t2) return null; else t = t2; break;
            case Handle.Plane a: if (RayPlane(ro, rd, o, axes[a.Index]) is not { } p1) return null; else p = p1; break;
            case Handle.Ring a: if (RayPlane(ro, rd, o, axes[a.Index]) is not { } p2) return null; else p = p2; break;
        }
        return new DragStart(handle, world, axes, p, t, size, screen, nonUniform);
    }

    public static Xform DragTo(DragStart s, V3 ro, V3 rd, bool snapOn, SnapSettings? snapCfg = null, (double U, double V)? screen = null)
    {
        snapCfg ??= SnapSettings.Default;
        var w = s.World; var o = w.Position;
        switch (s.Handle)
        {
            case Handle.Axis h:
            {
                if (ClosestOnLine(ro, rd, o, s.Axes[h.Index]) is not { } t) return w;
                var d = t - s.AnchorT;
                if (snapOn) d = Snap(d, snapCfg.Move);
                return w with { Position = o + s.Axes[h.Index] * d };
            }
            case Handle.Plane h:
            {
                if (RayPlane(ro, rd, o, s.Axes[h.Index]) is not { } p) return w;
                var d = p - s.AnchorPoint;
                if (snapOn)
                {
                    var idx = new[] { 0, 1, 2 }.Where(i => i != h.Index).ToArray();
                    var a = s.Axes[idx[0]]; var b = s.Axes[idx[1]];
                    d = a * Snap(d.Dot(a), snapCfg.Move) + b * Snap(d.Dot(b), snapCfg.Move);
                }
                return w with { Position = o + d };
            }
            case Handle.Ring h:
            {
                var n = s.Axes[h.Index];
                if (RayPlane(ro, rd, o, n) is not { } p) return w;
                var a = (s.AnchorPoint - o).Norm(); var b = (p - o).Norm();
                var ang = Math.Atan2(a.Cross(b).Dot(n), a.Dot(b));
                if (snapOn) ang = Snap(ang, snapCfg.RotateDeg * Math.PI / 180);
                return w with { Rotation = (Q4.Axis(n, ang) * w.Rotation).Normalized() };
            }
        }
        double f;
        if (s.Handle is Handle.ScaleAxis sh)
        {
            if (ClosestOnLine(ro, rd, o, s.Axes[sh.Index]) is not { } t) return w;
            f = 1 + (t - s.AnchorT) / s.Size;
        }
        else
        {
            var cur = screen ?? s.Screen;
            f = 1 + ((cur.U - s.Screen.U) - (cur.V - s.Screen.V)) * 4;
        }
        if (snapOn) f = Snap(f, snapCfg.Scale);
        f = Math.Max(f, 1e-3);
        var sc = new[] { w.Scale.X, w.Scale.Y, w.Scale.Z };
        if (s.Handle is Handle.ScaleAxis sa && s.NonUniform) sc[sa.Index] *= f;
        else for (var i = 0; i < 3; i++) sc[i] *= f;
        return w with { Scale = new V3(sc[0], sc[1], sc[2]) };
    }
}
