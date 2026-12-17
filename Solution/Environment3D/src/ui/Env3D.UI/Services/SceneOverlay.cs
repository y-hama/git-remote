using System.Globalization;
using System.Text;
using Env3D.Protocol;

namespace Env3D.UI.Services;

/// <summary>SVG の 1 つの図形 (画素座標)。</summary>
public sealed record Prim(string D, string Color, double Width, double Opacity = 1, string Fill = "none", string Kind = "line");

/// <summary>
/// Scene ビューの上に重ねる層 (設計 03 §3〜4): 選択物の輪郭、光源の印、ギズモ。以前は three.js、今は C# が SVG の図形を作る。
/// ドラッグ中は輪郭とギズモだけを動かして即時に表示し、離したときに 1 回だけ編集を送る。
/// </summary>
public sealed class SceneOverlay
{
    private const string Orange = "#ff9a20", LightColor = "#ffe070", Hover = "#ffd040";
    private static readonly string[] AxisColors = ["#e05050", "#50c050", "#5080f0"];
    private const double LightPickPx = 12, ClickSlop = 4, HandlePx = 9;

    private readonly Env3DClient _c;
    public SceneOverlay(Env3DClient c) { _c = c; }

    public Camera? Camera { get; set; }
    public double Width { get; set; } = 1;
    public double Height { get; set; } = 1;
    public GizmoMode Mode { get; set; } = GizmoMode.Translate;
    public GizmoSpace Space { get; set; } = GizmoSpace.World;
    public Handle? HoverHandle { get; private set; }

    private sealed record Drag(DragStart Start, long Id, Xform Preview);
    private Drag? _drag;
    private (double X, double Y, bool Additive)? _down;
    private bool _simDrag;
    private (long Id, Xform World, long Version)? _hold;

    private double Aspect => Width / Math.Max(1, Height);
    private SceneDoc? Scene => _c.Scene;

    private EntityDoc? Primary => _c.Selection.Count == 0 || Scene is null ? null : Scene.Entities.FirstOrDefault(e => e.Id == _c.Selection[^1]);

    private Xform WorldOf(EntityDoc e)
    {
        if (_drag is { } d)
        {
            if (d.Id == e.Id) return d.Preview;
            // ドラッグ中の物体の子孫も一緒に動かす
            var chain = new List<EntityDoc>(); var cur = (EntityDoc?)e; var guard = 0;
            while (cur is not null && cur.Id != d.Id && guard++ < 1000)
            {
                chain.Add(cur);
                cur = cur.Parent is { } pid ? Scene!.Entities.FirstOrDefault(x => x.Id == pid) : null;
            }
            if (cur is not null)
            {
                var t = d.Preview;
                for (var i = chain.Count - 1; i >= 0; i--) t = Xform.Compose(t, Xform.Of(chain[i]));
                return t;
            }
        }
        if (_hold is { } h && h.Version == _c.Version && h.Id == e.Id) return h.World;
        return GizmoMath.WorldXform(Scene!, e);
    }

    // ---- 投影 ----
    private (double X, double Y)? Px(V3 p)
    {
        var s = Camera!.Project(p, Aspect);
        return s is null ? null : (s.Value.U * Width, s.Value.V * Height);
    }

    private double GizmoSize(V3 at)
    {
        var d = (at - Camera!.Position).Length;
        return Math.Max(d, 1e-12) * Math.Tan(Camera.FovYDeg * Math.PI / 360) * 0.28;
    }

    /// <summary>線分 (世界座標) を近い面で切って画素座標にする。完全に後ろなら null。</summary>
    private ((double, double), (double, double))? Seg(V3 a, V3 b)
    {
        var cam = Camera!; var f = cam.Forward; var near = Math.Max(cam.Distance * 1e-4, 1e-12);
        var za = (a - cam.Position).Dot(f); var zb = (b - cam.Position).Dot(f);
        if (za < near && zb < near) return null;
        if (za < near) a = a + (b - a) * ((near - za) / (zb - za));
        else if (zb < near) b = b + (a - b) * ((near - zb) / (za - zb));
        if (Px(a) is not { } pa || Px(b) is not { } pb) return null;
        return (pa, pb);
    }

    private static double Hyp(double a, double b) => Math.Sqrt(a * a + b * b);
    private static string N(double v) => v.ToString("0.##", CultureInfo.InvariantCulture);

    private string Path(IEnumerable<(V3, V3)> segs)
    {
        var sb = new StringBuilder();
        foreach (var (a, b) in segs)
            if (Seg(a, b) is { } s) sb.Append($"M{N(s.Item1.Item1)} {N(s.Item1.Item2)}L{N(s.Item2.Item1)} {N(s.Item2.Item2)}");
        return sb.ToString();
    }

    private static IEnumerable<(V3, V3)> Polyline(IList<V3> pts, bool close)
    {
        for (var i = 0; i + 1 < pts.Count; i++) yield return (pts[i], pts[i + 1]);
        if (close && pts.Count > 2) yield return (pts[^1], pts[0]);
    }

    private static List<V3> Circle(int axis, double r, int n, double h = 0)
    {
        var pts = new List<V3>();
        for (var i = 0; i < n; i++)
        {
            var a = i * Math.PI * 2 / n; double c = Math.Cos(a) * r, s = Math.Sin(a) * r;
            pts.Add(axis switch { 0 => new V3(h, c, s), 1 => new V3(c, h, s), _ => new V3(c, s, h) });
        }
        return pts;
    }

    // ---- 形状の輪郭 (局所座標、拡大前) ----
    private static IEnumerable<(V3, V3)> OutlineLocal(EntityDoc e)
    {
        if (!e.Components.TryGetValue("Shape", out var sh) || sh.ValueKind != System.Text.Json.JsonValueKind.Object) yield break;
        var s = Mass.ShapeDoc.From(sh)!;
        var r = s.Radius; var hh = s.HalfHeight; var he = s.He;
        switch (s.Kind)
        {
            case "sphere":
                foreach (var ax in new[] { 0, 1, 2 }) foreach (var seg in Polyline(Circle(ax, r, 32), true)) yield return seg;
                break;
            case "box":
                foreach (var sg in BoxEdges(he)) yield return sg;
                break;
            case "cylinder":
                foreach (var sg in Polyline(Circle(1, r, 24, hh), true)) yield return sg;
                foreach (var sg in Polyline(Circle(1, r, 24, -hh), true)) yield return sg;
                for (var i = 0; i < 4; i++) { var a = i * Math.PI / 2; yield return (new(Math.Cos(a) * r, -hh, Math.Sin(a) * r), new(Math.Cos(a) * r, hh, Math.Sin(a) * r)); }
                break;
            case "capsule":
                foreach (var sg in Polyline(Circle(1, r, 24, hh), true)) yield return sg;
                foreach (var sg in Polyline(Circle(1, r, 24, -hh), true)) yield return sg;
                for (var i = 0; i < 4; i++) { var a = i * Math.PI / 2; yield return (new(Math.Cos(a) * r, -hh, Math.Sin(a) * r), new(Math.Cos(a) * r, hh, Math.Sin(a) * r)); }
                foreach (var (dx, dz) in new[] { (1.0, 0.0), (0.0, 1.0) })
                    foreach (var sign in new[] { 1.0, -1.0 })
                    {
                        var arc = new List<V3>();
                        for (var i = 0; i <= 12; i++) { var a = i * Math.PI / 12; arc.Add(new(dx * Math.Cos(a) * r, sign * (hh + Math.Sin(a) * r), dz * Math.Cos(a) * r)); }
                        foreach (var sg in Polyline(arc, false)) yield return sg;
                    }
                break;
            case "plane":
                foreach (var sg in Polyline([new(-5, 0, -5), new(5, 0, -5), new(5, 0, 5), new(-5, 0, 5)], true)) yield return sg;
                break;
            default:
                foreach (var sg in BoxEdges([0.5, 0.5, 0.5])) yield return sg;
                break;
        }
    }

    private static IEnumerable<(V3, V3)> BoxEdges(double[] he)
    {
        V3 C(int i) => new((i & 1) == 0 ? -he[0] : he[0], (i & 2) == 0 ? -he[1] : he[1], (i & 4) == 0 ? -he[2] : he[2]);
        for (var i = 0; i < 8; i++) for (var b = 1; b <= 4; b <<= 1) if ((i & b) == 0) yield return (C(i), C(i | b));
    }

    /// <summary>光源の印 (局所座標、大きさ 1)。星形と、光の向き (局所 -Y) の線。</summary>
    private static IEnumerable<(V3, V3)> LightLocal(string kind)
    {
        var r = 0.35;
        foreach (var d in new[] { new V3(1, 0, 0), new V3(0, 1, 0), new V3(0, 0, 1), new V3(.7, .7, 0), new V3(.7, -.7, 0), new V3(0, .7, .7), new V3(0, .7, -.7) })
            yield return (d * -r, d * r);
        if (kind == "directional")
        {
            foreach (var x in new[] { -0.3, 0, 0.3 }) yield return (new(x, -0.5, 0), new(x, -2, 0));
            yield return (new(-0.15, -1.75, 0), new(0, -2, 0)); yield return (new(0.15, -1.75, 0), new(0, -2, 0));
        }
        else if (kind == "spot")
        {
            const int n = 8;
            for (var i = 0; i < n; i++)
            {
                double a = i * Math.PI * 2 / n, b = (i + 1) * Math.PI * 2 / n;
                yield return (new(Math.Cos(a) * .8, -1.6, Math.Sin(a) * .8), new(Math.Cos(b) * .8, -1.6, Math.Sin(b) * .8));
                if (i % 2 == 0) yield return (new(0, 0, 0), new(Math.Cos(a) * .8, -1.6, Math.Sin(a) * .8));
            }
        }
        else if (kind == "sphere")
        {
            const int n = 16;
            for (var i = 0; i < n; i++)
            {
                double a = i * Math.PI * 2 / n, b = (i + 1) * Math.PI * 2 / n;
                yield return (new(Math.Cos(a) * .6, Math.Sin(a) * .6, 0), new(Math.Cos(b) * .6, Math.Sin(b) * .6, 0));
                yield return (new(Math.Cos(a) * .6, 0, Math.Sin(a) * .6), new(Math.Cos(b) * .6, 0, Math.Sin(b) * .6));
            }
        }
    }

    private static V3 ToWorld(Xform t, V3 p, double s = 1) => t.Position + t.Rotation.Rotate(new V3(p.X * t.Scale.X * s, p.Y * t.Scale.Y * s, p.Z * t.Scale.Z * s));

    // ---- 描画 ----
    public string XHandle { get; private set; } = "";

    public List<Prim> Build()
    {
        var prims = new List<Prim>();
        XHandle = "";
        if (Camera is null || Scene is null) return prims;
        // 光源の印
        foreach (var e in Scene.Entities)
        {
            if (!e.Components.TryGetValue("Light", out var l) || !e.Visible) continue;
            var kind = l.ValueKind == System.Text.Json.JsonValueKind.Object && l.TryGetProperty("kind", out var k) ? k.GetString() ?? "directional" : "directional";
            var t = WorldOf(e); var size = GizmoSize(t.Position) * 0.35;
            var uni = new Xform(t.Position, t.Rotation, new V3(1, 1, 1));
            var d = Path(LightLocal(kind).Select(s => (ToWorld(uni, s.Item1, size), ToWorld(uni, s.Item2, size))));
            prims.Add(new Prim(d, _c.Selection.Contains(e.Id) ? Orange : LightColor, 1.5, 0.95, Kind: "light"));
        }
        // 選択物とその子孫の輪郭
        var ids = _c.Selection.ToHashSet();
        for (var grew = true; grew;)
        {
            grew = false;
            foreach (var e in Scene.Entities) if (e.Parent is { } p && ids.Contains(p) && ids.Add(e.Id)) grew = true;
        }
        foreach (var e in Scene.Entities.Where(e => ids.Contains(e.Id)))
        {
            var t = WorldOf(e);
            var d = Path(OutlineLocal(e).Select(s => (ToWorld(t, s.Item1), ToWorld(t, s.Item2))));
            if (d.Length > 0) prims.Add(new Prim(d, Orange, 1.5, 0.9, Kind: "outline"));
        }
        // ギズモ
        if (Primary is { } pe) BuildGizmo(prims, pe);
        return prims;
    }

    private (V3 Origin, double Size, V3[] Axes) GizmoFrame(EntityDoc p)
    {
        var t = WorldOf(p);
        var local = Space == GizmoSpace.Local || Mode == GizmoMode.Scale;
        return (t.Position, GizmoSize(t.Position), GizmoMath.GizmoAxes(t, local ? GizmoSpace.Local : GizmoSpace.World));
    }

    private IEnumerable<(Handle H, string Color, string D, string Fill, double Width, double Opacity)> GizmoShapes(V3 o, double size, V3[] ax)
    {
        for (var a = 0; a < 3; a++)
        {
            var col = AxisColors[a];
            string C(Handle h) => HoverHandle == h ? Hover : col;
            if (Mode is GizmoMode.Translate or GizmoMode.Scale)
            {
                var h = Mode == GizmoMode.Translate ? (Handle)new Handle.Axis(a) : new Handle.ScaleAxis(a);
                var line = Path([(o, o + ax[a] * (size * (Mode == GizmoMode.Translate ? 0.85 : 0.85)))]);
                yield return (h, C(h), line, "none", 2.5, 1);
                if (Mode == GizmoMode.Translate)
                {
                    // 矢じり
                    var tip = o + ax[a] * size * 1.02; var b0 = o + ax[a] * size * 0.84;
                    var perp = Math.Abs(ax[a].Y) < 0.9 ? new V3(0, 1, 0) : new V3(1, 0, 0);
                    var u = ax[a].Cross(perp).Norm() * (size * 0.06); var v = ax[a].Cross(u).Norm() * (size * 0.06);
                    yield return (h, C(h), Path(new[] { (b0 + u, tip), (b0 - u, tip), (b0 + v, tip), (b0 - v, tip), (b0 + u, b0 + v), (b0 + v, b0 - u), (b0 - u, b0 - v), (b0 - v, b0 + u) }), "none", 2, 1);
                }
                else
                {
                    var c = o + ax[a] * size * 0.9; var p1 = ax[(a + 1) % 3] * (size * 0.05); var p2 = ax[(a + 2) % 3] * (size * 0.05);
                    yield return (h, C(h), Path(Polyline([c + p1 + p2, c + p1 - p2, c - p1 - p2, c - p1 + p2], true)), col, 1.5, 1);
                }
            }
            if (Mode == GizmoMode.Translate)
            {
                var a1 = ax[(a + 1) % 3]; var a2 = ax[(a + 2) % 3];
                var h = new Handle.Plane(a);
                var q = new[] { o + (a1 + a2) * (size * 0.14), o + (a1 * 0.36 + a2 * 0.14) * size, o + (a1 + a2) * (size * 0.36), o + (a1 * 0.14 + a2 * 0.36) * size };
                yield return (h, C(h), Path(Polyline(q, true)), col, 1, 0.5);
            }
            if (Mode == GizmoMode.Rotate)
            {
                var h = new Handle.Ring(a);
                var n = ax[a]; var perp = Math.Abs(n.Y) < 0.9 ? new V3(0, 1, 0) : new V3(1, 0, 0);
                var u = n.Cross(perp).Norm(); var v = n.Cross(u).Norm();
                var pts = Enumerable.Range(0, 64).Select(i => o + (u * Math.Cos(i * Math.PI / 32) + v * Math.Sin(i * Math.PI / 32)) * (size * 0.9)).ToList();
                yield return (h, C(h), Path(Polyline(pts, true)), "none", 2, 1);
            }
        }
        if (Mode == GizmoMode.Scale)
        {
            var h = new Handle.Uniform();
            var s = size * 0.07;
            var pts = new[] { o + (ax[0] + ax[1]) * s, o + (ax[0] - ax[1]) * s, o + (ax[0] * -1 - ax[1]) * s, o + (ax[0] * -1 + ax[1]) * s };
            yield return (h, HoverHandle is Handle.Uniform ? Hover : "#dddddd", Path(Polyline(pts, true)), "#dddddd", 1.5, 1);
        }
    }

    private void BuildGizmo(List<Prim> prims, EntityDoc p)
    {
        var (o, size, ax) = GizmoFrame(p);
        foreach (var s in GizmoShapes(o, size, ax))
            if (s.D.Length > 0) prims.Add(new Prim(s.D, s.Color, s.Width, s.Opacity, s.Fill, "gizmo"));
        // 自動テスト用: X 軸の取っ手の画面座標
        var tip = Camera!.Project(o + ax[0] * (size * 0.8), Aspect);
        XHandle = tip is null ? "" : $"{tip.Value.U.ToString("R", CultureInfo.InvariantCulture)},{tip.Value.V.ToString("R", CultureInfo.InvariantCulture)}";
    }

    // ---- 取っ手の判定 (画面上の距離) ----
    private static double DistToSeg((double X, double Y) p, (double X, double Y) a, (double X, double Y) b)
    {
        double dx = b.X - a.X, dy = b.Y - a.Y, l2 = dx * dx + dy * dy;
        var t = l2 == 0 ? 0 : Math.Clamp(((p.X - a.X) * dx + (p.Y - a.Y) * dy) / l2, 0, 1);
        return Hyp(p.X - (a.X + t * dx), p.Y - (a.Y + t * dy));
    }

    private static bool InPoly((double X, double Y) p, List<(double X, double Y)> poly)
    {
        var inside = false;
        for (int i = 0, j = poly.Count - 1; i < poly.Count; j = i++)
            if (((poly[i].Y > p.Y) != (poly[j].Y > p.Y)) && p.X < (poly[j].X - poly[i].X) * (p.Y - poly[i].Y) / (poly[j].Y - poly[i].Y) + poly[i].X) inside = !inside;
        return inside;
    }

    private Handle? HitHandle(double u, double v)
    {
        if (Camera is null || Primary is not { } p) return null;
        var (o, size, ax) = GizmoFrame(p);
        var pt = (X: u * Width, Y: v * Height);
        Handle? best = null; var bestD = HandlePx;
        Handle? plane = null; Handle? ring = null; double ringD = HandlePx;
        if (Px(o) is not { } po) return null;
        if (Mode == GizmoMode.Scale && Hyp(pt.X - po.X, pt.Y - po.Y) < 10) return new Handle.Uniform();
        for (var a = 0; a < 3; a++)
        {
            if (Mode is GizmoMode.Translate or GizmoMode.Scale)
            {
                var end = o + ax[a] * size;
                if (Seg(o, end) is { } s)
                {
                    var d = DistToSeg(pt, s.Item1, s.Item2);
                    if (d < bestD) { bestD = d; best = Mode == GizmoMode.Translate ? new Handle.Axis(a) : new Handle.ScaleAxis(a); }
                }
            }
            if (Mode == GizmoMode.Translate)
            {
                var a1 = ax[(a + 1) % 3]; var a2 = ax[(a + 2) % 3];
                var q = new[] { o + (a1 + a2) * (size * 0.14), o + (a1 * 0.36 + a2 * 0.14) * size, o + (a1 + a2) * (size * 0.36), o + (a1 * 0.14 + a2 * 0.36) * size }
                    .Select(Px).ToList();
                if (q.All(x => x is not null) && InPoly(pt, q.Select(x => x!.Value).ToList())) plane ??= new Handle.Plane(a);
            }
            if (Mode == GizmoMode.Rotate)
            {
                var n = ax[a]; var perp = Math.Abs(n.Y) < 0.9 ? new V3(0, 1, 0) : new V3(1, 0, 0);
                var uu = n.Cross(perp).Norm(); var vv = n.Cross(uu).Norm();
                var pts = Enumerable.Range(0, 64).Select(i => o + (uu * Math.Cos(i * Math.PI / 32) + vv * Math.Sin(i * Math.PI / 32)) * (size * 0.9)).ToList();
                foreach (var (x, y) in Polyline(pts, true))
                    if (Seg(x, y) is { } s) { var d = DistToSeg(pt, s.Item1, s.Item2); if (d < ringD) { ringD = d; ring = new Handle.Ring(a); } }
            }
        }
        return best ?? plane ?? ring;
    }

    private int? HitLight(double u, double v)
    {
        if (Camera is null || Scene is null) return null;
        int? best = null; var bestD = LightPickPx;
        foreach (var e in Scene.Entities)
        {
            if (!e.Components.ContainsKey("Light") || !e.Visible) continue;
            if (Px(WorldOf(e).Position) is not { } pp) continue;
            var d = Hyp(pp.X - u * Width, pp.Y - v * Height);
            if (d < bestD) { bestD = d; best = (int)e.Id; }
        }
        return best;
    }

    // ---- 操作 (JS から受け取る。u, v は 0〜1) ----
    /// <summary>状態が変わって再描画が必要なら true。</summary>
    public async Task<bool> OnPointerAsync(string type, double u, double v, int button, int buttons, bool ctrl, bool shift, bool alt)
    {
        var cam = Camera;
        if (cam is null) return false;
        var aspect = Aspect;
        void Sim(string phase) => _c.Drag(new SimDrag(phase, cam.Position.ToArray(), cam.Rotation.ToArray(), cam.FovYDeg, aspect, u, v));
        switch (type)
        {
            case "down":
            {
                if (button != 0) return false;
                // 実行中の Shift + 左ドラッグ: 物体を引っ張る (選択・ギズモより先)
                if (shift && _c.Status?.Status == SimStatusKind.Running) { _simDrag = true; Sim("begin"); return false; }
                var hit = HitHandle(u, v);
                if (hit is not null && Primary is { } p && Scene is not null)
                {
                    var world = GizmoMath.WorldXform(Scene, p);
                    var kind = p.Components.TryGetValue("Shape", out var sh) && sh.ValueKind == System.Text.Json.JsonValueKind.Object && sh.TryGetProperty("kind", out var k) ? k.GetString() : "";
                    var start = GizmoMath.BeginDrag(hit, world, Space, cam.Position, cam.RayDirection(u, v, aspect), GizmoSize(world.Position), kind is "box" or "mesh", (u, v));
                    if (start is not null) { _drag = new Drag(start, p.Id, world); return true; }
                }
                _down = (u * Width, v * Height, ctrl || shift);
                return false;
            }
            case "move":
            {
                if (_simDrag) { Sim("move"); return false; }
                if (_drag is { } d)
                {
                    _drag = d with { Preview = GizmoMath.DragTo(d.Start, cam.Position, cam.RayDirection(u, v, aspect), ctrl, null, (u, v)) };
                    return true;
                }
                if (buttons == 0)
                {
                    var h = HitHandle(u, v);
                    if (!Equals(h, HoverHandle)) { HoverHandle = h; return true; }
                }
                return false;
            }
            case "up":
            {
                if (_simDrag) { _simDrag = false; Sim("end"); return false; }
                if (_drag is { } d)
                {
                    _drag = null;
                    if (Scene?.Entities.FirstOrDefault(x => x.Id == d.Id) is { } p && !SameXform(d.Preview, d.Start.World))
                    {
                        var local = Xform.Relative(GizmoMath.ParentWorld(Scene, p), d.Preview);
                        var label = Mode switch { GizmoMode.Translate => "移動", GizmoMode.Rotate => "回転", _ => "拡大" };
                        _hold = (d.Id, d.Preview, _c.Version);
                        await _c.EditAsync([new SceneEditOp("setTransform", d.Id, Position: local.Position.ToArray(), Rotation: local.Rotation.ToArray(), Scale: local.Scale.ToArray())], $"{label}: {p.Name}");
                    }
                    return true;
                }
                if (_down is { } dn && button == 0)
                {
                    var moved = Hyp(u * Width - dn.X, v * Height - dn.Y);
                    if (moved <= ClickSlop)
                    {
                        if (HitLight(u, v) is { } light) _c.ApplyPick(light, dn.Additive);
                        else _c.Pick(new ScenePick(cam.Position.ToArray(), cam.Rotation.ToArray(), cam.FovYDeg, aspect, u, v, dn.Additive));
                    }
                }
                _down = null;
                return false;
            }
        }
        return false;
    }

    private static bool SameXform(Xform a, Xform b) => a == b;

    /// <summary>選択が外れたらドラッグをやめる。</summary>
    public void OnSceneChanged() { if (_drag is { } d && !_c.Selection.Contains(d.Id)) _drag = null; }
}
