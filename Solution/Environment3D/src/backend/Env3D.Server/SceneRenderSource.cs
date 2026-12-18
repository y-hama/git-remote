using Env3D.Core.Scene;
using Env3D.Geometry.Mesh;
using Env3D.Rendering;
using Env3D.Simulation.Control;

namespace Env3D.Server;

/// <summary>
/// シミュレーションの公開状態から描画用の状態を作る。形状はシーンが組み立てられた (Compiled) ときだけ作り直し、版を上げる。
/// S04 以降、物理モジュールが動かす物体の位置はモジュールの描画寄与で上書きする。
/// </summary>
public sealed class SceneRenderSource : IDisposable
{
    private readonly SimulationHost _host;
    private readonly Action<string>? _onError;
    private volatile Snapshot _current = new([], 0, RenderEnvironment.Default);
    private long _version;

    private sealed record Snapshot(IReadOnlyList<RenderPrimitive> Primitives, long Version, RenderEnvironment Environment);

    private readonly Func<string?>? _sceneDirectory;

    /// <param name="sceneDirectory">メッシュの相対パスの基準 (開いているシーンのフォルダ)。</param>
    public SceneRenderSource(SimulationHost host, Action<string>? onError = null, Func<string?>? sceneDirectory = null)
    {
        _host = host;
        _onError = onError;
        _sceneDirectory = sceneDirectory;
        host.Compiled += OnCompiled;
        host.Published += OnPublished;
        if (host.CurrentScene is { } s)
        {
            Rebuild(s);
            host.WithLock(h => { if (h.State is not null) OnPublished(h); return 0; });
        }
    }

    private sealed record Poses(long Step, Dictionary<Core.Ids.EntityId, (Core.Mathematics.Vec3d P, Core.Mathematics.Quatd Q)> Map,
        Dictionary<Core.Ids.EntityId, Geometry.Mesh.MeshAsset> Surfaces, QuantityValues? Values = null,
        List<(Core.Ids.EntityId Id, Core.Mathematics.Vec3d[] X, double R)>? Particles = null,
        Dictionary<Core.Ids.EntityId, double>? Temperatures = null);

    /// <summary>この温度 (K) 以上の物体は黒体放射の色で光らせる (S08-T04。可視光で見えるのは約 800 K から: 自然にそうなる)。</summary>
    public const double GlowMinTemperature = 500;
    /// <summary>エンティティの放射率 (光る明るさ ε σ T⁴ / π に使う)。</summary>
    private volatile Dictionary<Core.Ids.EntityId, double> _emissivity = [];

    /// <summary>粒子群のエンティティの見た目 (表示中のものだけ)。粒子は小さな球として描く。</summary>
    private volatile Dictionary<Core.Ids.EntityId, (MaterialComponent? Material, Core.Mathematics.Vec3d Color, EmissionComponent? Emission)> _clouds = [];

    /// <summary>色分けする物理量の値 (物体ごと・表面の頂点ごと)。</summary>
    private sealed record QuantityValues(string Key, Dictionary<Core.Ids.EntityId, double> PerBody, Dictionary<Core.Ids.EntityId, double[]> PerVertex)
    {
        /// <summary>粒子群の粒子ごとの値 (粒子の順)。</summary>
        public Dictionary<Core.Ids.EntityId, double[]> PerParticle { get; } = [];
    }

    /// <summary>色分け表示の凡例 (0 〜 Max を青 → 赤)。</summary>
    public sealed record QuantityLegend(string Key, string DisplayName, string Unit, double Max);

    private volatile string? _quantity;
    private volatile IReadOnlyList<Simulation.Modules.QuantityInfo> _available = [];
    private double _legendMax;
    private volatile QuantityLegend? _legend;

    /// <summary>色分けする物理量のキー (null なら通常の表示)。</summary>
    public string? Quantity
    {
        get => _quantity;
        set
        {
            _quantity = value; _legendMax = 0; _legend = null; _moved = null;
            _host.WithLock(h => { OnPublished(h); return 0; });   // 停止中でも今の状態の値で描き直せるように読み直す
        }
    }

    /// <summary>色分けの上限を固定する (null なら自動: 見えている値の最大を、ゆっくり下げながら追う)。</summary>
    public double? FixedMax { get; set; }

    /// <summary>色分けできる物理量 (今のシーンのモジュールが出すもの)。</summary>
    public IReadOnlyList<Simulation.Modules.QuantityInfo> Available => _available;

    /// <summary>直近の描画の凡例 (色分けしていなければ null)。</summary>
    public QuantityLegend? Legend => _legend;

    /// <summary>色分けの段階の数 (変形体の表面は段階ごとのメッシュに分けて描く)。</summary>
    public const int Bins = 16;
    private volatile Poses? _poses;
    private volatile Snapshot? _moved;

    /// <summary>物理モジュールが動かす物体の姿勢を写し取る (ホストのロック内で呼ばれる)。</summary>
    /// <summary>粒子の速さの分布 (S08-T06。粒子が少ないときは null)。</summary>
    public Simulation.Grids.SpeedHistogram? SpeedDistribution { get; private set; }
    private long _speedAt = long.MinValue;
    /// <summary>速さの分布を作り直す間隔 (ms)。</summary>
    public const int SpeedDistributionIntervalMs = 400;

    private void UpdateSpeedDistribution(Simulation.Modules.SimulationState st)
    {
        long now = Environment.TickCount64;
        if (now - _speedAt < SpeedDistributionIntervalMs) return;
        _speedAt = now;
        var speeds = new List<double>();
        foreach (var m in st.Modules.Values)
            if (m is Simulation.Modules.IParticleQuantityState pq) pq.ReadParticleQuantity("speed", (_, v) => speeds.AddRange(v));
        SpeedDistribution = Simulation.Grids.SpeedHistogram.Compute(speeds);
    }

    private void OnPublished(SimulationHost h)
    {
        if (h.State is not { } st) return;
        UpdateSpeedDistribution(st);
        Dictionary<Core.Ids.EntityId, (Core.Mathematics.Vec3d, Core.Mathematics.Quatd)>? map = null;
        Dictionary<Core.Ids.EntityId, Geometry.Mesh.MeshAsset>? surf = null;
        List<(Core.Ids.EntityId, Core.Mathematics.Vec3d[], double)>? particles = null;
        QuantityValues? values = null;
        Dictionary<Core.Ids.EntityId, double>? temps = null;
        var available = new List<Simulation.Modules.QuantityInfo>();
        string? key = _quantity;
        foreach (var m in st.Modules.Values)
        {
            if (m is Simulation.Modules.IQuantityState qs)
            {
                foreach (var q in qs.Quantities) if (!available.Any(a => a.Key == q.Key)) available.Add(q);   // 同じ量は 1 つに (例: 物体と粒子の速さ)
                if (key is not null && qs.Quantities.Any(q => q.Key == key))
                {
                    values ??= new QuantityValues(key, [], []);
                    qs.ReadQuantity(key, (id, v) => values.PerBody[id] = v, (id, v) => values.PerVertex[id] = v);
                    if (m is Simulation.Modules.IParticleQuantityState pq) pq.ReadParticleQuantity(key, (id, v) => values.PerParticle[id] = v);
                }
                // 温度 (高温の物体を光らせる)。変形体は頂点の平均
                if (qs.Quantities.Any(q => q.Key == "temperature"))
                {
                    temps ??= [];
                    qs.ReadQuantity("temperature", (id, v) => temps[id] = v, (id, v) => { if (v.Length > 0) temps[id] = v.Average(); });
                }
            }
            if (m is Simulation.Modules.IPoseState ps)
            {
                map ??= [];
                ps.ReadPoses((id, p, q) => map[id] = (p, q));
            }
            if (m is Simulation.Modules.ISurfaceState ss)
            {
                surf ??= [];
                ss.ReadSurfaces((id, v, tri) => surf[id] = new Geometry.Mesh.MeshAsset(v, tri));
            }
            if (m is Simulation.Modules.IParticleState pst)
            {
                particles ??= [];
                pst.ReadParticles((id, x, r) => particles.Add((id, x, r)));
            }
        }
        if (!available.Select(q => q.Key).SequenceEqual(_available.Select(q => q.Key))) _available = available;
        _poses = map is null && surf is null && particles is null ? null : new Poses(st.Step.Value, map ?? [], surf ?? [], values, particles, temps);
    }

    private void OnCompiled(SimulationHost h)
    {
        if (h.CurrentScene is { } s) Rebuild(s, _sceneDirectory?.Invoke());
        OnPublished(h);   // 読み込み直後 (まだ進めていない) でも色分けできる量と値を持つ
    }

    /// <summary>シーンから形状を作り直す (編集の反映にも使う)。</summary>
    public void Rebuild(SceneDocument scene, string? sceneDirectory = null)
    {
        var dir = sceneDirectory ?? Environment.CurrentDirectory;
        var lib = new MeshLibrary(dir);
        var prims = ScenePrimitives.Build(scene, lib, (id, msg) => _onError?.Invoke($"エンティティ {id} の形状を描けません: {msg}"));
        var clouds = new Dictionary<Core.Ids.EntityId, (MaterialComponent?, Core.Mathematics.Vec3d, EmissionComponent?)>();
        foreach (var e in scene.Entities)
        {
            if (!(e.Components.ContainsKey("ParticleCloud") || e.Components.ContainsKey("ParticleSet") || e.Components.ContainsKey("FluidVolume")) || !SceneGraph.IsVisible(scene, e)) continue;
            var mat = e.GetComponent<MaterialComponent>(CommonComponents.Material);
            clouds[e.Id] = (mat, mat?.BaseColor ?? ScenePrimitives.DefaultColor, e.GetComponent<EmissionComponent>(CommonComponents.Emission));
        }
        _clouds = clouds;
        var eps = new Dictionary<Core.Ids.EntityId, double>();
        foreach (var e in scene.Entities)
            if (e.GetComponent<PhysicalMaterialComponent>(CommonComponents.PhysicalMaterial) is { } pm) eps[e.Id] = pm.Emissivity;
        _emissivity = eps;
        _sigma = scene.Settings.Constants.SigmaSB;
        _current = new Snapshot(prims, Interlocked.Increment(ref _version), RenderEnvironment.Build(scene, dir));
    }

    public RenderView View()
    {
        var c = _current;
        var poses = _poses;
        if (poses is null || (poses.Map.Count == 0 && poses.Surfaces.Count == 0 && (poses.Particles?.Count ?? 0) == 0)) return new RenderView(_host.Step.Value, _host.Time, c.Primitives, c.Version, c.Environment);
        // 動いた物体の姿勢で上書きした一覧 (同じ姿勢なら作り直さない)
        var moved = _moved;
        if (moved is null || moved.Environment != c.Environment || _movedFrom != (c.Version, poses))
        {
            var list = new List<RenderPrimitive>(c.Primitives.Count);
            var qv = poses.Values;
            double max = qv is null ? 0 : UpdateLegend(qv);
            foreach (var pr in c.Primitives)
            {
                var p = pr;
                if (poses.Map.TryGetValue(pr.Entity, out var pose))
                    p = pr with { World = new Core.Mathematics.Transform(pose.P, pose.Q, pr.World.Scale) };
                if (poses.Surfaces.TryGetValue(pr.Entity, out var mesh))   // 変形体: 変形した表面のメッシュ (世界座標)。流体の表面 (S09-T06) も
                {
                    if (mesh.TriangleCount == 0) continue;   // 表面を持たない流体 (粒子で描く液体・気体): 置いたときの形状を描かない
                    p = pr with { Kind = PrimitiveKind.Mesh, Mesh = mesh, World = Core.Mathematics.Transform.Identity };
                    if (qv is not null && qv.PerVertex.TryGetValue(pr.Entity, out var vv) && vv.Length == mesh.Vertices.Length)
                    {
                        AddBinned(list, p, mesh, vv, max);
                        continue;
                    }
                }
                if (qv is not null && qv.PerBody.TryGetValue(pr.Entity, out var bv)) p = Colored(p, Colormap(bv / max));
                else if (poses.Temperatures is { } tt && tt.TryGetValue(pr.Entity, out double temp)) p = Glow(p, temp, _emissivity.GetValueOrDefault(pr.Entity, 0.9));
                list.Add(p);
            }
            // 粒子群: 質点ごとに小さな球
            var clouds = _clouds;
            if (poses.Particles is { } parts)
                foreach (var (id, xs, r) in parts)
                {
                    if (!clouds.TryGetValue(id, out var look)) continue;
                    double[]? pv = qv is not null && qv.PerParticle.TryGetValue(id, out var a) && a.Length == xs.Length ? a : null;
                    for (int k = 0; k < xs.Length; k++)
                    {
                        var prim = new RenderPrimitive(id, PrimitiveKind.Sphere, new Core.Mathematics.Transform(xs[k], Core.Mathematics.Quatd.Identity, new Core.Mathematics.Vec3d(1, 1, 1)),
                            r, 0, Core.Mathematics.Vec3d.Zero, look.Color, null, look.Material, null, look.Emission);
                        list.Add(pv is null ? prim : Colored(prim, Colormap(pv[k] / max)));
                    }
                }
            moved = new Snapshot(list, Interlocked.Increment(ref _version), c.Environment);
            _moved = moved;
            _movedFrom = (c.Version, poses);
        }
        return new RenderView(_host.Step.Value, _host.Time, moved.Primitives, moved.Version, moved.Environment);
    }

    private (long, Poses?) _movedFrom;

    /// <summary>凡例の上限を決める。自動なら見えている値の最大を追い、下がるときはゆっくり (ちらつきを抑える)。</summary>
    private double UpdateLegend(QuantityValues qv)
    {
        double frameMax = 0;
        foreach (var v in qv.PerBody.Values) if (double.IsFinite(v)) frameMax = Math.Max(frameMax, v);
        foreach (var a in qv.PerVertex.Values) foreach (var v in a) if (double.IsFinite(v)) frameMax = Math.Max(frameMax, v);
        foreach (var a in qv.PerParticle.Values) foreach (var v in a) if (double.IsFinite(v)) frameMax = Math.Max(frameMax, v);
        double max = FixedMax is > 0 and var f ? f : Math.Max(frameMax, _legendMax * 0.97);
        if (!(max > 0)) max = 1e-30;
        _legendMax = max;
        var info = _available.FirstOrDefault(q => q.Key == qv.Key);
        _legend = new QuantityLegend(qv.Key, info?.DisplayName ?? qv.Key, info?.Unit ?? "", max);
        return max;
    }

    /// <summary>表面を値の段階ごとの三角形に分け、段階ごとの色のメッシュにする (描画器に頂点色がいらない)。</summary>
    private static void AddBinned(List<RenderPrimitive> list, RenderPrimitive p, Geometry.Mesh.MeshAsset mesh, double[] values, double max)
    {
        var bins = new List<int>[Bins];
        var idx = mesh.Indices;
        for (int k = 0; k + 2 < idx.Length; k += 3)
        {
            double v = (values[idx[k]] + values[idx[k + 1]] + values[idx[k + 2]]) / 3;
            int b = Math.Clamp((int)(v / max * Bins), 0, Bins - 1);
            (bins[b] ??= []).AddRange([idx[k], idx[k + 1], idx[k + 2]]);
        }
        for (int b = 0; b < Bins; b++)
            if (bins[b] is { } tris)
                list.Add(Colored(p with { Mesh = new Geometry.Mesh.MeshAsset(mesh.Vertices, [.. tris]) }, Colormap((b + 0.5) / Bins)));
    }

    /// <summary>
    /// 高温の物体を黒体放射で光らせる (08 §5)。放射輝度 ε σ T⁴ / π (W/(m²·sr)) を黒体のスペクトルで発光に足す
    /// (物体がもともと光っていればそちらを残す)。可視光の量は温度で自然に決まる。
    /// </summary>
    private double _sigma = Core.Units.Constants.SigmaSB;

    private RenderPrimitive Glow(RenderPrimitive p, double t, double emissivity)
    {
        if (!(t >= GlowMinTemperature) || !(emissivity > 0) || p.Emission is { Radiance: > 0 }) return p;
        return p with
        {
            Emission = new EmissionComponent
            {
                Spectrum = "blackbody", TemperatureK = t, Radiance = emissivity * _sigma * Math.Pow(t, 4) / Math.PI,
                Side = p.Material?.Sides == "both" ? "both" : "front",
            },
        };
    }

    private static RenderPrimitive Colored(RenderPrimitive p, Core.Mathematics.Vec3d c) => p with
    {
        Color = c, Emission = null,
        Material = new MaterialComponent { BaseColor = c, Metallic = 0, Roughness = 0.6, Transmission = 0, Sides = p.Material?.Sides ?? "auto" },
    };

    /// <summary>0 〜 1 を青 → 水色 → 緑 → 黄 → 赤にする。</summary>
    public static Core.Mathematics.Vec3d Colormap(double x)
    {
        if (!double.IsFinite(x)) x = 1;
        x = Math.Clamp(x, 0, 1) * 4;
        ReadOnlySpan<double> r = [0.10, 0.10, 0.15, 0.95, 0.90], g = [0.20, 0.75, 0.80, 0.85, 0.15], b = [0.90, 0.90, 0.25, 0.15, 0.10];
        int i = Math.Min((int)x, 3);
        double f = x - i;
        return new(r[i] + (r[i + 1] - r[i]) * f, g[i] + (g[i + 1] - g[i]) * f, b[i] + (b[i + 1] - b[i]) * f);
    }

    public void Dispose()
    {
        _host.Compiled -= OnCompiled;
        _host.Published -= OnPublished;
    }
}
