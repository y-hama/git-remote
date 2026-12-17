using ILGPU;
using ILGPU.Runtime;

namespace Env3D.Rendering;

/// <summary>
/// 集光模様のフォトンマップを作る (設計 04 §7、ホスト側)。Prepare で放つ先 (光源 × ガラス・滑らかな面) を決め、Map で k 枚目を作る。
/// 半径は 1 枚目が対象の距離での 4 画素ぶんで、k 枚目は (k+1)^(-1/6) 倍に縮める (Knaus と Zwicker 2011、α = 2/3)。
/// 作ったマップの GPU のバッファは ReleaseMaps / Prepare / Dispose まで持つ。
/// </summary>
public sealed class RtCaustics : IDisposable
{
    private readonly Accelerator _accel;
    private readonly Action<AcceleratorStream, Index1D, ArrayView<float>, RtPhotonSettings, ArrayView<RtPhotonTarget>, RtSceneData, RtEnvData> _kernel;
    private readonly List<IDisposable> _maps = [];
    private MemoryBuffer1D<RtPhotonTarget, Stride1D.Dense>? _targets;
    private MemoryBuffer1D<float, Stride1D.Dense>? _out;
    private int _targetCount;
    private float _r1, _sceneR;

    public RtCaustics(Accelerator accel)
    {
        _accel = accel;
        _kernel = accel.LoadAutoGroupedKernel<Index1D, ArrayView<float>, RtPhotonSettings, ArrayView<RtPhotonTarget>, RtSceneData, RtEnvData>(RtDev.PhotonKernel<FlatPropagator>);
    }

    /// <summary>放つ先があるか (ガラス・滑らかな面と光源がある)。</summary>
    public bool Active => _targetCount > 0;

    /// <summary>1 枚目の半径。</summary>
    public float FirstRadius => _r1;

    /// <summary>放つ先と半径を決める。tanHalf はカメラの縦の画角の半分の tan、height は画面の高さ (画素)。</summary>
    public void Prepare(RtSceneHost host, GpuLight[] lights, int lightCount, float tanHalf, int height)
    {
        ReleaseMaps();
        _targets?.Dispose(); _targets = null;
        _targetCount = 0;
        var targets = new List<RtPhotonTarget>();
        float sceneR = 1f;
        foreach (var b in host.Boxes)
            sceneR = MathF.Max(sceneR, MathF.Max(MathF.Max(MathF.Abs(b.MinX), MathF.Abs(b.MaxX)), MathF.Max(MathF.Max(MathF.Abs(b.MinY), MathF.Abs(b.MaxY)), MathF.Max(MathF.Abs(b.MinZ), MathF.Abs(b.MaxZ)))));
        for (int bi = 0; bi < host.Boxes.Length; bi++)
        {
            var b = host.Boxes[bi];
            var pr = host.Prims[host.BoxItems[bi]];
            float metal = RtDev.Clamp01(pr.Metallic), trans = RtDev.Clamp01(pr.Transmission) * (1f - metal);
            if (!(trans > 0 || pr.Roughness < RtDev.GlossyRough)) continue;
            float cx = 0.5f * (b.MinX + b.MaxX), cy = 0.5f * (b.MinY + b.MaxY), cz = 0.5f * (b.MinZ + b.MaxZ);
            float ex = b.MaxX - b.MinX, ey = b.MaxY - b.MinY, ez = b.MaxZ - b.MinZ;
            float rad = 0.5f * MathF.Sqrt(ex * ex + ey * ey + ez * ez);
            if (!(rad > 0) || float.IsInfinity(rad)) continue;
            for (int li = 0; li < lightCount; li++)
            {
                var l = lights[li];
                float power = (l.R + l.G + l.B) / 3f;
                if (!(power > 0)) power = l.S.Scale;
                float wgt;
                if (l.Kind == 0) wgt = power * MathF.PI * rad * rad;
                else
                {
                    float dx = cx - l.Px, dy = cy - l.Py, dz = cz - l.Pz, d = MathF.Sqrt(dx * dx + dy * dy + dz * dz);
                    if (d <= rad * 1.0001f) continue;
                    wgt = power * 2f * MathF.PI * (1f - MathF.Sqrt(1f - rad * rad / (d * d)));
                }
                if (wgt > 0) targets.Add(new RtPhotonTarget { Light = li, Cx = cx, Cy = cy, Cz = cz, R = rad, Prob = wgt });
            }
        }
        if (targets.Count == 0) return;
        float total = 0f, acc = 0f, meanDist = 0f;
        foreach (var t in targets) total += t.Prob;
        var ta = targets.ToArray();
        for (int i = 0; i < ta.Length; i++)
        {
            ta[i].Prob /= total;
            acc += ta[i].Prob;
            ta[i].Cdf = acc;
            meanDist += ta[i].Prob * MathF.Sqrt(ta[i].Cx * ta[i].Cx + ta[i].Cy * ta[i].Cy + ta[i].Cz * ta[i].Cz);
        }
        ta[^1].Cdf = 1f;
        _r1 = MathF.Max(1e-5f, 4f * 2f * tanHalf * meanDist / MathF.Max(1, height));
        _sceneR = sceneR;
        _targets = _accel.Allocate1D(ta);
        _targetCount = ta.Length;
    }

    /// <summary>k 枚目のマップを count 個のフォトンで作り、それを使うシーンを返す。Active でなければ scene のまま。</summary>
    public RtSceneData Map(RtSceneData scene, RtEnvData env, int k, int count)
    {
        if (!Active || count <= 0) return scene;
        long len = (long)count * RtDev.PhotonSlots * RtDev.PhotonStride;
        if (_out is null || _out.Length != len) { _out?.Dispose(); _out = _accel.Allocate1D<float>(len); }
        float r = _r1 * MathF.Pow(k + 1, -1f / 6f);
        var ps = new RtPhotonSettings { Count = count, TargetCount = _targetCount, Map = k, SceneRadius = 4f * _sceneR };
        _kernel(_accel.DefaultStream, count, _out.View, ps, _targets!.View, scene, env);
        _accel.DefaultStream.Synchronize();
        var (photons, cells, mask) = Grid(_out.GetAsArray1D(), r);
        var pb = _accel.Allocate1D(photons);
        var cb = _accel.Allocate1D(cells);
        _maps.Add(pb); _maps.Add(cb);
        var sk = scene;
        sk.Photons = pb.View;
        sk.PhotonCells = cb.View;
        sk.PhotonHashMask = mask;
        sk.PhotonRadius = r;
        sk.CausticMode = 1;
        return sk;
    }

    /// <summary>空きを除いたフォトンを格子の番号順に並べ、番号ごとの範囲 (長さ mask + 2) を作る。</summary>
    public static (float[] Photons, int[] Cells, int Mask) Grid(float[] raw, float r)
    {
        int stride = RtDev.PhotonStride;
        var idx = new List<int>();
        for (int i = 0; i * stride < raw.Length; i++)
            if (raw[i * stride + 6] > 0 && float.IsFinite(raw[i * stride + 6])) idx.Add(i);
        int size = 16;
        while (size < 2 * idx.Count) size *= 2;
        int mask = size - 1;
        var hash = new int[idx.Count];
        var cells = new int[size + 1];
        for (int j = 0; j < idx.Count; j++)
        {
            int o = idx[j] * stride;
            hash[j] = RtDev.PhotonHash((int)MathF.Floor(raw[o] / r), (int)MathF.Floor(raw[o + 1] / r), (int)MathF.Floor(raw[o + 2] / r), mask);
            cells[hash[j] + 1]++;
        }
        for (int h = 0; h < size; h++) cells[h + 1] += cells[h];
        var fill = (int[])cells.Clone();
        var photons = new float[Math.Max(1, idx.Count) * stride];
        for (int j = 0; j < idx.Count; j++)
            Array.Copy(raw, idx[j] * stride, photons, fill[hash[j]]++ * stride, stride);
        return (photons, cells, mask);
    }

    /// <summary>作ったマップのバッファを捨てる (前のマップを使う描画が終わってから)。</summary>
    public void ReleaseMaps()
    {
        foreach (var b in _maps) b.Dispose();
        _maps.Clear();
    }

    public void Dispose()
    {
        ReleaseMaps();
        _targets?.Dispose();
        _out?.Dispose();
    }
}
