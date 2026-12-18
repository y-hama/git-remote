using System.Buffers.Binary;
using System.Text;
using System.Text.Json;
using System.Text.Json.Serialization;
using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Simulation.Control;
using Env3D.Simulation.Modules;

namespace Env3D.Simulation.Persistence;

/// <summary>
/// スナップショット (*.e3snap)。設計 01 §8.2。
/// 形式: "E3SNAP\0\0" (8) + ヘッダ長 (int32) + ヘッダ JSON (UTF-8) + 区画の並び。
/// 区画 = 名前長 (int32) + 名前 (UTF-8) + 長さ (int64) + 中身。数値はすべて little-endian、double は IEEE そのまま。
/// </summary>
public static class Snapshot
{
    public const int FormatVersion = 1;
    private static readonly byte[] Magic = "E3SNAP\0\0"u8.ToArray();
    private const string HostSection = "@host";

    public sealed record Header(int FormatVersion, long Step, double Time, string SceneJson, Run? Run, string Compression, List<string> Modules);

    private static readonly JsonSerializerOptions Json = new(JsonSerializerDefaults.Web) { DefaultIgnoreCondition = JsonIgnoreCondition.Never };

    public static void Save(SimulationHost host, Stream output, RunLog? log = null)
    {
        host.WithLock(h =>
        {
            if (h.State is null || h.CurrentScene is null) throw new InvalidOperationException("保存する状態がありません");
            if (h.Status == SimStatus.Running) throw new InvalidOperationException("実行中は保存できません (一時停止してください)");
            var st = h.State;
            var header = new Header(FormatVersion, st.Step.Value, st.Time, SceneSerializer.Serialize(h.CurrentScene),
                log?.Snapshot(), "none", st.Modules.Keys.Select(k => k.Value).ToList());
            var headerBytes = JsonSerializer.SerializeToUtf8Bytes(header, Json);
            output.Write(Magic);
            WriteInt32(output, headerBytes.Length);
            output.Write(headerBytes);

            // ホスト全体の状態 (受け渡し型の力の今ステップの面)
            var hw = new SectionWriter();
            var acc = h.Accumulated.ExportCurrent().ToList();
            hw.Write("acc.ids", acc.Select(a => a.Id.Value).ToArray());
            hw.Write("acc.forces", acc.SelectMany(a => new[] { a.Force.X, a.Force.Y, a.Force.Z }).ToArray());
            var im = h.Accumulated.ExportCurrentImpulse().ToList();
            hw.Write("acc.impulse.ids", im.Select(a => a.Id.Value).ToArray());
            hw.Write("acc.impulses", im.SelectMany(a => new[] { a.J.X, a.J.Y, a.J.Z, a.L.X, a.L.Y, a.L.Z }).ToArray());
            var hq = h.Accumulated.ExportCurrentHeat().ToList();
            hw.Write("acc.heat.ids", hq.Select(a => a.Id.Value).ToArray());
            hw.Write("acc.heats", hq.Select(a => a.Heat).ToArray());
            var nd = h.Accumulated.ExportCurrentNodes().ToList();
            hw.Write("acc.node.ids", nd.Select(a => a.Id.Value).ToArray());
            hw.Write("acc.node.counts", nd.Select(a => (long)a.Values.Length).ToArray());
            hw.Write("acc.nodes", nd.SelectMany(a => a.Values).ToArray());
            WriteSection(output, HostSection, hw.ToArray());

            foreach (var (id, s) in st.Modules)
            {
                var w = new SectionWriter();
                s.WriteSnapshot(w);
                WriteSection(output, id.Value, w.ToArray());
            }
            return 0;
        });
    }

    public static void Save(SimulationHost host, string path, RunLog? log = null)
    {
        using var f = File.Create(path);
        Save(host, f, log);
    }

    /// <summary>復元。Paused 状態になる。RunLog を渡すと保存時の Run を続きとして引き継ぐ。</summary>
    public static Header Load(SimulationHost host, Stream input, RunLog? log = null)
    {
        Span<byte> magic = stackalloc byte[8];
        input.ReadExactly(magic);
        if (!magic.SequenceEqual(Magic)) throw new InvalidDataException("スナップショットのファイルではありません");
        var headerBytes = new byte[ReadInt32(input)];
        input.ReadExactly(headerBytes);
        var header = JsonSerializer.Deserialize<Header>(headerBytes, Json) ?? throw new InvalidDataException("ヘッダを読めません");
        if (header.FormatVersion > FormatVersion) throw new InvalidDataException($"新しい形式 ({header.FormatVersion}) のスナップショットは読めません");
        if (header.Compression != "none") throw new InvalidDataException($"未対応の圧縮 {header.Compression}");

        var sections = new Dictionary<string, byte[]>();
        while (true)
        {
            var lenBuf = new byte[4];
            int n = input.ReadAtLeast(lenBuf, 4, throwOnEndOfStream: false);
            if (n == 0) break;
            if (n < 4) throw new InvalidDataException("区画が途中で切れています");
            var name = new byte[BinaryPrimitives.ReadInt32LittleEndian(lenBuf)];
            input.ReadExactly(name);
            var lb = new byte[8];
            input.ReadExactly(lb);
            var body = new byte[checked((int)BinaryPrimitives.ReadInt64LittleEndian(lb))];
            input.ReadExactly(body);
            sections[Encoding.UTF8.GetString(name)] = body;
        }

        var scene = SceneSerializer.Deserialize(header.SceneJson);
        host.Restore(scene, (state, h) =>
        {
            foreach (var (id, s) in state.Modules)
            {
                if (!sections.TryGetValue(id.Value, out var body))
                    throw new InvalidDataException($"モジュール {id} の区画がありません");
                s.ReadSnapshot(new SectionReader(body));
            }
            state.Step = new StepIndex(header.Step);
            state.Time = header.Time;
            if (sections.TryGetValue(HostSection, out var hb))
            {
                var r = new SectionReader(hb);
                var ids = r.ReadLongs("acc.ids");
                var f = r.ReadDoubles("acc.forces");
                var tids = r.Has("acc.impulse.ids") ? r.ReadLongs("acc.impulse.ids") : [];
                var tq = tids.Length > 0 ? r.ReadDoubles("acc.impulses") : [];
                var hids = r.Has("acc.heat.ids") ? r.ReadLongs("acc.heat.ids") : [];
                var hq = hids.Length > 0 ? r.ReadDoubles("acc.heats") : [];
                var nids = r.Has("acc.node.ids") ? r.ReadLongs("acc.node.ids") : [];
                var ncnt = nids.Length > 0 ? r.ReadLongs("acc.node.counts") : [];
                var nv = nids.Length > 0 ? r.ReadDoubles("acc.nodes") : [];
                var nodes = new List<(EntityId, double[])>();
                for (int i = 0, o = 0; i < nids.Length; o += (int)ncnt[i], i++) nodes.Add((new EntityId(nids[i]), nv[o..(o + (int)ncnt[i])]));
                h.Accumulated.ImportCurrent(ids.Select((x, i) => (new EntityId(x), new Vec3d(f[3 * i], f[3 * i + 1], f[3 * i + 2]))),
                    tids.Select((x, i) => (new EntityId(x), new Vec3d(tq[6 * i], tq[6 * i + 1], tq[6 * i + 2]), new Vec3d(tq[6 * i + 3], tq[6 * i + 4], tq[6 * i + 5]))),
                    hids.Select((x, i) => (new EntityId(x), hq[i])), nodes);
            }
        });
        if (log is not null && header.Run is not null) log.Resume(header.Run);
        return header;
    }

    public static Header Load(SimulationHost host, string path, RunLog? log = null)
    {
        using var f = File.OpenRead(path);
        return Load(host, f, log);
    }

    private static void WriteSection(Stream o, string name, byte[] body)
    {
        var nb = Encoding.UTF8.GetBytes(name);
        WriteInt32(o, nb.Length);
        o.Write(nb);
        Span<byte> lb = stackalloc byte[8];
        BinaryPrimitives.WriteInt64LittleEndian(lb, body.Length);
        o.Write(lb);
        o.Write(body);
    }

    private static void WriteInt32(Stream o, int v)
    {
        Span<byte> b = stackalloc byte[4];
        BinaryPrimitives.WriteInt32LittleEndian(b, v);
        o.Write(b);
    }

    private static int ReadInt32(Stream i)
    {
        Span<byte> b = stackalloc byte[4];
        i.ReadExactly(b);
        return BinaryPrimitives.ReadInt32LittleEndian(b);
    }
}

/// <summary>区画の中身: (キー, 型, 個数, 値) の並び。</summary>
public sealed class SectionWriter : ISnapshotWriter
{
    private readonly MemoryStream _ms = new();
    private readonly HashSet<string> _keys = [];

    public void Write(string key, ReadOnlySpan<double> values) => WriteEntry(key, 1, values.Length, System.Runtime.InteropServices.MemoryMarshal.AsBytes(values), 8);
    public void Write(string key, ReadOnlySpan<long> values) => WriteEntry(key, 2, values.Length, System.Runtime.InteropServices.MemoryMarshal.AsBytes(values), 8);

    private void WriteEntry(string key, byte kind, int count, ReadOnlySpan<byte> raw, int size)
    {
        if (!_keys.Add(key)) throw new ArgumentException($"キー {key} が重複しています");
        var kb = Encoding.UTF8.GetBytes(key);
        Span<byte> b = stackalloc byte[8];
        BinaryPrimitives.WriteInt32LittleEndian(b, kb.Length); _ms.Write(b[..4]);
        _ms.Write(kb);
        _ms.WriteByte(kind);
        BinaryPrimitives.WriteInt32LittleEndian(b, count); _ms.Write(b[..4]);
        if (BitConverter.IsLittleEndian) _ms.Write(raw);
        else
        {
            for (int i = 0; i < count; i++)
            {
                var chunk = raw.Slice(i * size, size).ToArray();
                Array.Reverse(chunk);
                _ms.Write(chunk);
            }
        }
    }

    public byte[] ToArray() => _ms.ToArray();
}

public sealed class SectionReader : ISnapshotReader
{
    private readonly Dictionary<string, (byte Kind, byte[] Data)> _entries = [];

    public SectionReader(byte[] body)
    {
        int p = 0;
        while (p < body.Length)
        {
            int kl = BinaryPrimitives.ReadInt32LittleEndian(body.AsSpan(p)); p += 4;
            string key = Encoding.UTF8.GetString(body, p, kl); p += kl;
            byte kind = body[p++];
            int count = BinaryPrimitives.ReadInt32LittleEndian(body.AsSpan(p)); p += 4;
            var data = body.AsSpan(p, count * 8).ToArray(); p += count * 8;
            if (!BitConverter.IsLittleEndian)
                for (int i = 0; i < count; i++) Array.Reverse(data, i * 8, 8);
            _entries[key] = (kind, data);
        }
    }

    public double[] ReadDoubles(string key) => Get(key, 1, b => System.Runtime.InteropServices.MemoryMarshal.Cast<byte, double>(b).ToArray());
    public long[] ReadLongs(string key) => Get(key, 2, b => System.Runtime.InteropServices.MemoryMarshal.Cast<byte, long>(b).ToArray());
    public bool Has(string key) => _entries.ContainsKey(key);

    private T Get<T>(string key, byte kind, Func<byte[], T> conv)
    {
        if (!_entries.TryGetValue(key, out var e)) throw new InvalidDataException($"スナップショットにキー {key} がありません");
        if (e.Kind != kind) throw new InvalidDataException($"キー {key} の型が違います");
        return conv(e.Data);
    }
}
