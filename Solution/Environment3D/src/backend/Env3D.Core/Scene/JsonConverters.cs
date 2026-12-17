using System.Text.Json;
using System.Text.Json.Serialization;
using Env3D.Core.Ids;
using Env3D.Core.Mathematics;

namespace Env3D.Core.Scene;

/// <summary>Vec3d を [x, y, z] で読み書きする。倍精度を往復で失わない (R 形式)。</summary>
public sealed class Vec3dJsonConverter : JsonConverter<Vec3d>
{
    public override Vec3d Read(ref Utf8JsonReader r, Type t, JsonSerializerOptions o)
    {
        var a = JsonArrayReader.ReadDoubles(ref r, 3);
        return new Vec3d(a[0], a[1], a[2]);
    }
    public override void Write(Utf8JsonWriter w, Vec3d v, JsonSerializerOptions o)
    { w.WriteStartArray(); w.WriteNumberValue(v.X); w.WriteNumberValue(v.Y); w.WriteNumberValue(v.Z); w.WriteEndArray(); }
}

/// <summary>Quatd を [x, y, z, w] で読み書きする。</summary>
public sealed class QuatdJsonConverter : JsonConverter<Quatd>
{
    public override Quatd Read(ref Utf8JsonReader r, Type t, JsonSerializerOptions o)
    {
        var a = JsonArrayReader.ReadDoubles(ref r, 4);
        return new Quatd(a[0], a[1], a[2], a[3]);
    }
    public override void Write(Utf8JsonWriter w, Quatd q, JsonSerializerOptions o)
    { w.WriteStartArray(); w.WriteNumberValue(q.X); w.WriteNumberValue(q.Y); w.WriteNumberValue(q.Z); w.WriteNumberValue(q.W); w.WriteEndArray(); }
}

public sealed class EntityIdJsonConverter : JsonConverter<EntityId>
{
    public override EntityId Read(ref Utf8JsonReader r, Type t, JsonSerializerOptions o) => new(r.GetInt64());
    public override void Write(Utf8JsonWriter w, EntityId v, JsonSerializerOptions o) => w.WriteNumberValue(v.Value);
}

internal static class JsonArrayReader
{
    public static double[] ReadDoubles(ref Utf8JsonReader r, int n)
    {
        if (r.TokenType != JsonTokenType.StartArray) throw new JsonException("配列が必要です");
        var a = new double[n];
        for (int i = 0; i < n; i++)
        {
            if (!r.Read() || r.TokenType != JsonTokenType.Number) throw new JsonException($"数値が {n} 個必要です");
            a[i] = r.GetDouble();
        }
        if (!r.Read() || r.TokenType != JsonTokenType.EndArray) throw new JsonException($"要素は {n} 個です");
        return a;
    }
}
