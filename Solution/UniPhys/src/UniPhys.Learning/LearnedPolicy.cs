using System.Buffers.Binary;
using System.Text.Encodings.Web;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Text.Unicode;
using UniPhys.Core;

namespace UniPhys.Learning;

/// <summary>学習結果。学んだ時のユニットとコードも一緒に持つので、このファイルだけで動かせる。</summary>
/// <param name="Weights">方策の網の重み。</param>
/// <param name="Statistics">観測をそろえる値。</param>
public sealed record LearnedPolicy(LearningSetup Setup, float[] Weights, float[] Statistics)
{
    /// <summary>学習した回数。</summary>
    public long Round { get; init; }

    private const string format = "uniphys-policy";

    public void Save(string path)
    {
        // 書いている途中で失敗しても、前のファイルを壊さない。
        File.WriteAllText(path + ".tmp", ToJson(indented: true));
        File.Move(path + ".tmp", path, true);
    }

    /// <summary>ファイルと同じ中身の JSON。体に持たせる時にも使う。</summary>
    public string ToJson(bool indented = false)
    {
        static string Pack(float[] values)
        {
            var bytes = new byte[values.Length * sizeof(float)];
            for (var i = 0; i < values.Length; i++)
                BinaryPrimitives.WriteSingleLittleEndian(bytes.AsSpan(i * sizeof(float)), values[i]);
            return Convert.ToBase64String(bytes);
        }
        var root = new JsonObject
        {
            ["format"] = format,
            ["version"] = 1,
            ["round"] = Round,
            ["setup"] = JsonNode.Parse(SceneSerializer.Serialize(SceneEditor.WithoutSkills(Setup.Unit) with { Learning = Setup with { Unit = SceneEditor.WithoutSkills(Setup.Unit) } })),
            ["weights"] = Pack(Weights),
            ["statistics"] = Pack(Statistics),
        };
        return root.ToJsonString(new() { WriteIndented = indented, Encoder = JavaScriptEncoder.Create(UnicodeRanges.All) });
    }

    /// <exception cref="SceneFormatException">学習結果のファイルではないか、壊れている。</exception>
    public static LearnedPolicy Load(string path)
    {
        return Parse(File.ReadAllText(path));
    }

    /// <exception cref="SceneFormatException">学習結果の中身ではないか、壊れている。</exception>
    public static LearnedPolicy Parse(string json)
    {
        var broken = new LocalizedText("学習結果のファイルではないか、壊れています", "This is not a learned result file, or it is broken");
        try
        {
            var root = JsonNode.Parse(json);
            if ((string?)root?["format"] != format || SceneSerializer.Deserialize(root["setup"]!.ToJsonString()).Learning is not { } setup)
                throw new SceneFormatException(broken);
            static float[] Unpack(string text)
            {
                var bytes = Convert.FromBase64String(text);
                return [.. Enumerable.Range(0, bytes.Length / sizeof(float)).Select(i => BinaryPrimitives.ReadSingleLittleEndian(bytes.AsSpan(i * sizeof(float))))];
            }
            // 媒質の力を加える前に学んだ結果は、空気の無い所で学んでいる。ユニットは、学んだ時の通りの真空にする。
            if (SceneSerializer.LacksMedium(json))
                setup = setup with { Unit = setup.Unit with { Medium = Medium.Vacuum } };
            return new(setup, Unpack((string)root["weights"]!), Unpack((string)root["statistics"]!)) { Round = (long?)root["round"] ?? 0 };
        }
        catch (Exception e) when (e is JsonException or FormatException or InvalidOperationException or NullReferenceException)
        {
            throw new SceneFormatException(broken, e);
        }
    }
}
