using System.Text.Json;
using System.Text.Json.Serialization;

namespace Env3D.Protocol;

/// <summary>メッセージの向き。</summary>
public enum Direction { ToServer, ToClient }

/// <summary>メッセージの payload 型に付ける。type 名と向きを TypeScript 生成と振り分けに使う。</summary>
[AttributeUsage(AttributeTargets.Class, AllowMultiple = true)]
public sealed class ProtocolMessageAttribute(string type, Direction direction) : Attribute
{
    public string Type { get; } = type;
    public Direction Direction { get; } = direction;
}

/// <summary>共通の封筒 (設計 01 §9.1)。</summary>
public sealed record Envelope(int V, string Type, string? Id, JsonElement? Payload)
{
    public const int CurrentVersion = 1;
}

public enum FrameTransport { Shared, WebSocket }

public enum SimStatusKind { Empty, Ready, Running, Paused, Faulted, Exporting, Recomputing }

public enum SeverityKind { Info, Notice, Warning, Error }

// ---- セッション ----

[ProtocolMessage("session.hello", Direction.ToServer)]
public sealed record SessionHello(string ClientVersion, FrameTransport PreferredTransport);

public sealed record ModuleInfo(string Id, string DisplayName);

[ProtocolMessage("session.welcome", Direction.ToClient)]
public sealed record SessionWelcome(string ServerVersion, int ProtocolVersion, string DeviceKind, string DeviceName,
    IReadOnlyList<ModuleInfo> Modules, IReadOnlyList<FrameTransport> Transports);

// ---- シミュレーション制御 ----

[ProtocolMessage("sim.play", Direction.ToServer)]
[ProtocolMessage("sim.pause", Direction.ToServer)]
[ProtocolMessage("sim.reset", Direction.ToServer)]
public sealed record Empty;

[ProtocolMessage("sim.step", Direction.ToServer)]
public sealed record SimStep(int Count = 1);

[ProtocolMessage("sim.setTimeScale", Direction.ToServer)]
public sealed record SimSetTimeScale(double Scale);

[ProtocolMessage("sim.status", Direction.ToClient)]
public sealed record SimStatus(SimStatusKind Status, long Step, double Time, double RequestedTimeScale, double EffectiveTimeScale,
    bool TooHeavy, double PhysicsStepsPerSecond, double RenderFps, string? FaultMessage, double PhysicsFrameMs = 0);

// ---- カメラ (設計 02 §4) ----

/// <summary>カメラの状態。position は [x,y,z]、rotation は四元数 [x,y,z,w]、pivotDistance は注視点までの距離。</summary>
[ProtocolMessage("camera.set", Direction.ToServer)]
[ProtocolMessage("camera.state", Direction.ToClient)]
public sealed record CameraMessage(IReadOnlyList<double> Position, IReadOnlyList<double> Rotation, double FovYDeg, double PivotDistance);

// ---- フレーム (共有メモリ転送路、設計 01 §9.3) ----

/// <summary>共有メモリの面 plane に新しいフレームを書いた。generation は共有メモリを作り直すたびに増える。</summary>
[ProtocolMessage("frame.ready", Direction.ToClient)]
public sealed record FrameReady(int Plane, long Sequence, int Generation);

/// <summary>面 plane を読み終えた (再利用してよい)。</summary>
[ProtocolMessage("frame.done", Direction.ToServer)]
public sealed record FrameDone(int Plane, int Generation);

// ---- 描画設定 (設計 02 §5) ----

/// <summary>描画解像度 (フロントが表示領域と倍率から決める)。</summary>
[ProtocolMessage("render.setResolution", Direction.ToServer)]
public sealed record RenderSetResolution(int Width, int Height);

// ---- 通知 ----

[ProtocolMessage("diag.event", Direction.ToClient)]
public sealed record DiagEvent(SeverityKind Severity, string Source, string Message, IReadOnlyList<long> EntityIds, long Step);

public sealed record SeriesPoint(long Step, double Error);

public sealed record InvariantSeries(string Key, string DisplayName, double Baseline, double LastValue, double MaxError, IReadOnlyList<SeriesPoint> Points);

[ProtocolMessage("diag.series", Direction.ToClient)]
public sealed record DiagSeries(IReadOnlyList<InvariantSeries> Series, double NoticeThreshold = 1e-6, double WarningThreshold = 1e-3);

public sealed record ApproximationInfo(string Key, string Owner, string DisplayName, string Description, string ValidityText, bool InRange, string? Reason);

/// <summary>使用中の近似の一覧 (設計 02 §8)。変わったときと接続時に送る。</summary>
[ProtocolMessage("diag.approximations", Direction.ToClient)]
public sealed record DiagApproximations(IReadOnlyList<ApproximationInfo> Items);

// ---- 応答 ----

[ProtocolMessage("ack", Direction.ToClient)]
public sealed record Ack(string RequestType);

[ProtocolMessage("error", Direction.ToClient)]
public sealed record ErrorMessage(string Code, string Message);

/// <summary>JSON の設定と封筒の組み立て。</summary>
public static class ProtocolJson
{
    public static readonly JsonSerializerOptions Options = new(JsonSerializerDefaults.Web)
    {
        Converters = { new JsonStringEnumConverter(JsonNamingPolicy.CamelCase) },
        DefaultIgnoreCondition = JsonIgnoreCondition.Never,
    };

    public static string Serialize<T>(string type, T payload, string? id = null)
        => JsonSerializer.Serialize(new Envelope(Envelope.CurrentVersion, type, id, JsonSerializer.SerializeToElement(payload, Options)), Options);

    public static Envelope ParseEnvelope(string json)
        => JsonSerializer.Deserialize<Envelope>(json, Options) ?? throw new JsonException("空のメッセージ");

    public static T PayloadAs<T>(this Envelope e) where T : new()
        => e.Payload is { ValueKind: not JsonValueKind.Null and not JsonValueKind.Undefined } p
            ? p.Deserialize<T>(Options) ?? new T()
            : new T();

    public static T PayloadAsRecord<T>(this Envelope e)
        => e.Payload is { } p ? p.Deserialize<T>(Options) ?? throw new JsonException($"{e.Type} の payload がありません")
            : throw new JsonException($"{e.Type} の payload がありません");

    /// <summary>ProtocolMessage 属性の付いた全メッセージ (type 名順)。</summary>
    public static IReadOnlyList<(string Type, Direction Direction, Type PayloadType)> AllMessages()
        => typeof(Envelope).Assembly.GetTypes()
            .SelectMany(t => t.GetCustomAttributes(typeof(ProtocolMessageAttribute), false).Cast<ProtocolMessageAttribute>()
                .Select(a => (a.Type, a.Direction, t)))
            .OrderBy(x => x.Type, StringComparer.Ordinal).ToList();
}
