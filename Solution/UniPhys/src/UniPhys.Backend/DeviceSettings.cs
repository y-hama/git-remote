using System.Text.Json;
using UniPhys.Compute;

namespace UniPhys.Backend;

/// <summary>役割の割当を PC ごとに保存する。path が null なら何もしない。</summary>
public sealed class DeviceSettings(string? path, ILogger<DeviceSettings> logger)
{
    public static string DefaultPath =>
        Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "UniPhys", "devices.json");

    /// <summary>保存した割当を使う。外された GPU などは無視し、自動の割当のままにする。</summary>
    public void Apply(ComputeDevices devices)
    {
        if (!File.Exists(path))
            return;
        try
        {
            foreach (var (role, id) in JsonSerializer.Deserialize<Dictionary<DeviceRole, string>>(File.ReadAllText(path)) ?? [])
                devices.Assign(role, id);
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException or JsonException)
        {
            logger.LogWarning("デバイスの設定を読めないため、自動の割当を使います: {Reason}", e.Message);
        }
    }

    public void Save(ComputeDevices devices)
    {
        if (path is null)
            return;
        try
        {
            Directory.CreateDirectory(Path.GetDirectoryName(path)!);
            File.WriteAllText(path, JsonSerializer.Serialize(Enum.GetValues<DeviceRole>().ToDictionary(r => r, r => devices.DeviceFor(r).Id)));
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException)
        {
            logger.LogWarning("デバイスの設定を保存できません: {Reason}", e.Message);
        }
    }
}
