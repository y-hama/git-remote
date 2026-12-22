using System.ComponentModel;
using System.Diagnostics;
using System.Text;

namespace UniPhys.Recording;

/// <summary>FFmpeg が無い、または動画を作れなかったことを伝える。</summary>
public sealed class VideoException(string message, Exception? inner = null) : Exception(message, inner);

/// <summary>画像を順に FFmpeg へ渡し、mp4（H.264）にする。</summary>
public sealed class VideoWriter : IDisposable
{
    public const string Nvenc = "h264_nvenc", X264 = "libx264";

    private static readonly Lazy<string?> encoder = new(() => Works(Nvenc) ? Nvenc : Works(X264) ? X264 : null);
    /// <summary>この PC で使えるエンコーダ。GPU の NVENC を優先する。FFmpeg が無ければ null。</summary>
    public static string? Encoder => encoder.Value;

    private readonly Process process;
    private readonly StringBuilder errors = new();

    /// <param name="width">幅。高さとともに偶数にする。</param>
    public VideoWriter(string path, int width, int height, int fps, string encoder)
    {
        string[] quality = encoder == Nvenc ? ["-preset", "p6", "-rc", "vbr", "-cq", "19", "-b:v", "0"] : ["-preset", "medium", "-crf", "18"];
        process = Start([
            "-hide_banner", "-loglevel", "error", "-nostats", "-y",
            "-f", "rawvideo", "-pixel_format", "rgba", "-video_size", $"{width}x{height}", "-framerate", $"{fps}", "-i", "-",
            // 色の換算の規格を画像の中身と記録の両方で bt709 にそろえ、再生ソフトによる色の違いを防ぐ。
            "-vf", "scale=out_color_matrix=bt709:out_range=tv,format=yuv420p", "-c:v", encoder, .. quality,
            "-colorspace", "bt709", "-color_primaries", "bt709", "-color_trc", "bt709", "-color_range", "tv",
            "-movflags", "+faststart", "-f", "mp4", path], true);
        process.ErrorDataReceived += (_, e) =>
        {
            lock (errors)
                errors.AppendLine(e.Data);
        };
        process.BeginErrorReadLine();
    }

    /// <summary>次の1枚。1画素は RGBA の4バイト。</summary>
    public void Write(ReadOnlySpan<byte> rgba)
    {
        try
        {
            process.StandardInput.BaseStream.Write(rgba);
        }
        catch (IOException e)
        {
            throw Failure(e);
        }
    }

    /// <summary>最後の1枚の後に呼ぶ。ファイルが完成するまで待つ。</summary>
    public void Finish()
    {
        try
        {
            process.StandardInput.Close();
        }
        catch (IOException e)
        {
            throw Failure(e);
        }
        process.WaitForExit();
        if (process.ExitCode != 0)
            throw Failure(null);
    }

    public void Dispose()
    {
        if (!process.HasExited)
            process.Kill();
        process.Dispose();
    }

    private VideoException Failure(Exception? inner)
    {
        process.WaitForExit(5000);
        lock (errors)
            return new(errors.ToString().Trim(), inner);
    }

    private static bool Works(string encoder)
    {
        try
        {
            using var process = Start(["-hide_banner", "-loglevel", "quiet", "-f", "lavfi", "-i", "color=size=256x256:rate=30:duration=0.1", "-c:v", encoder, "-f", "null", "-"], false);
            process.WaitForExit();
            return process.ExitCode == 0;
        }
        catch (VideoException)
        {
            return false;
        }
    }

    private static Process Start(string[] arguments, bool piped)
    {
        var info = new ProcessStartInfo("ffmpeg", arguments) { RedirectStandardInput = piped, RedirectStandardError = piped, UseShellExecute = false, CreateNoWindow = true };
        try
        {
            return Process.Start(info)!;
        }
        catch (Win32Exception e)
        {
            throw new VideoException("FFmpeg を起動できない", e);
        }
    }
}
