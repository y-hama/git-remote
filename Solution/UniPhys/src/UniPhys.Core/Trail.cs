using System.Collections.Immutable;

namespace UniPhys.Core;

/// <summary>物の手前に重ねて描く線分1つ（ワールド座標 [m]）。画面に出す時だけの印で、物理にも出力する画像にも入らない。</summary>
/// <param name="Width">線の半幅 [画素]。</param>
public readonly record struct Stroke(Vector3D From, Vector3D To, Vector3D Color, double Width);

/// <summary>選んだ物の重心の軌跡。覚えた状態（<see cref="History"/>）の重心をつなぎ、見ている時刻の位置に印を付ける。</summary>
public static class Trail
{
    /// <summary>過去（見ている時刻まで）と、その先の色。通り道と別の時刻の姿の色に合わせる。</summary>
    public static readonly Vector3D Past = new(1, 0.55, 0.1), Ahead = new(0.2, 0.6, 1), Here = new(1, 1, 1);

    private const int mostSegments = 240;

    /// <summary>selected とその中の物の、質量の重みを付けた重心。重心を持つ物が無ければ null。</summary>
    public static Vector3D? CenterOf(Scene scene, WorldView view, Guid selected)
    {
        var (sum, mass) = (Vector3D.Zero, 0.0);
        foreach (var node in scene.Subtree(selected))
            // 「一体」グループ自身の値は、中の物を足した値と重なるので数えない。
            if (node is SceneObject && view.Bodies.GetValueOrDefault(node.Id) is { Center: { } center, Mass: > 0 } body)
                (sum, mass) = (sum + center * body.Mass, mass + body.Mass);
        return mass > 0 ? sum * (1 / mass) : null;
    }

    /// <summary>time の時の重心。覚えた状態の間は、直線で補う。</summary>
    public static Vector3D? CenterAt(Scene scene, History history, Guid selected, double time)
    {
        var samples = history.Samples;
        if (samples.Count == 0)
            return null;
        var after = history.After(time);
        if (after == 0 || after == samples.Count)
            return CenterOf(scene, samples[after == 0 ? 0 : ^1].View, selected);
        var (a, b) = (samples[after - 1], samples[after]);
        return CenterOf(scene, a.View, selected) is { } from && CenterOf(scene, b.View, selected) is { } to
            ? from + (to - from) * ((time - a.Time) / (b.Time - a.Time)) : null;
    }

    /// <summary>目盛りを打つ時間の間隔 [s]。全体が 3〜20 区間になる、切りのよい値。</summary>
    public static double TickInterval(double span)
    {
        if (!(span > 0))
            return 0;
        var step = Math.Pow(10, Math.Floor(Math.Log10(span / 10)));
        return span / step <= 20 ? step : span / (2 * step) <= 20 ? 2 * step : 5 * step;
    }

    /// <summary>覚えた状態の間を直線で補った時の、位置の誤差の見積もり [m]。続く3つの状態の、真ん中の点と直線との離れの 1/4（放物線では区間の中央の離れに当たる）の最大。</summary>
    public static double InterpolationError(Scene scene, History history, Guid selected)
    {
        var samples = history.Samples;
        var worst = 0.0;
        for (var i = 1; i + 1 < samples.Count; i++)
            if (CenterOf(scene, samples[i - 1].View, selected) is { } a && CenterOf(scene, samples[i].View, selected) is { } b && CenterOf(scene, samples[i + 1].View, selected) is { } c)
            {
                var line = a + (c - a) * ((samples[i].Time - samples[i - 1].Time) / (samples[i + 1].Time - samples[i - 1].Time));
                worst = Math.Max(worst, (b - line).Length / 4);
            }
        return worst;
    }

    /// <summary>軌跡の線、等しい時間ごとの目盛り、time の位置の印。重心が動いていなければ空。</summary>
    /// <param name="pixel">距離 1 m の所で、画面の1画素にあたる長さ [m]。印の大きさを画面の上でそろえるのに使う。</param>
    public static ImmutableArray<Stroke> Strokes(Scene scene, History history, Guid selected, double time, Vector3D eye, double pixel)
    {
        if (history.Count < 2 || !scene.Nodes.ContainsKey(selected))
            return [];
        var (first, last) = (history.First, history.Last);
        var lines = ImmutableArray.CreateBuilder<Stroke>();
        Vector3D? previous = CenterAt(scene, history, selected, first), start = previous;
        var moved = 0.0;
        for (var k = 1; k <= mostSegments; k++)
        {
            var at = first + (last - first) * k / mostSegments;
            var next = CenterAt(scene, history, selected, at);
            if (previous is { } a && next is { } b)
            {
                lines.Add(new(a, b, at <= time ? Past : Ahead, 1.3));
                moved = Math.Max(moved, (b - start!.Value).Length);
            }
            previous = next;
            start ??= next;
        }
        // 止まっている物には出さない。
        if (moved < 1e-3)
            return [];

        void Cross(Vector3D at, double pixels, Vector3D color, double width)
        {
            var size = pixels * pixel * (at - eye).Length;
            foreach (var along in (ReadOnlySpan<Vector3D>)[Vector3D.UnitX, Vector3D.UnitY, Vector3D.UnitZ])
                lines.Add(new(at - along * size, at + along * size, color, width));
        }
        var tick = TickInterval(last - first);
        for (var k = (long)Math.Ceiling(first / tick); k * tick <= last; k++)
            if (CenterAt(scene, history, selected, k * tick) is { } mark)
                Cross(mark, 3.5, k * tick <= time ? Past : Ahead, 1);
        if (CenterAt(scene, history, selected, time) is { } here)
        {
            Cross(here, 11, Here, 1.6);
            // 印の位置が分かるように、床（高さ 0）へ下ろした線を引く。
            if (here.Z > 0)
                lines.Add(new(here, here with { Z = 0 }, Here, 0.4));
        }
        return lines.ToImmutable();
    }
}
