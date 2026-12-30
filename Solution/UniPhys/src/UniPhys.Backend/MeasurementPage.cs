using System.Globalization;
using System.Net;
using System.Text;

namespace UniPhys.Backend;

/// <summary>測定の結果を、そのまま読める1つの HTML にする。</summary>
public static class MeasurementPage
{
    /// <summary>1つの値。小さいほど速い値は Smaller を true にする。</summary>
    private sealed record Item(string Name, string Unit, bool Smaller, Func<Measurement.SceneResult, double?> Value, bool SameSteps = false);

    private static readonly Item[] Items =
    [
        new("物理 1ステップ", "ms", true, r => r.Speed?.StepSeconds * 1000),
        new("決めた速さに対する割合", "倍", false, r => r.Speed?.Speed),
        new("描画 1枚", "ms", true, r => r.Speed?.DrawSeconds * 1000),
        new("世界を256個並べた歩数", "歩/秒", false, r => r.Many),
        new("CPU の物理 1ステップ", "ms", true, r => r.Cpu * 1000, SameSteps: true),
    ];

    public static string Make(Measurement.Result now, IReadOnlyList<Measurement.Result> earlier)
    {
        var html = new StringBuilder();
        static string Text(string s) => WebUtility.HtmlEncode(s);
        static string Number(double? v) => v is { } x ? x.ToString(Math.Abs(x) >= 1000 ? "#,0" : "G3", CultureInfo.InvariantCulture) : "—";
        html.Append("""
            <!DOCTYPE html>
            <html lang="ja"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>UniPhys の測定</title>
            <style>
            body{font-family:system-ui,sans-serif;margin:16px;color:#1c1c1c;background:#fff}
            .wrap{overflow-x:auto}table{border-collapse:collapse;font-size:13px}
            th,td{border:1px solid #ccc;padding:4px 8px;text-align:right;vertical-align:top}
            td:first-child,th:first-child{text-align:left}
            .fast{color:#0a6b2d}.slow{color:#b3261e}.bad{background:#fde7e5;text-align:left}
            small{color:#666;display:block}img{width:240px;display:block}
            </style></head><body><h1>UniPhys の測定</h1>
            """);
        // 代表だけの回とすべての回が混ざるので、シーンごとに、そのシーンを測った前回と最初と比べる。
        var previous = earlier.Count > 0 ? earlier[^1] : null;
        var first = earlier.Count > 1 ? earlier[0] : null;
        static string Label(Measurement.Result r) => $"{r.Made}（版 {r.Commit}）";
        html.Append($"<p>今回: {Text(Label(now))}<br>{Text(now.Processor)}<br>GPU: {Text(now.Gpu.Length > 0 ? now.Gpu : "使っていない")}</p>");
        html.Append(previous is null
            ? "<p><b>この PC の初めての測定です。</b>次に測ると、今回との差が出ます。</p>"
            : $"<p>各欄の下の % は、前回 {Text(Label(previous))} との差{(first is null ? "" : $"と、最初の {Text(Label(first))} との差")}です（そのシーンを測っていない回は飛ばします）。緑は速くなった、赤は遅くなった値です。同じ版でも数%は揺れます。</p>");

        var failed = now.Scenes.Count(s => s.Failures is { Count: > 0 });
        var compared = now.Scenes.Where(s => s.Agreement is not null).ToList();
        var different = compared.Count(s => Differs(s.Agreement!));
        html.Append($"<h2>まとめ</h2><p>{(now.Quick ? "代表のシーンを短く測りました。" : "")}測ったシーン {now.Scenes.Count} / {now.Total}{(now.Only.Length > 0 ? $"（名前に「{Text(now.Only)}」を含むもの）" : "")}。失敗のあったシーン {failed}。");
        html.Append(now.Gpu.Length == 0 ? "GPU が無いので、GPU と CPU は比べていません。"
            : compared.Count == 0 ? "GPU と CPU を比べられたシーンはありません。"
            : $"GPU と CPU を比べたシーン {compared.Count}、そのうち違いが大きいもの {different}。");
        html.Append("</p>");
        if (now.Skipped is { Count: > 0 } skipped)
            html.Append($"<p class=\"bad\">{Measurement.QuickTotal.TotalMinutes:F0} 分の上限で、測れなかったシーン {skipped.Count}: {Text(string.Join("、", skipped))}。名前を指定すれば測れます。</p>");

        html.Append("<div class=\"wrap\"><table><tr><th>シーン</th>");
        foreach (var item in Items)
            html.Append($"<th>{item.Name}<small>{item.Unit}</small></th>");
        html.Append("<th>GPU と CPU の差<small>位置 mm / エネルギー % / 色</small></th><th>CPU の画</th><th>GPU の画</th></tr>");
        // 失敗と違いの大きいシーンを上に出す。
        foreach (var scene in now.Scenes.OrderByDescending(s => s.Failures is { Count: > 0 }).ThenByDescending(s => s.Agreement is { } a && Differs(a)))
        {
            html.Append($"<tr><td>{Text(scene.Scene)}");
            foreach (var failure in scene.Failures ?? [])
                html.Append($"<div class=\"bad\">{Text(failure)}</div>");
            html.Append("</td>");
            foreach (var item in Items)
            {
                var value = item.Value(scene);
                html.Append($"<td>{Number(value)}");
                var had = earlier.Select(r => r.Scenes.FirstOrDefault(s => s.Scene == scene.Scene)).OfType<Measurement.SceneResult>().ToList();
                foreach (var (label, before) in new[] { ("前回", had.Count > 0 ? had[^1] : null), ("最初", had.Count > 1 ? had[0] : null) })
                    // CPU の時間は進めたステップの平均なので、歩数が違う回とは比べない。
                    if (value is { } v && before is not null && item.Value(before) is { } b && b != 0 && (!item.SameSteps || before.Agreement?.Steps == scene.Agreement?.Steps))
                    {
                        var change = (v / b - 1) * 100;
                        var mood = Math.Abs(change) < 5 ? "" : change < 0 == item.Smaller ? "fast" : "slow";
                        html.Append($"<small class=\"{mood}\">{label} {change.ToString("+0;-0;0", CultureInfo.InvariantCulture)}%</small>");
                    }
                html.Append("</td>");
            }
            if (scene.Agreement is { } agreement)
                html.Append($"<td{(Differs(agreement) ? " class=\"bad\"" : "")}>{Number(agreement.Position * 1000)} / {Number(agreement.Energy * 100)} / {Number(agreement.Image)}<small>{agreement.Steps} ステップ後</small>{Text(agreement.Problem ?? "")}</td>");
            else
                html.Append("<td>—</td>");
            foreach (var image in new[] { scene.CpuImage, scene.GpuImage })
                html.Append(image is null ? "<td>—</td>" : $"<td><img loading=\"lazy\" alt=\"{Text(scene.Scene)}\" src=\"data:image/png;base64,{image}\"></td>");
            html.Append("</tr>");
        }
        html.Append("</table></div>");
        var detailed = now.Scenes.Where(s => s.Breakdown is { Count: > 0 }).ToList();
        if (detailed.Count > 0)
        {
            html.Append("<h2>時間の内訳</h2><p>起動するたびに終わりを待って測るので、合計は上の表と一致しません。</p><div class=\"wrap\"><table><tr><th>対象</th><th>シーン</th><th>合計 ms</th><th>カーネル ms</th><th>ほか ms</th><th>起動の回数</th><th>時間の長いカーネル（ms、回数）</th></tr>");
            foreach (var row in detailed.SelectMany(s => s.Breakdown!))
                html.Append($"<tr>{string.Concat(row.Trim('|').Split('|').Select(c => $"<td>{Text(c.Trim()).Replace("、", "<br>")}</td>"))}</tr>");
            html.Append("</table></div>");
        }
        html.Append(string.Create(CultureInfo.InvariantCulture, $"""
            <h2>読み方</h2><ul>
            <li>赤い欄は、位置の差が {Measurement.PositionMark * 1000} mm、エネルギーの差が {Measurement.EnergyMark * 100}%、色の差（0〜255 の平均）が {Measurement.ImageMark} のどれかを超えたものです。合格の基準ではなく、調べる順の目印です。激しくぶつかるシーンや水は、小さな丸めの違いが広がることもあります。</li>
            <li>位置とエネルギーは、GPU と CPU を同じ格子の細かさ（CPU の標準）にして、同じ数だけ進めて比べます。速さは、GPU の標準の細かさで測ります。色は、CPU で計算した同じ状態を、両方で描いて比べます。</li>
            <li>CPU も単精度の同じ式です。両方が同じように間違っている所は、この比較ではわかりません。</li>
            <li>「決めた速さに対する割合」は、シーンの再生の速さ（スローなど）を含みます。10分の1のスローのシーンは、時間刻み ÷ 1ステップの時間の10倍になります。</li>
            <li>代表だけを測る回は、比べるために進める時間が {Measurement.QuickComparisonSeconds} 秒までなので、重いシーンは差を見るステップの数が少なくなります。CPU の時間の % は、ステップの数が同じ回とだけ比べます。全体はビルドを含めて {Measurement.QuickTotal.TotalMinutes} 分で打ち切ります。</li>
            <li>「—」は、その測り方が当てはまらないか、測れなかったものです。</li>
            </ul></body></html>
            """));
        return html.ToString();
    }

    private static bool Differs(Measurement.Agreement a) =>
        a.Problem is not null || a.Position > Measurement.PositionMark || a.Energy > Measurement.EnergyMark || a.Image > Measurement.ImageMark;
}
