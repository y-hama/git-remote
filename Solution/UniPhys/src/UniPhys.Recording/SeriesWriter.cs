using System.Collections.Immutable;
using System.Globalization;
using System.Text;
using UniPhys.Core;

namespace UniPhys.Recording;

/// <summary>ある時刻の、動いた物体の状態。</summary>
public sealed record SeriesRow(long Step, double Time, WorldView? World);

/// <summary>
/// 物理量の時系列を CSV に書く。1行が1つの時刻で、列は時刻、系全体の量、オブジェクトごとの量の順。
/// 単位はスケールによらず SI（角度だけは度）とする。
/// </summary>
public sealed class SeriesWriter : IDisposable
{
    private static readonly (string Ja, string En, string Unit, Func<WorldReport, double> Value)[] totals =
    [
        ("系全体の運動エネルギー", "Total kinetic energy", "J", t => t.KineticEnergy),
        ("系全体の弾性エネルギー", "Total elastic energy", "J", t => t.ElasticEnergy),
        ("系全体の重力の位置エネルギー", "Total gravitational potential energy", "J", t => t.PotentialEnergy),
        ("熱になったエネルギー", "Energy turned into heat", "J", t => t.Heat),
        ("系全体のエネルギー", "Total energy", "J", t => t.TotalEnergy),
        ("質量のずれ（時刻0との比）", "Mass error (relative to t = 0)", "", t => t.MassError),
        ("運動量のずれ（時刻0との比）", "Momentum error (relative to t = 0)", "", t => t.MomentumError),
        ("角運動量のずれ（時刻0との比）", "Angular momentum error (relative to t = 0)", "", t => t.AngularMomentumError),
        ("全エネルギーのずれ（時刻0との比）", "Energy error (relative to t = 0)", "", t => t.EnergyError),
        ("出入りした質量", "Mass entered minus left", "kg", t => t.Exchange.Mass),
        ("出入りした運動量 X", "Momentum entered minus left X", "kg m/s", t => t.Exchange.Momentum.X),
        ("出入りした運動量 Y", "Momentum entered minus left Y", "kg m/s", t => t.Exchange.Momentum.Y),
        ("出入りした運動量 Z", "Momentum entered minus left Z", "kg m/s", t => t.Exchange.Momentum.Z),
        ("出入りしたエネルギー", "Energy entered minus left", "J", t => t.Exchange.Energy),
        ("外から受けた運動量 X", "Momentum received from outside X", "kg m/s", t => t.Exchange.ReceivedMomentum.X),
        ("外から受けた運動量 Y", "Momentum received from outside Y", "kg m/s", t => t.Exchange.ReceivedMomentum.Y),
        ("外から受けた運動量 Z", "Momentum received from outside Z", "kg m/s", t => t.Exchange.ReceivedMomentum.Z),
        ("外から受けた角運動量 X", "Angular momentum received from outside X", "kg m^2/s", t => t.Exchange.ReceivedAngular.X),
        ("外から受けた角運動量 Y", "Angular momentum received from outside Y", "kg m^2/s", t => t.Exchange.ReceivedAngular.Y),
        ("外から受けた角運動量 Z", "Angular momentum received from outside Z", "kg m^2/s", t => t.Exchange.ReceivedAngular.Z),
        ("外から受けたエネルギー", "Energy received from outside", "J", t => t.Exchange.ReceivedEnergy),
    ];

    /// <summary>物1つあたりの列の数。位置、回転、速度、角速度の XYZ と、質量、運動エネルギー、弾性エネルギー。</summary>
    private const int PerBody = 4 * 3 + 3;

    private readonly TextWriter writer;
    private readonly Scene scene;
    private readonly ImmutableArray<Guid> bodies;

    /// <param name="scene">時刻0のシーン。</param>
    /// <param name="first">初めの状態。どのオブジェクトの列を作るかを決める。今は無く、後で現れる物の列も作る。</param>
    public SeriesWriter(TextWriter writer, Scene scene, WorldView? first, bool english)
    {
        (this.writer, this.scene) = (writer, scene);
        bodies = first is null ? [] : [.. scene.Nodes.Keys.Where(id => first.Bodies.ContainsKey(id) || first.Absent.Contains(id)).OrderBy(id => scene.Nodes[id].Name, StringComparer.Ordinal).ThenBy(id => id)];
        string Head(string ja, string en, string unit) => (english ? en : ja) + (unit.Length > 0 ? $" [{unit}]" : "");
        var heads = new List<string> { Head("時刻", "Time", "s") };
        if (first is not null)
            heads.AddRange(totals.Select(t => Head(t.Ja, t.En, t.Unit)));
        foreach (var id in bodies)
        {
            var owner = $"{scene.Nodes[id].Name} ({id}) ";
            void Vector(string ja, string en, string unit) => heads.AddRange("XYZ".Select(axis => owner + Head($"{ja} {axis}", $"{en} {axis}", unit)));
            Vector("位置", "position", "m");
            Vector("回転", "rotation", "deg");
            Vector("速度", "velocity", "m/s");
            Vector("角速度", "angular velocity", "rad/s");
            heads.AddRange([owner + Head("質量", "mass", "kg"), owner + Head("運動エネルギー", "kinetic energy", "J"), owner + Head("弾性エネルギー", "elastic energy", "J")]);
        }
        Line(heads.Select(h => $"\"{h.Replace("\"", "\"\"")}\""));
    }

    /// <summary>UTF-8 の印を付けて開く。印が無いと、表計算ソフトで日本語が崩れるため。</summary>
    public static SeriesWriter Create(string path, Scene scene, WorldView? first, bool english) => new(new StreamWriter(path, false, new UTF8Encoding(true)), scene, first, english);

    public void Add(SeriesRow row)
    {
        var values = new List<double?> { row.Time };
        if (row.World is { } world)
        {
            values.AddRange(totals.Select(t => (double?)t.Value(world.Total)));
            foreach (var id in bodies)
            {
                // その時刻に無い物の欄は、空にする。
                if (!world.Bodies.TryGetValue(id, out var b))
                {
                    values.AddRange(Enumerable.Repeat<double?>(null, PerBody));
                    continue;
                }
                var pose = world.Poses.TryGetValue(id, out var p) ? p : world.Place(scene).WorldPose(id);
                foreach (var v in new[] { pose.Position, pose.Rotation.ToEuler() * (180 / Math.PI), b.Velocity, b.AngularVelocity })
                    values.AddRange(new double?[] { v.X, v.Y, v.Z });
                values.AddRange(new double?[] { b.Mass, b.KineticEnergy, b.ElasticEnergy });
            }
        }
        Line(values.Select(v => v?.ToString("R", CultureInfo.InvariantCulture) ?? ""));
    }

    private void Line(IEnumerable<string> cells)
    {
        writer.Write(string.Join(',', cells));
        writer.Write("\r\n");
    }

    public void Dispose() => writer.Dispose();
}
