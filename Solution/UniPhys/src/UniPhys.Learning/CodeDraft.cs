using System.Globalization;
using System.Text;
using UniPhys.Core;
using UniPhys.Physics;

namespace UniPhys.Learning;

/// <summary>学ばせたいことの種類。</summary>
public enum DraftGoal { Advance, Stand }

/// <summary>
/// ユニットの体(関節と、つながる物)から、そのまま学習を始められるコードを作る。
/// 体の形を問わず、どの関節も角度(すべり関節は距離)で動かし、体の中心(最も重い物)の姿勢と速さを見せる。
/// </summary>
public static class CodeDraft
{
    /// <exception cref="UserCodeException">動かせる関節が無い。</exception>
    public static string Write(Scene unit, UnitNames names, DraftGoal goal, Func<string, Mesh?> meshes)
    {
        var joints = new List<(string Name, Trait Joint)>();
        for (var i = 0; i < names.Joints.Count; i++)
            if (unit.Nodes.GetValueOrDefault(names.JointIds[i]) is SceneObject o && o.Trait(TraitKeys.Joint) is { } joint && joint.Text("kind") is "hinge" or "slide")
                joints.Add((names.Joints[i], joint));
        if (joints.Count == 0)
            throw new UserCodeException("ひな形には、ちょうつがいかスライドの関節でつないだ体が要ります");

        // 質量は、囲む直方体と密度から大まかに見積もる。力の上限の初めの値にだけ使う。
        (double Mass, double Size) Weigh(Guid id)
        {
            double mass = 0, size = 0;
            foreach (var node in unit.Subtree(id).OfType<SceneObject>())
                if (node.Trait(TraitKeys.Shape) is not null && node.Trait(TraitKeys.Dynamics) is { } dynamics
                    && BodyShape.Of(node, unit.WorldPose(node.Id), meshes) is { } body)
                {
                    var side = body.Max - body.Min;
                    mass += side.X * side.Y * side.Z * dynamics.Real("density");
                    size = Math.Max(size, side.Length);
                }
            return (mass, size);
        }
        var linked = joints.SelectMany(j => new[] { j.Joint.Reference("first"), j.Joint.Reference("second") }).OfType<Guid>().Distinct()
            .Where(unit.Nodes.ContainsKey).ToList();
        var total = linked.Sum(id => Weigh(id).Mass);
        var root = names.BodyIds.Select((id, i) => (Id: id, Name: names.Bodies[i])).Where(b => linked.Contains(b.Id)).OrderByDescending(b => Weigh(b.Id).Mass).First();
        var gravity = unit.Gravity.Length;
        static double Round(double v) => v <= 0 ? 1 : Math.Round(v, Math.Max(0, 1 - (int)Math.Floor(Math.Log10(v))));
        static string F(double v) => v.ToString("0.####", CultureInfo.InvariantCulture) + "f";

        var actions = new StringBuilder();
        var seen = new StringBuilder();
        foreach (var (i, (name, joint)) in joints.Index())
        {
            // 力の上限は、体全体の重さを、動かす側の大きさの半分の腕で支えられる大きさにする。
            var child = joint.Reference("second") is { } second && unit.Nodes.ContainsKey(second) ? Weigh(second) : (0, 0.5);
            var slide = joint.Text("kind") == "slide";
            var most = Round(Math.Max(total * Math.Max(gravity, 1) * (slide ? 2 : child.Size / 2), 0.1));
            var range = slide ? Round(Math.Max(child.Size / 4, 0.01)) : 0.5;
            actions.Append(CultureInfo.InvariantCulture, $"    actions.Angle(\"{name}\", range: {F(range)}, maxTorque: {F(most)});\n");
            seen.Append(CultureInfo.InvariantCulture, $"    var j{i} = unit.Joint(\"{name}\");\n    observation.Add(j{i}.Angle, j{i}.Rate * 0.1f);\n");
        }
        // 歩く速さは、動物の歩き方と同じく、体の高さに見合う値(フルード数 v²/(g h) = 0.25)にする。速さの上限が無いと、
        // 小刻みに脚を震わせて滑るような、実物では使えない動きを覚える。
        var height = BodyShape.Of((SceneObject)unit.Nodes[root.Id], unit.WorldPose(root.Id), meshes) is { } shape ? Math.Max(shape.Center.Z, 0.05) : 0.5;
        var walk = Round(Math.Sqrt(0.25 * Math.Max(gravity, 1) * height));
        var reward = goal == DraftGoal.Advance
            ? $$"""
                  // 前(世界の X)へ、体に見合う速さで進むほど良い。速すぎても遅すぎても下がる。
                  var speed = {{F(walk)}};   // [m/s]
                  var ahead = body.Velocity.X / speed;
                  var forward = ahead < 1 ? ahead : 2 - ahead;
                  var aside = body.Velocity.Y / speed;
                  // 傾き、横ずれ、大きな力、急な動きは減らす。力と動きは、関節の数によらない大きさにする。
                  return forward + 0.5f * body.Up.Z - 0.5f * aside * aside
                      - 0.05f * unit.ActionEffort / unit.ActionCount - 0.05f * unit.ActionJerk / unit.ActionCount;
              """
            : """
                  // 始めの所で、傾かず、低くならずに立っているほど良い。大きな力と急な動きは減らす。
                  var x = body.Position.X - body.Start.X;
                  var y = body.Position.Y - body.Start.Y;
                  var sunk = body.Start.Z - body.Position.Z;
                  return body.Up.Z - 0.5f * (x * x + y * y) - sunk
                      - 0.05f * unit.ActionEffort / unit.ActionCount - 0.05f * unit.ActionJerk / unit.ActionCount;
              """;
        // 1行目は、学習結果や学んだ動きの名前になる。どの体が何を学んだかが分かる言葉にする。
        var whole = unit.Nodes[root.Id];
        while (whole.Parent is { } above && unit.Nodes.ContainsKey(above))
            whole = unit.Nodes[above];
        var title = goal == DraftGoal.Advance ? $"{whole.Name}が前へ進む（秒速 {walk.ToString(CultureInfo.InvariantCulture)} m）" : $"{whole.Name}が立ち続ける";
        return $$"""
            // {{title}}
            // 体に合わせて作ったひな形です。このまま実行して学習を始められます。数と式は、目的に合わせて直してください。
            // 体の中心は、最も重い「{{root.Name}}」とみなしています。力の上限は、形と密度から見積もった重さ({{Round(total).ToString(CultureInfo.InvariantCulture)}} kg)を支えられる大きさです。

            // ① 行動の定義: 角度(すべる関節は距離)の目標を、時刻0の値から ±range の中で選ぶ
            static void Actions(ActionSpace actions)
            {
            {{actions.ToString().TrimEnd('\n')}}
            }

            // ② 指示: 動かす時に人が与える目標(このひな形では使わない)
            static void Commands(CommandSpace commands)
            {
            }

            // ③ 初期状態: 関節の角度を少しばらつかせて始める
            static void Reset(TrialStart start)
            {
                start.Randomize("{{root.Name}}", jointAngle: 0.1f);
            }

            // ④ 画像処理: カメラは使わない
            static void See(Pixels image, ref Features features)
            {
            }

            // ⑤ 観測: 体の中心の傾きと動き、各関節の角度と速さ、前の行動
            static void Observe(Unit unit, ref Observation observation)
            {
                var body = unit.Body("{{root.Name}}");
                observation.Add(body.Down);
                observation.Add(body.Local(body.Velocity));
                var turning = body.Local(body.Angular);
                observation.Add(turning.X * 0.2f, turning.Y * 0.2f, turning.Z * 0.2f);
                observation.Add(body.Position.Z - body.Start.Z);
            {{seen.ToString().TrimEnd('\n')}}
                observation.AddLastActions(unit);
            }

            // ⑥ 報酬
            static float Reward(Unit unit)
            {
                var body = unit.Body("{{root.Name}}");
            {{reward}}
            }

            // ⑦ 打ち切り: 倒れるか、体の中心が半分の高さより下がったら、やり直す
            static bool Done(Unit unit)
            {
                var body = unit.Body("{{root.Name}}");
                return body.Up.Z < 0.5f || body.Position.Z < body.Start.Z * 0.5f;
            }
            """;
    }
}
