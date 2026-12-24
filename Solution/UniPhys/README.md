# UniPhys

統合物理シミュレータ（開発中）。現在は M0（基盤）で、オブジェクトの配置・編集・カメラ操作ができます。物理の計算はまだありません。

- 要件・設計: [docs/Project.md](docs/Project.md)
- 進捗: [docs/plan/board.md](docs/plan/board.md)
- 開発の進め方: [docs/plan/README.md](docs/plan/README.md)

## 前提ソフト

- .NET 10 SDK
- FFmpeg（録画機能で使用。M2 以降）
- GPU を使う場合は、そのドライバ

## 起動

ビルドと起動は別のコマンドです。初めて使う時と、新しい版を取り込んだ後は、先にビルドします。

| 用途 | Windows（ダブルクリックでも動く） | Linux |
| --- | --- | --- |
| ビルドだけ | `build.bat` | `scripts/build.sh` |
| 起動だけ | `run.bat` | `scripts/run.sh` |
| デモの速さを測る（画面は開かない） | `run.bat -Speed` | `scripts/run.sh --speed` |
| 同じデモをたくさん並べた時の速さを測る（画面は開かない） | `run.bat -Many` | `scripts/run.sh --many` |

一度もビルドしていない時は、起動せずに知らせます。ビルドの後にソースが変わっている時も知らせ、Enter を押すと前回ビルドしたまま起動します。ビルドは、UniPhys の画面を閉じてから行ってください。

画面は、専用のウィンドウ（Edge または Chrome のアプリ表示）で開きます。画面を閉じると、計算もコンソールも終わります。未保存の変更がある時は、閉じる前に確認が出ます。

```bat
build.bat
run.bat scenes\m0-basic.uniphys.json
```

```bash
# Linux
scripts/build.sh
scripts/run.sh scenes/m0-basic.uniphys.json
```

シーンを省くと、空のシーンで始まります。シーンファイルを `run.bat` にドラッグ＆ドロップしても開けます。GPU を使わない場合は `-Cpu`（Linux は `UNIPHYS_CPU=1`）を付けます。

## デモシーン

| ファイル | 内容 |
| --- | --- |
| `scenes/m0-basic.uniphys.json` | 基本形状、グループ、注視カメラ、照明の配置例 |
| `scenes/m1-rigid.uniphys.json` | 鋼球の衝突と、「一体」グループのダンベルの回転。剛体だけなので、CPU でも実時間で動く |
| `scenes/m1-unified.uniphys.json` | 同じ形の棒を2本並べ、端に鋼球を当てる。「一体」の棒は全体が回り、一体でない棒は当たった部品だけが飛ぶ |
| `scenes/m1-rubber.uniphys.json` | 中心を少し外したゴム球の衝突。CPU では1秒に数ステップの、ごく遅いスロー再生になる |
| `scenes/m2-blocks.uniphys.json` | 積み木に鉄球を当てて崩す（重力、摩擦、反発） |
| `scenes/m2-pendulum.uniphys.json` | 5つ並んだ振り子。端の球が当たると、反対側の1つが上がる |
| `scenes/m2-joints.uniphys.json` | 関節でつないだ人形、モーターで走る車、重りの付いた鎖 |
| `scenes/m2-car.uniphys.json` | 白一色のシンプルな車。再生し、車をクリックして選んで、矢印キー（前後、左右）とスペースキー（ブレーキ）で操作する。前後のカメラの映像が右下に並ぶ |
| `scenes/m2-quadruped.uniphys.json` | 白一色のシンプルな四足歩行ロボット。車と同じ操作で、歩いて向きを変える。頭のカメラの映像が右下に出る |
| `scenes/m2-mannequin.uniphys.json` | 人の関節の可動範囲を持つ、白一色のシンプルなマネキン。関節を選び、再生中に「目指す角度」を変えると動く。左右の目の映像が右下に並ぶ |
| `scenes/m2-lights.uniphys.json` | 形のまま光る照明（天井の板、輪、球）と、縁のぼけた影 |
| `scenes/m2-indirect.uniphys.json` | 跳ね返った光（間接光）。白い箱と球に、赤と緑の壁の色が映る |
| `scenes/m2-slope.uniphys.json` | 斜面を滑る箱、転がる球・円柱・輪、摩擦で止まる箱 |
| `scenes/m2-planets.uniphys.json` | 水星から火星までの軌道。1秒で約1か月進む。球の大きさだけ広げてある |
| `scenes/m2-asteroids.uniphys.json` | 止まっていた小惑星が、互いの引力で近づいてぶつかる。2つは弾性体、1つは剛体。1秒で10分進む |
| `scenes/m2-attraction.uniphys.json` | 同じ質量の弾性体の組と剛体の組が、互いの引力で同じように近づいてぶつかる |
| `scenes/m2-rubber.uniphys.json` | 弾むゴム球、柔らかい台に落ちる鉄球、摩擦で止まるゴムの箱。10分の1のスロー |
| `scenes/m2-auto.uniphys.json` | 鉄、木、柔らかいゴムの球を落とす。剛体と弾性体が自動で選ばれる。10分の1のスロー |
| `scenes/m2-water.uniphys.json` | 崩れる水の柱が、木の箱を押し流す。10分の1のスロー |
| `scenes/m3-argon.uniphys.json`、`m3-salt`、`m3-mixture` | 原子の集まり（アルゴン、塩など） |
| `scenes/m3-slits.uniphys.json`、`m3-tunnel`、`m3-vortex` | 物質の波（2つのすき間、壁のすり抜け、回る凝縮体の渦） |
| `scenes/m4-heat.uniphys.json` | 熱い鉄板に載せた銅、鉄、ガラスの温まり方 |
| `scenes/m4-rubber.uniphys.json` | 床を滑るゴムの箱と、摩擦の熱でできる跡 |
| `scenes/m4-convection.uniphys.json` | 温まって昇る水 |
| `scenes/m4-lava.uniphys.json` | 長さ 60 cm の岩の溝を流れ下り、冷えて粘る溶岩。熱で光る |
| `scenes/m4-melting.uniphys.json` | 融けるガリウム |
| `scenes/m4-gas.uniphys.json` | 気体を閉じ込めた筒の上で揺れるおもり |
| `scenes/m5-magnet.uniphys.json` | 銅の輪の中を、ゆっくり落ちる磁石 |
| `scenes/m5-charges.uniphys.json` | 帯電したゴムの玉と剛体の玉が、電気の力で引き合い、退け合う |
| `scenes/m5-cyclotron.uniphys.json` | 磁場の中で円を描く電子 |
| `scenes/m5-antenna.uniphys.json` | アンテナから出て、2つのすき間を抜ける電波 |
| `scenes/m5-beam.uniphys.json` | アンテナを並べて、電波の向きを変える |
| `scenes/m5-vortex.uniphys.json`、`m5-shear`、`m5-blast` | 磁場を持つ気体（渦のぶつかり合い、すれ違う流れ、磁力線に沿って伸びる爆発）。磁力線も見える |
| `scenes/m6-train.uniphys.json` | 光速の半分で走る列車。光の遅れ、縮み、色の変化が見える |
| `scenes/m6-twins.uniphys.json` | 双子のパラドックス。ロケットの窓からの眺めも選べる |
| `scenes/m6-billiards.uniphys.json` | 光速の 0.9 倍の球のビリヤード |
| `scenes/m6-jet.uniphys.json` | 銀河の中心から、光に近い速さで数千光年伸びるガスの噴流（電波の強さで色を付ける） |
| `scenes/m7-binary.uniphys.json` | 回り合う2つの中性子星。軌道の向きが回り、花びらの模様を描く |
| `scenes/m7-merger.uniphys.json` | 重力波を出して、渦を描きながら近づく中性子星 |
| `scenes/m7-lens.uniphys.json` | 中性子星の重力で曲がる光。後ろの模様がゆがみ、小さな星が弧に見える |
| `scenes/m8-blackhole.uniphys.json` | ブラックホールと、厚みのある降着円盤。本物の星空と天の川が、影のまわりで弧に曲がる |
| `scenes/m8-jet.uniphys.json` | 回るブラックホールが磁力線をねじり、両極から噴き出すジェット（計算した流れが出す電波） |
| `scenes/m8-orbits.uniphys.json` | ブラックホールのまわりを回る球と、落ちていく球 |
| `scenes/m8-gas.uniphys.json` | M87 の中心のブラックホールのまわりで乱れる気体と、その電波 |
| `scenes/m8-galaxies.uniphys.json` | 2つの銀河がぶつかり、星の尾を引きながら1つになる。1秒で 3000 万年 |
| `scenes/m8-cluster.uniphys.json` | 2つの星団が引き合い、すり抜けながら混ざる。1秒で 100 万年 |
| `scenes/m8-web.uniphys.json` | 宇宙の一部で、物質が引き合い、銀河の集まりと網目模様ができる。1秒で 10 億年 |
| `scenes/m8-expansion.uniphys.json` | 同じ宇宙が、始まりの頃から 16 倍に広がる様子 |
| `scenes/m9-merger.uniphys.json` | 回り合う2つのブラックホールが1つになり、重力波が渦を描いて広がる |
| `scenes/m9-headon.uniphys.json` | 止まって始まる2つのブラックホールが、引き合って正面からぶつかる |
| `scenes/m9-shadows.uniphys.json` | 回り合う2つのブラックホールの本当の見え方。黒い影のまわりで星空がゆがみ、影が1つになる |
| `scenes/m9-star.uniphys.json` | 太陽の 1.4 倍の重さで半径 14 km の中性子星が、膨らんだり縮んだりする |
| `scenes/m9-collapse.uniphys.json` | 重すぎる中性子星がつぶれて、ブラックホールになる |
| `scenes/m9-starpair.uniphys.json` | 2つの中性子星が回りながら近づいてぶつかり、渦の腕を伸ばして1つになり、ブラックホールになる |
| `scenes/m9-starhole.uniphys.json` | 2つの中性子星が正面からぶつかり、つぶれてブラックホールになる |
| `scenes/m9-tide.uniphys.json` | 太陽と同じ星が、天の川の中心くらいの重さのブラックホールに近づき、引き裂かれて細い筋になる |
| `scenes/m9-starcrash.uniphys.json` | 大きさの違う2つの星がぶつかり、気体を飛ばしながら1つになる |

## ビルドとテスト

```bash
dotnet build UniPhys.slnx
dotnet test UniPhys.slnx
```

画面のテスト（`UniPhys.Frontend.E2E`）には Chromium が必要です。初回だけ `pwsh tests/UniPhys.Frontend.E2E/bin/Debug/net10.0/playwright.ps1 install chromium` を実行します。
