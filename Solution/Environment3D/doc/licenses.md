# 使用している外部ライブラリとライセンス

S01-T01 時点。依存を追加したらこの表に追記する。

| ライブラリ | 用途 | ライセンス |
|---|---|---|
| ILGPU 1.5.3 | GPU 計算 (CUDA / CPU) | University of Illinois/NCSA Open Source License |
| Microsoft.Web.WebView2 | Windows ホストの画面 | Microsoft の WebView2 SDK ライセンス (BSD 系、再配布可) |
| StbImageWriteSharp | PNG 書き出し | MIT / Public Domain |
| BenchmarkDotNet | 性能計測 | MIT |
| xUnit, xunit.runner.visualstudio, Microsoft.NET.Test.Sdk | テスト | Apache 2.0 / MIT |
| dockview-core 8.11.1 | パネルのドッキング (`wwwroot/vendor` に同梱) | MIT |
| uPlot 1.6.32 | 監視量のグラフ (`wwwroot/vendor` に同梱) | MIT |
| Microsoft.AspNetCore.Components.CustomElements | Razor 部品をカスタム要素にする (JS を `wwwroot/vendor/blazor-custom-elements.js` に同梱) | MIT |
| blazor.server.js (Microsoft.AspNetCore.App.Internal.Assets 10.0.16 由来) | Blazor Server のクライアント JS。`Env3D.UI/wwwroot/framework` に同梱。**.NET ランタイムを更新したら差し替える** | MIT |
| Playwright | 画面操作のテスト | Apache 2.0 |
| CIE 1931 2° 等色関数 (assets/cie1931_2deg_5nm.csv) | 黒体の色 (設計 04 §10)。CIE の標準データを colour-science 0.4.7 経由で 5nm 間隔に抜き出したもの (ライブラリ自体は組み込まない) | CIE の公開標準データ / colour-science は BSD-3-Clause |
| CIE 標準イルミナント D65 (assets/cie_d65_5nm.csv) | RGB をスペクトルにするときの白 (設計 04 §10)。CIE の標準データを colour-science 0.4.7 経由で 5nm 間隔に抜き出したもの | CIE の公開標準データ / colour-science は BSD-3-Clause |
