# Environment3D 事前検証 (実現性の評価)

- 対象: `requirements.md` v1.0 の範囲
- 作成日: 2026-12-16
- 方法: 公開資料の調査と、性能・メモリの机上見積もり。**実機計測はしていない** (段階 1〜2 で計測して確認する)

判定の凡例: **○ 実現可能** / **△ 条件付きで実現可能** (規模・方法に制約あり) / **× 要件のままでは困難** (要件の見直しか代替手段が必要)

---

## 1. 結論の要約
| 判定 | 項目 |
|---|---|
| × | **一般相対論的レイトレースをリアルタイム・倍精度・FullHD で行うこと** (FR-04 × FR-07 × §2.1)。計算量が 60fps の 10〜40 倍 |
| × | **ブラックホール連星を 64³ の一様格子で計算すること** (NFR-06)。ブラックホールを分解できる細かさにならない。メッシュ細分化が必須 |
| △ | 倍精度でのリアルタイム物理演算全般 (FR-01)。扱える規模は単精度の数分の一〜数十分の一 |
| △ | 高解像度出力時の初期条件からの再計算 (FR-06)。実行時間が長いシーンでは再計算に数時間以上かかりうる |
| △ | 数値相対論のリアルタイム表示 (§4.1)。粗い解像度・メッシュ細分化付きなら可能 |
| △ | SPH 100 万粒子 (NFR-06)。倍精度だと 1 フレーム 1 ステップ程度で、物理時間の進みは遅くなる |
| △ | ILGPU の倍精度エミュレーション (double-float) の精度保証。コンパイラの最適化の扱いが未確認 |
| ○ | その他 (UI、一時停止/再開/リセット、解像度切替、JSON 保存、CSV/画像出力、精度監視、CPU フォールバック、テスト分担、画像転送) |

---

## 2. 前提とした数値
| 項目 | 値 | 根拠 |
|---|---|---|
| RTX 4070 SUPER 単精度性能 | 約 35.5 TFLOPS | [TechSpot](https://www.techspot.com/specs/gpu/289555-nvidia-geforce-rtx-4070-super.html) |
| 同 倍精度性能 | 約 0.55〜0.6 TFLOPS (単精度の 1/64) | [flopper.io spec sheet](https://flopper.io/gpu/nvidia-geforce-rtx-4070-super-12gb/spec-sheet.pdf)。Ada 世代の一般向け GPU の比率 1/64 と一致 |
| 同 メモリ | 12GB GDDR6X、504 GB/s | [TechSpot](https://www.techspot.com/products/gpu/nvidia-geforce-rtx-4070-super.289555/) |
| double-float の速さ | 倍精度が弱い GPU ではネイティブ倍精度の約 3.4 倍 (RTX 6000 Blackwell での測定) | [arXiv 2611.09651](https://arxiv.org/pdf/2611.09651) |
| double-float の精度 | 有効数字約 14 桁 (倍精度は約 16 桁)。指数の範囲は単精度のまま | [NVIDIA cuEST docs](https://docs.nvidia.com/cuda/cuest/scalar_emulation.html)、[NVIDIA CCCL fpmp](https://nvidia.github.io/cccl/unstable/libcudacxx/extended_api/fp/fpmp.html) |
| 1 フレームの時間 (60fps) | 16.7 ms | — |
| 60fps 1 フレームで使える倍精度演算 | 約 9×10⁹ 回 (理論値の 100% を仮定。実効は 30〜60% 程度) | 0.55 TFLOPS × 16.7 ms |

**重要な性質**: 格子計算や SPH のように**メモリ転送で速度が決まる処理**は、倍精度にしても遅くなるのはデータ量の分 (約 2 倍) で済む。
直接総和の多体計算やレイトレースのように**演算で速度が決まる処理**は、倍精度で最大 64 倍遅くなる。

---

## 3. 技術構成の実現性
| 項目 | 判定 | 根拠・所見 |
|---|---|---|
| C# + ILGPU で CUDA / CPU を切替 (Q-01, Q-02) | ○ | ILGPU は CPU・CUDA・OpenCL のアクセラレータを同じコードで作成できる ([ILGPU 解説](https://naskio.github.io/jekyll-folder-example/Docs/Inside-ILGPU))。CPU アクセラレータは Linux でも動くため開発環境でテストできる |
| ILGPU での倍精度 | ○ | CUDA では double がそのまま使える。OpenCL は機器が `cl_khr_fp64` に対応している場合のみ ([Intel コミュニティ](https://community.intel.com/t5/GPU-Compute-Software/Double-precision-floating-point-on-Iris-Xe-MAX/m-p/1397771))。本件は CUDA を使うので問題なし |
| ILGPU での double-float | △ | double-float は「足し算の丸め誤差を別の変数で拾う」計算で、コンパイラが式を組み替えたり積和演算 (FMA) にまとめたりすると精度が落ちる ([NVIDIA フォーラム](https://forums.developer.nvidia.com/t/fma-precision-issue/19858.md)、[Numba fast math](https://numba.readthedocs.io/en/0.54.0/cuda/fastmath.html))。ILGPU が高速演算モードで何を変えるかは今回の調査で確認できなかった。**段階 1 でテストして確認する** |
| ILGPU からハードウェアのレイトレース機能 (RT コア) を使う | × | ILGPU は汎用計算 (CUDA の計算カーネル) のみで、RT コア (OptiX / DirectX Raytracing) は使えない。またRT コアは単精度専用。**レイトレースはすべてソフトウェア (計算カーネル) で行う前提になる** |
| フロント: TypeScript + React を WebView2 で表示 (Q-04) | ○ | 一般的な構成。Unity のようなドッキング型の画面も Web 用の部品で作れる |
| 画像転送: 共有メモリ (Q-06) | ○ | WebView2 に共有メモリを JavaScript の ArrayBuffer として渡す公式の仕組みがある (`CreateSharedBuffer` / `PostSharedBufferToScript`、2GB 未満) ([Microsoft Learn](https://learn.microsoft.com/en-us/dotnet/api/microsoft.web.webview2.core.corewebview2.postsharedbuffertoscript)、[CoreWebView2SharedBuffer](https://learn.microsoft.com/en-us/dotnet/api/microsoft.web.webview2.core.corewebview2sharedbuffer))。FullHD の画像 (約 8MB) を 60fps で送っても約 0.5GB/s で余裕がある |
| 画像転送の構成上の注意 | △ | 共有メモリを作れるのは **WebView2 を表示しているアプリ (ホスト)** 側。バックエンドを別プロセスにする場合はホスト経由で 1 回余分にコピーが入る。推奨: **C# のホストアプリ (WebView2 を表示) とバックエンドを同じプロセスに置く**か、別プロセス間は名前付き共有メモリでホストに渡す |
| GPU → CPU の画像コピー | ○ | FullHD で 8MB。PCIe 4.0 で 1ms 未満 |
| テスト分担 (NFR-04) | ○ | .NET・ILGPU (CPU)・Node.js・Playwright は Linux で動く。WebView2・CUDA・Windows の共有メモリは Windows 実機で確認 |

---

## 4. 性能の見積もり (60fps、倍精度)
見積もりは「演算回数 ÷ 実効性能 (理論値の 50%)」。double-float は倍精度の 3 倍速と仮定。

| 処理 | 規模 | 1 ステップの演算量 | 倍精度での時間 | 判定 |
|---|---|---|---|---|
| 剛体・接触 (XPBD) | 1,000 個 | 〜10⁶ | 1ms 未満 | ○ |
| 多体系 (直接総和) | N 体 | 約 20 N² | N=10,000 で 7ms | △ リアルタイムで約 1 万体まで。それ以上は Barnes-Hut 法等で O(N log N) にする |
| 荷電粒子 (クーロン力) | 同上 | 同上 | 同上 | △ 同上 |
| SPH 流体 | 100 万粒子 | 約 10¹⁰ (近傍 50 個) | 約 35ms (double-float で約 12ms) | △ 1 フレーム 1 ステップ程度。SPH は時間刻みが小さいので、画面上の時間の進みは実時間より遅くなる。メモリは約 200MB で問題なし |
| 電磁場 (Yee 格子) | 128³ | 約 10⁸ | 1ms 未満 | ○ |
| 数値相対論 (CCZ4) | 64³ | 約 5×10⁹ (RK4、格子点あたり数千回の演算 ([LSU 資料](https://www.ece.lsu.edu/koppel/pubs/SPR360_2013_08_07.pdf))) | 約 20ms (double-float で約 7ms) | △ 計算自体は 1 フレームに収まる。ただし下記の解像度の問題がある |
| 数値相対論 | 128³ | 約 4×10¹⁰ | 約 150ms | × リアルタイム不可 (6fps 程度)。メモリは約 2.5GB で可 |
| 数値相対論 | 256³ | — | — | × メモリ約 20GB で 12GB に入らない |

### 4.1 数値相対論の解像度の問題 (×)
ブラックホール連星 (質量 M) を計算するには、ブラックホールの近くで格子間隔を M/20〜M/50 程度、
重力波を捉えるには計算領域を数百 M 程度にする必要がある。一様格子 64³ ではどちらも満たせない。
研究用のコードは**メッシュ細分化** (ブラックホールの近くだけ格子を細かくする) を使っている
([Dendro-GR / 多 GPU BSSN](https://par.nsf.gov/servlets/purl/10426126)、[GRACE](https://arxiv.org/pdf/2607.09854))。
- 対応案: 固定メッシュ細分化 (入れ子の格子を数段) を要件に加える。64³ × 6〜8 段で格子点は約 200 万、倍精度で 1 ステップ約 100ms 規模。**リアルタイム (60fps) ではなく、数 fps〜十数 fps の「準リアルタイム」**になる見込み。
- 合体までに必要な物理時間 (約 1000 M) をこの速度で進めると、数分〜数十分かかる。

### 4.2 レイトレースの計算量 (×)
相対論的レイトレースは、1 本の光線につき測地線を数百〜数千ステップ積分する (1 ステップ数百回の演算)。
1 本あたり約 2×10⁵ 回の演算と仮定すると:

| 解像度 | 光線の数 | 倍精度での時間 | double-float | 単精度 |
|---|---|---|---|---|
| 960×540 | 52 万 | 約 0.4 秒 | 約 0.13 秒 | 約 6ms |
| FullHD | 207 万 | 約 1.5 秒 | 約 0.5 秒 | 約 25ms |
| 8K (出力時) | 3,300 万 | 約 24 秒 | — | — |

- **リアルタイムで倍精度のレイトレースは、低解像度でも 60fps に届かない** (必要な速さの 8〜90 倍)。
- 公開されている GPU のブラックホール描画ツールは単精度で動かしているものが多い ([GRay](https://arxiv.org/pdf/1303.5057): 単精度で 1 光子 1 ステップ約 1ns、[Odyssey](https://arxiv.org/abs/1601.02063v2))。
- 8K の高解像度出力 (非リアルタイム) は倍精度で数十秒〜数分。○。数値相対論で計算した時空の上では補間が加わり数分〜十数分。

対応案 (いずれかを要件に加える必要がある):
1. **固定時空 (シュワルツシルト・カー) は、光線の曲がり方を倍精度で事前計算した表を使う**。シュワルツシルトは対称性から表が小さく (2 次元)、リアルタイムでも倍精度の結果を使える。カーは表が 4 次元になり大きいが可能
2. **リアルタイムの描画のみ単精度を認める** (物理演算は倍精度のまま)。§2.1 は「物理演算」を倍精度としているので、描画を区別すれば要件の範囲内で解決できる
3. リアルタイムの描画解像度・積分ステップ数を自動で下げる (Q-33 の延長)。ただし 960×540 でも足りない

### 4.3 高解像度出力時の再計算 (△)
初期条件から倍精度・高解像度で計算し直すため、再計算の時間は概ね
「実行した時間 × (解像度の倍率)⁴」 (3 次元の格子 + 時間刻みも細かくなるため) になる。
例: 10 分間実行したシーンを 2 倍の解像度で再計算すると約 160 分。
- 対応案: 再計算の倍率を選べるようにし、所要時間の見込みを事前に表示する。途中の状態 (チェックポイント) を定期保存し、そこから再計算できるようにする。
- 再現性: GPU の並列の足し算は順序が毎回変わり結果がわずかに変わる。同じ操作履歴から同じ結果を出すには、足し算の順序を固定する処理が必要 (速度は少し落ちる)。

---

## 5. 機能要件ごとの判定
| ID | 要件 | 判定 | 所見 |
|---|---|---|---|
| FR-01 | 精密なリアルタイム物理演算 | △ | 倍精度で実現可能。規模は §4 の範囲 |
| FR-02 | 接触・反発・引き伸ばし・変形 | ○ | XPBD は計算量が小さく、倍精度でもリアルタイム可能 |
| FR-03 | 物理分野 (古典〜場の理論・統計力学) | △ | 数値相対論のみ §4.1 の制約 |
| FR-04 | 相対論的レイトレース | × → △ | §4.2 の対応案のいずれかが必要 |
| FR-05 | 一時停止・再開・リセット | ○ | 初期条件と操作履歴を保持する設計 (§5.1 の要件) と一致 |
| FR-06 | 高解像度出力 (FullHD〜8K、倍精度) | △ | 描画は数十秒〜数分。再計算は §4.3 の時間がかかる |
| FR-07 | 解像度可変・ウィンドウ追従 | ○ | 描画解像度と表示サイズを分けて拡大縮小表示 |
| FR-08 | Unity 風の画面 | ○ | Web の UI 部品で構成可能 |
| FR-09 | 精度の監視・警告 | ○ | 保存量の計算は本体の計算より軽い |
| FR-10〜13 | JSON 保存、CSV/画像出力、スナップショット、日本語 UI | ○ | 一般的な技術で実現可能 |

## 6. 非機能要件ごとの判定
| ID | 要件 | 判定 | 所見 |
|---|---|---|---|
| NFR-01 | テスト容易性 | ○ | §3 |
| NFR-02 | 拡張性 | ○ | 設計で対応 |
| NFR-03 | 60fps | △ | 小〜中規模のシーンのみ。大規模では Q-33 の方針で規模が自動で下がる |
| NFR-04 | テスト分担 | ○ | §3 |
| NFR-05 | 規模はシーンごと | ○ | — |
| NFR-06 | 代表シーン | △ | 剛体 1,000 個 ○ / SPH 100 万 △ / 格子 128³ ○ / ブラックホール連星 64³ × (メッシュ細分化が必要) |

---

## 7. 要件への反映が必要な事項 (提案)
| ID | 内容 | 推奨 |
|---|---|---|
| P-01 (反映済み: 要件 v1.1) | リアルタイムの相対論的レイトレースの精度 | 対応案 1 と 2 の併用: 固定時空は倍精度の事前計算表、数値相対論の時空はリアルタイム描画のみ単精度。高解像度出力はすべて倍精度 |
| P-02 | 数値相対論の格子 | 固定メッシュ細分化を要件に加える。リアルタイムではなく準リアルタイム (数〜十数 fps) と位置付ける |
| P-03 | 代表シーンの数値相対論 | 「64³ 一様格子」を「64³ × 数段の入れ子格子」に変更 |
| P-04 | 高解像度出力の再計算 | 解像度倍率の選択、所要時間の事前表示、チェックポイントからの再計算を加える |
| P-05 | 再現性 | 同じ操作履歴から同じ結果を出すため、並列の足し算の順序を固定する (決定的な計算) |
| P-06 | 多体系の規模 | 直接総和はリアルタイムで約 1 万体まで。それ以上は近似計算法 (Barnes-Hut 等) を使う |
| P-07 | 段階 1 での実機確認 | (a) ILGPU での double-float の精度、(b) RTX 4070 SUPER の倍精度の実効性能、(c) WebView2 共有メモリでの 60fps 表示 を最初に計測する |

## 8. 参考資料
- [TechSpot: RTX 4070 SUPER specs](https://www.techspot.com/specs/gpu/289555-nvidia-geforce-rtx-4070-super.html)
- [flopper.io: RTX 4070 SUPER spec sheet](https://flopper.io/gpu/nvidia-geforce-rtx-4070-super-12gb/spec-sheet.pdf)
- [arXiv 2611.09651: FP32/FP64 の同時利用と混合精度](https://arxiv.org/pdf/2611.09651)
- [NVIDIA cuEST: Scalar Emulation](https://docs.nvidia.com/cuda/cuest/scalar_emulation.html)
- [NVIDIA CCCL: fpmp (float の組による演算)](https://nvidia.github.io/cccl/unstable/libcudacxx/extended_api/fp/fpmp.html)
- [NVIDIA フォーラム: FMA と精度](https://forums.developer.nvidia.com/t/fma-precision-issue/19858.md)
- [Numba: CUDA fast math](https://numba.readthedocs.io/en/0.54.0/cuda/fastmath.html)
- [ILGPU の内部解説 (非公式ミラー)](https://naskio.github.io/jekyll-folder-example/Docs/Inside-ILGPU)
- [Intel コミュニティ: OpenCL の倍精度対応](https://community.intel.com/t5/GPU-Compute-Software/Double-precision-floating-point-on-Iris-Xe-MAX/m-p/1397771)
- [Microsoft Learn: PostSharedBufferToScript](https://learn.microsoft.com/en-us/dotnet/api/microsoft.web.webview2.core.corewebview2.postsharedbuffertoscript)
- [Microsoft Learn: CoreWebView2SharedBuffer](https://learn.microsoft.com/en-us/dotnet/api/microsoft.web.webview2.core.corewebview2sharedbuffer)
- [LSU: BSSN の格子点あたり演算量](https://www.ece.lsu.edu/koppel/pubs/SPR360_2013_08_07.pdf)
- [Dendro-GR: 多 GPU・適応格子の BSSN](https://par.nsf.gov/servlets/purl/10426126)
- [GRACE: GPU 数値相対論フレームワーク](https://arxiv.org/pdf/2607.09854)
- [GRay: GPU 相対論的レイトレース](https://arxiv.org/pdf/1303.5057)
- [Odyssey: カー時空の GPU レイトレース](https://arxiv.org/abs/1601.02063v2)
