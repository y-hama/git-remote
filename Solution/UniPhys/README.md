# UniPhys

統合物理シミュレータ（開発中）。現在は M0（基盤）の実装段階で、画面はまだありません。

- 要件・設計: [docs/Project.md](docs/Project.md)
- 進捗: [docs/plan/board.md](docs/plan/board.md)
- 開発の進め方: [docs/plan/README.md](docs/plan/README.md)

## 前提ソフト

- .NET 10 SDK
- FFmpeg（録画機能で使用。M2 以降）
- GPU を使う場合は、そのドライバ

## ビルドとテスト

```bash
dotnet build UniPhys.slnx
dotnet test UniPhys.slnx
```
