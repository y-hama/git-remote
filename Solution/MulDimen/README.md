# MulDimen

多次元時空のビジュアライザー（準備中）。今は文書とビルドの土台だけで、動くアプリはまだありません。

- 要件・設計: [docs/Project.md](docs/Project.md)
- 進捗: [docs/plan/board.md](docs/plan/board.md)
- 開発の進め方: [docs/plan/README.md](docs/plan/README.md)

## 前提ソフト

- .NET 10 SDK

## ビルドとテスト

Windows は `build.bat`、Linux は `scripts/build.sh` でビルドします。起動用のコマンドは M0 で作ります。

```bash
dotnet test MulDimen.slnx -c Release -m:1
```
