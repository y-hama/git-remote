# Monaco Editor（コードのエディタ）

[monaco-editor](https://github.com/microsoft/monaco-editor) 0.58.0（MIT）を、C# だけに絞って esbuild 0.28.2 でまとめたもの。ネットにつながらない PC でも動くよう、同梱する。

作り直す時は、空のフォルダで `npm i monaco-editor@0.58.0 esbuild@0.28.2` の後、次の `entry.js` を置く。

```js
import 'monaco-editor/editor/contrib/semanticTokens/browser/documentSemanticTokens.js';
import 'monaco-editor/features/register.all.js';
import 'monaco-editor/languages/definitions/csharp/register.js';
export * from 'monaco-editor/editor/editor.api.js';
```

```sh
npx esbuild entry.js --bundle --minify --format=esm --outfile=out/monaco.js --loader:.ttf=file --asset-names=codicon --legal-comments=eof
npx esbuild node_modules/monaco-editor/esm/vs/editor/editor.worker.js --bundle --minify --format=esm --outfile=out/editor.worker.js
```
