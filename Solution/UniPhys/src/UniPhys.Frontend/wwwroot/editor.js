// コードのエディタ（Monaco）。C# の解析はバックエンドが行い、ここは結果を画面の部品に渡すだけ。
const base = new URL('./monaco/', import.meta.url);
let loading;

function load() {
    return loading ??= (async () => {
        const link = document.createElement('link');
        link.rel = 'stylesheet';
        link.href = new URL('monaco.css', base);
        document.head.append(link);
        self.MonacoEnvironment = { getWorker: () => new Worker(new URL('editor.worker.js', base), { type: 'module' }) };
        const monaco = await import(new URL('monaco.js', base));
        setup(monaco);
        return monaco;
    })();
}

const types = ['struct', 'class', 'method', 'parameter', 'variable', 'property'];
const owners = new Map(); // モデル → .NET の呼び先

async function ask(model, kind, position, text) {
    const owner = owners.get(model);
    if (!owner) return null;
    const json = await owner.invokeMethodAsync('Assist', kind, model.getValue(), position ? model.getOffsetAt(position) : 0, text ?? '');
    return json ? JSON.parse(json) : null;
}

function range(monaco, model, r) {
    return monaco.Range.fromPositions(model.getPositionAt(r.start), model.getPositionAt(r.end));
}

const snippets = [
    ['for', 'for (var ${1:i} = 0; $1 < ${2:n}; $1++)\n{\n    $0\n}'],
    ['if', 'if (${1:条件})\n{\n    $0\n}'],
    ['else', 'else\n{\n    $0\n}'],
    ['while', 'while (${1:条件})\n{\n    $0\n}'],
    ['method', 'static float ${1:Name}(Unit u)\n{\n    $0\n}'],
];

function setup(monaco) {
    const kinds = monaco.languages.CompletionItemKind;
    const kindOf = { method: kinds.Method, field: kinds.Field, property: kinds.Property, variable: kinds.Variable, namespace: kinds.Module, struct: kinds.Struct, enum: kinds.Enum, class: kinds.Class, keyword: kinds.Keyword, name: kinds.Value };
    monaco.languages.registerCompletionItemProvider('csharp', {
        triggerCharacters: ['.', '"'],
        async provideCompletionItems(model, position) {
            const found = await ask(model, 'complete', position);
            if (!found) return { suggestions: [] };
            const at = range(monaco, model, found.replace);
            const suggestions = found.items.map(i => ({ label: i.label, kind: kindOf[i.kind], detail: i.detail, documentation: i.documentation, insertText: i.label, range: at }));
            const before = model.getLineContent(position.lineNumber).slice(0, at.startColumn - 1);
            if (/^\s*$/.test(before))
                for (const [label, body] of snippets)
                    suggestions.push({ label, kind: kinds.Snippet, detail: 'ひな形', insertText: body, insertTextRules: monaco.languages.CompletionItemInsertTextRule.InsertAsSnippet, range: at });
            return { suggestions };
        },
    });
    monaco.languages.registerSignatureHelpProvider('csharp', {
        signatureHelpTriggerCharacters: ['(', ','],
        signatureHelpRetriggerCharacters: [','],
        async provideSignatureHelp(model, position) {
            const found = await ask(model, 'signature', position);
            if (!found) return null;
            return {
                value: { activeSignature: found.activeSignature, activeParameter: found.activeParameter, signatures: found.signatures.map(s => ({ label: s.label, documentation: s.documentation, parameters: s.parameters.map(p => ({ label: p })) })) },
                dispose() { },
            };
        },
    });
    monaco.languages.registerHoverProvider('csharp', {
        async provideHover(model, position) {
            const found = await ask(model, 'hover', position);
            return found && { range: range(monaco, model, found.range), contents: [{ value: '```csharp\n' + found.code + '\n```' }, { value: found.documentation }] };
        },
    });
    monaco.languages.registerDefinitionProvider('csharp', {
        async provideDefinition(model, position) {
            const found = await ask(model, 'definition', position);
            return found && { uri: model.uri, range: range(monaco, model, found) };
        },
    });
    monaco.languages.registerRenameProvider('csharp', {
        async provideRenameEdits(model, position, newName) {
            const found = await ask(model, 'rename', position, newName);
            if (!found) return { edits: [], rejectReason: 'この名前は変えられません' };
            return { edits: found.map(r => ({ resource: model.uri, versionId: model.getVersionId(), textEdit: { range: range(monaco, model, r), text: newName } })) };
        },
    });
    const format = async model => {
        const text = await ask(model, 'format');
        return text == null ? [] : [{ range: model.getFullModelRange(), text }];
    };
    monaco.languages.registerDocumentFormattingEditProvider('csharp', { provideDocumentFormattingEdits: format });
    monaco.languages.registerDocumentSemanticTokensProvider('csharp', {
        getLegend: () => ({ tokenTypes: types, tokenModifiers: [] }),
        async provideDocumentSemanticTokens(model) {
            const found = await ask(model, 'tokens');
            const data = [];
            let line = 0, column = 0;
            for (let i = 0; found && i < found.length; i += 3) {
                const p = model.getPositionAt(found[i]);
                const l = p.lineNumber - 1, c = p.column - 1;
                data.push(l - line, l === line ? c - column : c, found[i + 1], found[i + 2], 0);
                [line, column] = [l, c];
            }
            return { data: new Uint32Array(data) };
        },
        releaseDocumentSemanticTokens() { },
    });
    // Visual Studio の暗い配色。
    monaco.editor.defineTheme('uniphys', {
        base: 'vs-dark', inherit: true, colors: { 'editor.background': '#1b1d20' },
        rules: [['struct', '86C691'], ['class', '4EC9B0'], ['method', 'DCDCAA'], ['parameter', '9CDCFE'], ['variable', '9CDCFE'], ['property', 'DADADA']]
            .map(([token, foreground]) => ({ token, foreground })),
    });
}

export async function create(element, owner, code, readOnly) {
    const monaco = await load();
    const model = monaco.editor.createModel(code, 'csharp');
    model.setEOL(monaco.editor.EndOfLineSequence.LF);
    owners.set(model, owner);
    const editor = monaco.editor.create(element, {
        model, theme: 'uniphys', readOnly, automaticLayout: true, fontSize: 13, tabSize: 4, insertSpaces: true,
        'semanticHighlighting.enabled': true, fixedOverflowWidgets: true, formatOnType: false, formatOnPaste: false,
        autoClosingBrackets: 'always', autoClosingQuotes: 'always', autoIndent: 'full', bracketPairColorization: { enabled: true },
        guides: { bracketPairs: true, indentation: true }, minimap: { enabled: false }, wordWrap: 'on', wrappingIndent: 'indent', stickyScroll: { enabled: true },
        quickSuggestions: { other: true, comments: false, strings: true }, suggest: { showWords: false }, wordBasedSuggestions: 'off',
    });

    let timer, sent = code, version = 0;
    const send = () => {
        const value = model.getValue();
        if (value === sent) return;
        sent = value;
        owner.invokeMethodAsync('Change', value);
    };
    const check = async () => {
        const mine = ++version;
        const found = await ask(model, 'check');
        if (mine !== version || model.isDisposed() || !found) return;
        monaco.editor.setModelMarkers(model, 'roslyn', found.map(d => {
            const r = range(monaco, model, d);
            return { ...r, startLineNumber: r.startLineNumber, startColumn: r.startColumn, endLineNumber: r.endLineNumber, endColumn: r.endColumn, message: d.message, severity: d.error ? monaco.MarkerSeverity.Error : monaco.MarkerSeverity.Warning };
        }));
        element.dataset.errors = found.filter(d => d.error).length;
        owner.invokeMethodAsync('Checked', model.getValue());
    };
    let moving;
    editor.onDidChangeCursorPosition(e => {
        clearTimeout(moving);
        moving = setTimeout(() => {
            if (!model.isDisposed()) owner.invokeMethodAsync('Cursor', model.getValue(), model.getOffsetAt(e.position));
        }, 200);
    });
    // 画面の部品からの挿入は、元に戻せるように、打ったのと同じ扱いにする。
    const put = (from, to, text) => {
        editor.pushUndoStop();
        editor.executeEdits('uniphys', [{ range: monaco.Range.fromPositions(model.getPositionAt(from), model.getPositionAt(to)), text, forceMoveMarkers: true }]);
        editor.pushUndoStop();
    };
    const reveal = offset => {
        const position = model.getPositionAt(offset);
        editor.setPosition(position);
        editor.revealPositionInCenterIfOutsideViewport(position);
        editor.focus();
    };
    // 画面の試験が、今の中身を読む。
    element.value = () => model.getValue();
    element.load = value => model.setValue(value);
    model.onDidChangeContent(() => {
        delete element.dataset.errors;
        clearTimeout(timer);
        timer = setTimeout(() => { send(); check(); }, 400);
    });
    editor.onDidBlurEditorText(send);
    // Ctrl+K で整形（Visual Studio の Ctrl+K Ctrl+D に当たる）。Shift+Alt+F も使える。
    editor.addCommand(monaco.KeyMod.chord(monaco.KeyMod.CtrlCmd | monaco.KeyCode.KeyK, monaco.KeyMod.CtrlCmd | monaco.KeyCode.KeyD), () => editor.getAction('editor.action.formatDocument').run());
    check();

    return {
        // 読み込みなどで、外からコードが変わった時。
        set(value) {
            if (value === model.getValue()) return;
            sent = value;
            model.setValue(value);
        },
        check,
        go: reveal,
        insert(text) {
            const s = editor.getSelection();
            const from = model.getOffsetAt(s.getStartPosition());
            put(from, model.getOffsetAt(s.getEndPosition()), text);
            reveal(from + text.length);
        },
        // 関数の形を、次の段階の関数（とその上の説明）の前に入れる。無ければ末尾。
        add(block, before) {
            const value = model.getValue();
            let at = value.length;
            if (before >= 0) {
                let line = model.getPositionAt(before).lineNumber;
                while (line > 1 && model.getLineContent(line - 1).trim().startsWith('//')) line--;
                at = model.getOffsetAt({ lineNumber: line, column: 1 });
            }
            const head = at === value.length && value && !value.endsWith('\n\n') ? (value.endsWith('\n') ? '\n' : '\n\n') : '';
            put(at, at, head + block + (at < value.length ? '\n' : ''));
            reveal(at + head.length + block.indexOf('{') + 1);
        },
        // start にある関数の、1つ目の引数の名前。
        parameter(start) {
            if (start < 0) return null;
            const found = /^\w+\s*\(\s*\w+\s+(\w+)/.exec(model.getValue().slice(start));
            return found && found[1];
        },
        // start にある関数の、終わりの括弧の前に1行足す。
        append(start, line) {
            const value = model.getValue();
            const code = value.replace(/\/\/.*|"(\\.|[^"\\\n])*"/g, m => ' '.repeat(m.length));
            let depth = 0;
            for (let i = code.indexOf('{', start); i >= 0 && i < code.length; i++) {
                if (code[i] === '{') depth++;
                else if (code[i] === '}' && --depth === 0) {
                    const end = value.slice(0, i).replace(/\s+$/, '').length;
                    const tail = value.slice(end, i).includes('\n') ? '' : '\n';
                    put(end, end, '\n    ' + line + tail);
                    reveal(end + 5 + line.length);
                    return;
                }
            }
        },
        dispose() {
            clearTimeout(moving);
            clearTimeout(timer);
            send();
            owners.delete(model);
            editor.dispose();
            model.dispose();
        },
    };
}
