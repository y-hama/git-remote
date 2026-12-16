// WallSpace: WorkerW に仮想デスクトップ全体を覆う窓を貼り、エフェクトを描画する。
//   Ctrl+Alt+→ / ←  エフェクト切替,  Ctrl+Alt+Q  終了
//   起動引数 --effect=space|lenia|ripple   --cpu (Direct3D を使わず CPU で描く)
//   描画は Direct3D11。初期化に失敗したら自動で CPU 描画 (GDI) に切り替える。ログは WallSpace.log
#ifndef NOMINMAX
#define NOMINMAX   // windows.h の min/max マクロが std::min/std::max を壊すのを防ぐ
#endif
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <cwchar>
#include <vector>
#include "effect.h"
#include "gfx.h"

static std::vector<POINT> g_clicks;  // フックが積み、タイマーで消化する
static HWND g_wnd, g_workerW;
static HHOOK g_hook;
static int g_w, g_h, g_ox, g_oy;
static int g_idx;
static ULONGLONG g_last;
static std::wstring g_dir;
static bool g_forceCpu;

// 描画経路: GPU (Direct3D11) または CPU (GDI)
static Gfx* g_gfx;
static GpuEffect* g_gpuFx;
static Effect* g_cpuFx;
static int g_failures;

static BOOL CALLBACK FindWorkerW(HWND h, LPARAM) {
    if (FindWindowExW(h, nullptr, L"SHELLDLL_DefView", nullptr))
        g_workerW = FindWindowExW(nullptr, h, L"WorkerW", nullptr);
    return TRUE;
}

static BOOL CALLBACK LogChild(HWND h, LPARAM) {
    wchar_t c[64] = {};
    GetClassNameW(h, c, 64);
    Log("  Progman child: %ls (parent %p)", c, (void*)GetParent(h));
    return TRUE;
}

// 壁紙を描く窓の親と重なり順を決める。
//  従来の Windows: アイコン層 (SHELLDLL_DefView) を持つトップレベル WorkerW の「次の」WorkerW の子にする
//  Windows 11 24H2/25H2: SHELLDLL_DefView が Progman の子になる。Progman の子にして、アイコン層の「すぐ下」に置く
//    (アイコンが見えている以上、壁紙の層はその下にあるので、壁紙より上・アイコンより下に確実に入る)
//    --alt を付けると、Progman の子の WorkerW の子にする別方式を試す
static bool g_alt;
static HWND g_insertAfter;

static HWND FindDesktopHost(HWND prog) {
    g_workerW = nullptr;
    g_insertAfter = HWND_BOTTOM;
    EnumWindows(FindWorkerW, 0);
    if (g_workerW) { Log("host: top-level WorkerW (classic layout)"); return g_workerW; }
    if (HWND defView = FindWindowExW(prog, nullptr, L"SHELLDLL_DefView", nullptr)) {
        HWND w = FindWindowExW(prog, nullptr, L"WorkerW", nullptr);
        if (g_alt) {
            Log(w ? "host: WorkerW child of Progman (alt)" : "host: Progman (alt, no WorkerW)");
            return w ? w : prog;
        }
        g_insertAfter = defView;
        Log("host: Progman, placed just below SHELLDLL_DefView (24H2+ layout, WorkerW=%p)", (void*)w);
        return prog;
    }
    return nullptr;
}

static bool AttachToDesktop() {
    HWND prog = FindWindowW(L"Progman", nullptr);
    if (!prog) { Log("Progman not found"); return false; }
    DWORD_PTR res;
    HWND host = nullptr;
    // WorkerW を作らせる。新しい Windows は (0xD, 1)、古い Windows は (0, 0)。見つかるまで順に試す
    const WPARAM wp[2] = {0xD, 0};
    const LPARAM lp[2] = {1, 0};
    for (int i = 0; i < 2 && !host; i++) {
        SendMessageTimeoutW(prog, 0x052C, wp[i], lp[i], SMTO_NORMAL, 1000, &res);
        for (int retry = 0; retry < 10 && !host; retry++) {
            host = FindDesktopHost(prog);
            if (!host) Sleep(50);
        }
    }
    if (!host) {
        Log("desktop host window not found. Progman=%p", (void*)prog);
        EnumChildWindows(prog, LogChild, 0);
        return false;
    }
    g_workerW = host;
    g_ox = GetSystemMetrics(SM_XVIRTUALSCREEN); g_oy = GetSystemMetrics(SM_YVIRTUALSCREEN);
    g_w = GetSystemMetrics(SM_CXVIRTUALSCREEN); g_h = GetSystemMetrics(SM_CYVIRTUALSCREEN);
    SetParent(g_wnd, host);
    SetWindowLongW(g_wnd, GWL_STYLE, WS_CHILD | WS_VISIBLE | WS_CLIPSIBLINGS);
    POINT origin = {g_ox, g_oy};   // 仮想デスクトップの左上 (画面座標) を親窓の座標に直す
    ScreenToClient(host, &origin);
    SetWindowPos(g_wnd, g_insertAfter, origin.x, origin.y, g_w, g_h, SWP_SHOWWINDOW | SWP_NOACTIVATE | SWP_FRAMECHANGED);
    wchar_t hc[64] = {};
    GetClassNameW(host, hc, 64);
    RECT hr = {}, wr = {};
    GetWindowRect(host, &hr); GetWindowRect(g_wnd, &wr);
    Log("attached: host=%ls rect=(%ld,%ld)-(%ld,%ld) visible=%d | wallpaper window rect=(%ld,%ld)-(%ld,%ld) visible=%d parent=%p",
        hc, hr.left, hr.top, hr.right, hr.bottom, (int)IsWindowVisible(host),
        wr.left, wr.top, wr.right, wr.bottom, (int)IsWindowVisible(g_wnd), (void*)GetParent(g_wnd));
    return true;
}

static bool IsDesktopAt(POINT pt) {
    HWND h = WindowFromPoint(pt);
    wchar_t c[64] = {};
    GetClassNameW(h, c, 64);
    return !wcscmp(c, L"SysListView32") || !wcscmp(c, L"WorkerW") ||
           !wcscmp(c, L"Progman") || !wcscmp(c, L"SHELLDLL_DefView");
}

static LRESULT CALLBACK MouseProc(int n, WPARAM w, LPARAM l) {
    if (n == HC_ACTION && w == WM_LBUTTONDOWN) {
        POINT pt = ((MSLLHOOKSTRUCT*)l)->pt;
        if (IsDesktopAt(pt) && g_clicks.size() < 32) {
            g_clicks.push_back({pt.x - g_ox, pt.y - g_oy});
            SetTimer(g_wnd, 1, 1, nullptr);  // 静止中でもすぐ反応させる
        }
    }
    return CallNextHookEx(nullptr, n, w, l);
}

// 全画面アプリが前面にあるときは壁紙が見えないので描画しない
static bool FullscreenCovers() {
    HWND f = GetForegroundWindow();
    if (!f || f == g_wnd) return false;
    wchar_t c[64] = {};
    GetClassNameW(f, c, 64);
    if (!wcscmp(c, L"Progman") || !wcscmp(c, L"WorkerW") || !wcscmp(c, L"Shell_TrayWnd")) return false;
    RECT r; GetWindowRect(f, &r);
    MONITORINFO mi = {sizeof(mi)};
    GetMonitorInfoW(MonitorFromWindow(f, MONITOR_DEFAULTTONEAREST), &mi);
    return r.left <= mi.rcMonitor.left && r.top <= mi.rcMonitor.top &&
           r.right >= mi.rcMonitor.right && r.bottom >= mi.rcMonitor.bottom;
}

static void StopGraphics() {
    delete g_gpuFx; g_gpuFx = nullptr;
    delete g_cpuFx; g_cpuFx = nullptr;
    delete g_gfx; g_gfx = nullptr;
}

static bool StartGpu() {
    g_gfx = new Gfx;
    if (!g_gfx->Init(g_wnd, g_w, g_h, g_dir + L"\\shaders")) { delete g_gfx; g_gfx = nullptr; return false; }
    return true;
}

static void SetEffect(int idx) {
    g_idx = ((idx % kEffectCount) + kEffectCount) % kEffectCount;
    delete g_gpuFx; g_gpuFx = nullptr;
    delete g_cpuFx; g_cpuFx = nullptr;
    if (g_gfx) {
        g_gpuFx = CreateGpuEffect(g_idx);
        if (!g_gpuFx->Init(*g_gfx, g_w, g_h)) {
            Log("GPU effect %d failed to init; falling back to CPU rendering for it", g_idx);
            delete g_gpuFx;
            g_gpuFx = CreateCpuBlit(CreateEffect(g_idx));   // 描画は CPU、表示は GPU
            if (!g_gpuFx->Init(*g_gfx, g_w, g_h)) { Log("CPU blit failed too"); delete g_gpuFx; g_gpuFx = nullptr; }
        }
    } else {
        g_cpuFx = CreateEffect(g_idx);
        g_cpuFx->Init(g_w, g_h);
    }
    g_last = GetTickCount64();
    Log("effect %d: %s", g_idx, g_gpuFx ? "GPU" : (g_cpuFx ? "CPU" : "NONE (init failed)"));
}

// 画面構成が変わったとき: 窓を貼り直し、描画をやり直す
static void Rebuild() {
    StopGraphics();
    if (!AttachToDesktop()) { Log("WorkerW not found after display change"); return; }
    if (!g_forceCpu && !StartGpu()) Log("D3D11 unavailable; using CPU rendering");
    SetEffect(g_idx);
}

static void Frame() {
    static int frames = 0;
    if (++frames == 1 || frames == 60) Log("frame %d rendered (gpu=%d)", frames, g_gpuFx ? 1 : 0);
    if (FullscreenCovers() || IsIconic(g_wnd)) { SetTimer(g_wnd, 1, 1000, nullptr); g_last = GetTickCount64(); return; }
    ULONGLONG now = GetTickCount64();
    float dt = std::min(0.1f, (now - g_last) / 1000.f);
    g_last = now;
    int ms = 33;
    if (g_gpuFx) {
        for (auto& c : g_clicks) g_gpuFx->Click((float)c.x, (float)c.y);
        g_clicks.clear();
        g_gpuFx->Frame(*g_gfx, dt);
        if (!g_gfx->Present()) {   // デバイス消失など: 作り直す。繰り返し失敗するなら止める
            if (++g_failures > 3) { Log("giving up after repeated device failures"); KillTimer(g_wnd, 1); return; }
            Rebuild();
            return;
        }
        ms = g_gpuFx->FrameMs();
    } else if (g_cpuFx) {
        for (auto& c : g_clicks) g_cpuFx->Click((float)c.x, (float)c.y);
        g_clicks.clear();
        g_cpuFx->Update(dt);
        g_cpuFx->Render();
        const Buffer& b = g_cpuFx->Pixels();
        BITMAPINFO bi = {};
        bi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
        bi.bmiHeader.biWidth = b.w; bi.bmiHeader.biHeight = -b.h;  // 上から下
        bi.bmiHeader.biPlanes = 1; bi.bmiHeader.biBitCount = 32; bi.bmiHeader.biCompression = BI_RGB;
        HDC dc = GetDC(g_wnd);
        SetStretchBltMode(dc, COLORONCOLOR);
        StretchDIBits(dc, 0, 0, g_w, g_h, 0, 0, b.w, b.h, b.px.data(), &bi, DIB_RGB_COLORS, SRCCOPY);
        ReleaseDC(g_wnd, dc);
        ms = g_cpuFx->FrameMs();
    } else {
        g_clicks.clear();
        ms = 1000;
    }
    SetTimer(g_wnd, 1, ms, nullptr);
}

static LRESULT CALLBACK WndProc(HWND h, UINT msg, WPARAM w, LPARAM l) {
    switch (msg) {
    case WM_TIMER: Frame(); return 0;
    case WM_HOTKEY:
        if (w == 1) SetEffect(g_idx + 1);
        else if (w == 2) SetEffect(g_idx - 1);
        else if (w == 3) DestroyWindow(h);
        return 0;
    case WM_DISPLAYCHANGE: Rebuild(); SetTimer(h, 1, 33, nullptr); return 0;
    case WM_PAINT: { PAINTSTRUCT ps; BeginPaint(h, &ps); EndPaint(h, &ps); return 0; }
    case WM_ERASEBKGND: return 1;
    case WM_DESTROY: PostQuitMessage(0); return 0;
    }
    return DefWindowProcW(h, msg, w, l);
}

int WINAPI wWinMain(HINSTANCE inst, HINSTANCE, PWSTR cmd, int) {
    HANDLE mtx = CreateMutexW(nullptr, TRUE, L"WallSpace.Single");
    if (GetLastError() == ERROR_ALREADY_EXISTS) return 0;
    SetProcessDPIAware();

    wchar_t path[MAX_PATH];
    GetModuleFileNameW(nullptr, path, MAX_PATH);
    g_dir = path;
    g_dir = g_dir.substr(0, g_dir.find_last_of(L'\\'));
    DeleteFileW((g_dir + L"\\WallSpace.log").c_str());
    SetLogPath(g_dir + L"\\WallSpace.log");

    WNDCLASSW wc = {};
    wc.lpfnWndProc = WndProc; wc.hInstance = inst; wc.lpszClassName = L"WallSpaceWnd";
    RegisterClassW(&wc);
    g_w = GetSystemMetrics(SM_CXVIRTUALSCREEN); g_h = GetSystemMetrics(SM_CYVIRTUALSCREEN);
    g_wnd = CreateWindowExW(WS_EX_NOACTIVATE | WS_EX_TOOLWINDOW, wc.lpszClassName, L"WallSpace",
                            WS_POPUP, 0, 0, g_w, g_h, nullptr, nullptr, inst, nullptr);
    g_forceCpu = wcsstr(cmd, L"--cpu") != nullptr;
    g_alt = wcsstr(cmd, L"--alt") != nullptr;
    if (!AttachToDesktop()) { MessageBoxW(nullptr, L"壁紙を描く場所 (WorkerW) が見つかりません。詳細は WallSpace.log を見てください。", L"WallSpace", MB_ICONERROR); return 1; }

    int start = 0;  // 既定: space
    if (const wchar_t* p = wcsstr(cmd, L"--effect=")) {
        wchar_t name[32] = {};
        wcsncpy(name, p + 9, 31);
        for (wchar_t* q = name; *q; q++) if (*q == L' ') *q = 0;
        int i = FindEffect(name);
        if (i >= 0) start = i;
    }
    if (!g_forceCpu && !StartGpu()) Log("D3D11 unavailable; using CPU rendering");
    SetEffect(start);
    RegisterHotKey(g_wnd, 1, MOD_CONTROL | MOD_ALT, VK_RIGHT);
    RegisterHotKey(g_wnd, 2, MOD_CONTROL | MOD_ALT, VK_LEFT);
    RegisterHotKey(g_wnd, 3, MOD_CONTROL | MOD_ALT, 'Q');
    SetTimer(g_wnd, 1, 33, nullptr);

    g_hook = SetWindowsHookExW(WH_MOUSE_LL, MouseProc, inst, 0);
    MSG m;
    while (GetMessageW(&m, nullptr, 0, 0) > 0) { TranslateMessage(&m); DispatchMessageW(&m); }
    UnhookWindowsHookEx(g_hook);
    StopGraphics();
    CloseHandle(mtx);
    return 0;
}
