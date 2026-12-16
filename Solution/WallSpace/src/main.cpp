// WallSpace: WorkerW に仮想デスクトップ全体を覆う窓を貼り、エフェクトを描画する。
//   Ctrl+Alt+→ / ←  エフェクト切替,  Ctrl+Alt+Q  終了
//   起動引数 --effect=space|lenia|ripple
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <cwchar>
#include <vector>
#include "effect.h"

static std::vector<POINT> g_clicks;  // フックが積み、タイマーで消化する
static HWND g_wnd, g_workerW;
static HHOOK g_hook;
static int g_w, g_h, g_ox, g_oy;
static Effect* g_fx;
static int g_idx;
static ULONGLONG g_last;

static BOOL CALLBACK FindWorkerW(HWND h, LPARAM) {
    if (FindWindowExW(h, nullptr, L"SHELLDLL_DefView", nullptr))
        g_workerW = FindWindowExW(nullptr, h, L"WorkerW", nullptr);
    return TRUE;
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

static void SetEffect(int idx) {
    delete g_fx;
    g_idx = ((idx % kEffectCount) + kEffectCount) % kEffectCount;
    g_fx = CreateEffect(g_idx);
    g_fx->Init(g_w, g_h);
    g_last = GetTickCount64();
}

static void Frame() {
    if (FullscreenCovers() || IsIconic(g_wnd)) { SetTimer(g_wnd, 1, 1000, nullptr); g_last = GetTickCount64(); return; }
    ULONGLONG now = GetTickCount64();
    float dt = std::min(0.1f, (now - g_last) / 1000.f);
    g_last = now;
    for (auto& c : g_clicks) g_fx->Click((float)c.x, (float)c.y);
    g_clicks.clear();
    g_fx->Update(dt);
    g_fx->Render();
    const Buffer& b = g_fx->Pixels();
    BITMAPINFO bi = {};
    bi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
    bi.bmiHeader.biWidth = b.w; bi.bmiHeader.biHeight = -b.h;  // 上から下
    bi.bmiHeader.biPlanes = 1; bi.bmiHeader.biBitCount = 32; bi.bmiHeader.biCompression = BI_RGB;
    HDC dc = GetDC(g_wnd);
    SetStretchBltMode(dc, COLORONCOLOR);
    StretchDIBits(dc, 0, 0, g_w, g_h, 0, 0, b.w, b.h, b.px.data(), &bi, DIB_RGB_COLORS, SRCCOPY);
    ReleaseDC(g_wnd, dc);
    SetTimer(g_wnd, 1, g_fx->FrameMs(), nullptr);
}

static LRESULT CALLBACK WndProc(HWND h, UINT msg, WPARAM w, LPARAM l) {
    switch (msg) {
    case WM_TIMER: Frame(); return 0;
    case WM_HOTKEY:
        if (w == 1) SetEffect(g_idx + 1);
        else if (w == 2) SetEffect(g_idx - 1);
        else if (w == 3) DestroyWindow(h);
        return 0;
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

    HWND prog = FindWindowW(L"Progman", nullptr);
    DWORD_PTR res;
    SendMessageTimeoutW(prog, 0x052C, 0, 0, SMTO_NORMAL, 1000, &res);
    EnumWindows(FindWorkerW, 0);
    if (!g_workerW) { MessageBoxW(nullptr, L"WorkerW が見つかりません", L"WallSpace", MB_ICONERROR); return 1; }

    g_ox = GetSystemMetrics(SM_XVIRTUALSCREEN); g_oy = GetSystemMetrics(SM_YVIRTUALSCREEN);
    g_w = GetSystemMetrics(SM_CXVIRTUALSCREEN); g_h = GetSystemMetrics(SM_CYVIRTUALSCREEN);

    WNDCLASSW wc = {};
    wc.lpfnWndProc = WndProc; wc.hInstance = inst; wc.lpszClassName = L"WallSpaceWnd";
    RegisterClassW(&wc);
    g_wnd = CreateWindowExW(WS_EX_NOACTIVATE | WS_EX_TOOLWINDOW, wc.lpszClassName, L"WallSpace",
                            WS_POPUP, 0, 0, g_w, g_h, nullptr, nullptr, inst, nullptr);
    SetParent(g_wnd, g_workerW);
    SetWindowLongW(g_wnd, GWL_STYLE, WS_CHILD | WS_VISIBLE);
    SetWindowPos(g_wnd, nullptr, 0, 0, g_w, g_h, SWP_NOZORDER | SWP_SHOWWINDOW);

    int start = 0;  // 既定: space
    if (const wchar_t* p = wcsstr(cmd, L"--effect=")) {
        wchar_t name[32] = {};
        wcsncpy(name, p + 9, 31);
        for (wchar_t* q = name; *q; q++) if (*q == L' ') *q = 0;
        int i = FindEffect(name);
        if (i >= 0) start = i;
    }
    SetEffect(start);
    RegisterHotKey(g_wnd, 1, MOD_CONTROL | MOD_ALT, VK_RIGHT);
    RegisterHotKey(g_wnd, 2, MOD_CONTROL | MOD_ALT, VK_LEFT);
    RegisterHotKey(g_wnd, 3, MOD_CONTROL | MOD_ALT, 'Q');
    SetTimer(g_wnd, 1, 33, nullptr);

    g_hook = SetWindowsHookExW(WH_MOUSE_LL, MouseProc, inst, 0);
    MSG m;
    while (GetMessageW(&m, nullptr, 0, 0) > 0) { TranslateMessage(&m); DispatchMessageW(&m); }
    UnhookWindowsHookEx(g_hook);
    delete g_fx;
    CloseHandle(mtx);
    return 0;
}
