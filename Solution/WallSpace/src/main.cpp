// WallSpace PoC: WorkerW に仮想デスクトップ全体を覆う窓を貼り、クリックで波紋を描く。
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <vector>
#include <cmath>

struct Ripple { float x, y, age; };
static std::vector<Ripple> g_ripples;
static CRITICAL_SECTION g_cs;
static HWND g_wnd, g_workerW;
static HHOOK g_hook;
static int g_w, g_h, g_ox, g_oy;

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
        if (IsDesktopAt(pt)) {
            EnterCriticalSection(&g_cs);
            if (g_ripples.size() < 16) g_ripples.push_back({(float)(pt.x - g_ox), (float)(pt.y - g_oy), 0});
            LeaveCriticalSection(&g_cs);
        }
    }
    return CallNextHookEx(nullptr, n, w, l);
}

static void Paint(HDC dc) {
    HDC m = CreateCompatibleDC(dc);
    HBITMAP bmp = CreateCompatibleBitmap(dc, g_w, g_h);
    SelectObject(m, bmp);
    HBRUSH bg = CreateSolidBrush(RGB(10, 20, 40));
    RECT r = {0, 0, g_w, g_h};
    FillRect(m, &r, bg);
    DeleteObject(bg);
    SelectObject(m, GetStockObject(NULL_BRUSH));
    EnterCriticalSection(&g_cs);
    for (size_t i = 0; i < g_ripples.size();) {
        Ripple& p = g_ripples[i];
        p.age += 1.f / 30.f;
        if (p.age > 2.5f) { g_ripples.erase(g_ripples.begin() + i); continue; }
        int rad = (int)(p.age * 160);
        int v = (int)(255 * (1.f - p.age / 2.5f));
        HPEN pen = CreatePen(PS_SOLID, 2, RGB(v / 3, v * 2 / 3, v));
        HGDIOBJ old = SelectObject(m, pen);
        Ellipse(m, (int)p.x - rad, (int)p.y - rad, (int)p.x + rad, (int)p.y + rad);
        SelectObject(m, old);
        DeleteObject(pen);
        ++i;
    }
    bool idle = g_ripples.empty();
    LeaveCriticalSection(&g_cs);
    BitBlt(dc, 0, 0, g_w, g_h, m, 0, 0, SRCCOPY);
    DeleteObject(bmp);
    DeleteDC(m);
    SetTimer(g_wnd, 1, idle ? 200 : 33, nullptr);  // 静止中は 5fps
}

static LRESULT CALLBACK WndProc(HWND h, UINT msg, WPARAM w, LPARAM l) {
    switch (msg) {
    case WM_TIMER: { HDC dc = GetDC(h); Paint(dc); ReleaseDC(h, dc); return 0; }
    case WM_PAINT: { PAINTSTRUCT ps; HDC dc = BeginPaint(h, &ps); Paint(dc); EndPaint(h, &ps); return 0; }
    case WM_ERASEBKGND: return 1;
    case WM_DESTROY: PostQuitMessage(0); return 0;
    }
    return DefWindowProcW(h, msg, w, l);
}

int WINAPI wWinMain(HINSTANCE inst, HINSTANCE, PWSTR, int) {
    HANDLE mtx = CreateMutexW(nullptr, TRUE, L"WallSpace.Single");
    if (GetLastError() == ERROR_ALREADY_EXISTS) return 0;
    InitializeCriticalSection(&g_cs);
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
    SetTimer(g_wnd, 1, 200, nullptr);

    g_hook = SetWindowsHookExW(WH_MOUSE_LL, MouseProc, inst, 0);
    MSG m;
    while (GetMessageW(&m, nullptr, 0, 0) > 0) { TranslateMessage(&m); DispatchMessageW(&m); }
    UnhookWindowsHookEx(g_hook);
    CloseHandle(mtx);
    return 0;
}
