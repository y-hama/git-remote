#include "effect.h"
#include <cwchar>
Effect* CreateSpace(); Effect* CreateLenia(); Effect* CreateRipple();
Effect* CreateEffect(int i) {
    switch (((i % kEffectCount) + kEffectCount) % kEffectCount) {
    case 0: return CreateSpace();
    case 1: return CreateLenia();
    default: return CreateRipple();
    }
}
int FindEffect(const wchar_t* name) {
    static const wchar_t* n[kEffectCount] = {L"space", L"lenia", L"ripple"};
    for (int i = 0; i < kEffectCount; i++) if (!wcscmp(name, n[i])) return i;
    return -1;
}
