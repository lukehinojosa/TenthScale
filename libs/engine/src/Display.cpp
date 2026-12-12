#include "engine/Display.h"

#include <algorithm>

#include <raylib.h>

#ifdef __EMSCRIPTEN__
#include <emscripten/emscripten.h>

EM_JS(double, jsPixelDensity, (), {
    return window.devicePixelRatio || 1;
});
#endif

namespace engine
{
    float uiScaleFor(int width, int height)
    {
        if (width <= 0 || height <= 0)
        {
            return 1.0f;
        }
        return std::min((float)width / UI_WIDTH, (float)height / UI_HEIGHT);
    }

    float uiScale()
    {
        return uiScaleFor(GetScreenWidth(), GetScreenHeight());
    }

    float pixelDensity()
    {
#ifdef __EMSCRIPTEN__
        return (float)jsPixelDensity();
#else
        return 1.0f;
#endif
    }
}
