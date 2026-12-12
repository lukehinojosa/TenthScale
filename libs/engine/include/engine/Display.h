#pragma once

namespace engine
{
    // The window size the GUI is laid out for. Other sizes scale the whole GUI to take up the same share of the screen.
    constexpr float UI_WIDTH = 1280.0f;
    constexpr float UI_HEIGHT = 720.0f;

    // Screen pixels per GUI unit. ImGui works in GUI units throughout; raylib's mouse and screen size are in pixels.
    float uiScale();

    // The same for a screen of a given size, limited by whichever way it's tighter
    float uiScaleFor(int width, int height);

    // Canvas pixels per browser pixel, which is above 1 on phones and other dense screens. Always 1 on desktop.
    float pixelDensity();
}
