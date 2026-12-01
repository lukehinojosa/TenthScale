#pragma once

#include <raylib.h>

#include <engine/Scene.h>

#include "menu/VideoLoop.h"

namespace tenth
{
    // The first screen: a clip of each mode either side of a tilted line. Pointing at a side slides its clip over
    // the whole screen and brings in a play button from that edge.
    class MainMenuScene : public engine::Scene
    {
    public:
        void onLoad() override;
        void onUnload() override;
        void onEnter() override;
        void onUpdate(double frameDt, double alpha) override;
        void onDraw2D() override;

    private:
        struct Side
        {
            VideoLoop video;
            const char* label = "";
            const char* scene = "";
            Color fallback = BLACK; // shown where the clip couldn't be loaded
            float shown = 0.0f; // how far its play button has come in
        };

        float dividerX() const;
        Vector2 buttonCentre(int side) const;
        float buttonRadius() const;
        void drawSide(int side, const Vector2 (&corners)[4], float centreX) const;
        void drawButton(int side) const;

        Side mSides[2];
        Shader mShader{};
        float mSlide = 0.0f; // 1 with the left clip over the whole screen, -1 with the right
        int mPointed = -1; // the side under the mouse, or -1 for neither
        bool mEnteredBefore = false; // the mouse is only moved when coming back, not on first opening
    };
}
