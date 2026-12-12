#include "menu/MainMenuScene.h"

#include <algorithm>
#include <cmath>

#include <engine/Display.h>
#include <engine/SceneManager.h>
#include <engine/ShaderUtils.h>
#include <engine/Touch.h>
#include <raymath.h>

#include "shaders/video.frag.h"
#include "shaders/video.vert.h"
#include "shared/SceneNames.h"

namespace tenth
{
    namespace
    {
        constexpr int LEFT = 0;
        constexpr int RIGHT = 1;
        constexpr float TILT = 13.0f * DEG2RAD; // clockwise from upright
        constexpr float LINE_WIDTH = 6.0f; // GUI units
        constexpr float SLIDE_RATE = 7.0f; // how quickly a clip slides over
        constexpr float SLIDE_SHARE = 0.9f; // how much of the screen a clip covers once it has slid over
        constexpr float BUTTON_RATE = 5.0f;
        constexpr float FADE_SECONDS = 0.6f;

        /*
        // Author(s): Luke Hinojosa
        // Purpose: Eases a value toward a target
        // Luke Hinojosa: all of it
        */
        float approach(float value, float target, float rate, float dt)
        {
            return value + (target - value) * (1.0f - std::exp(-rate * dt));
        }

        /*
        // Author(s): Luke Hinojosa
        // Purpose: Eases a value in
        // Luke Hinojosa: all of it
        */
        float easeOut(float t)
        {
            const float left = 1.0f - Clamp(t, 0.0f, 1.0f);
            return 1.0f - left * left * left;
        }

        /*
        // Author(s): Luke Hinojosa
        // Purpose: How far the divider leans
        // Luke Hinojosa: all of it
        */
        // How far the line leans across between the middle of the screen and the top
        float lean()
        {
            return (float)GetScreenHeight() * 0.5f * std::tan(TILT);
        }
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Loads the clips and shader
    // Luke Hinojosa: all of it
    */
    void MainMenuScene::onLoad()
    {
        mShader = engine::loadPortableShader(shaders::VIDEO_VERT, shaders::VIDEO_FRAG);
        mShader.locs[SHADER_LOC_MATRIX_MVP] = GetShaderLocation(mShader, "mvp");
        mSides[LEFT].label = "FLY A ROCKET";
        mSides[LEFT].scene = scenes::BUILD;
        mSides[LEFT].fallback = { 12, 24, 48, 255 };
        mSides[LEFT].video.load("assets/video/flight.mpg");
        mSides[RIGHT].label = "PLANET SANDBOX";
        mSides[RIGHT].scene = scenes::PLANETS;
        mSides[RIGHT].fallback = { 36, 18, 8, 255 };
        mSides[RIGHT].video.load("assets/video/planets.mpg");
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Frees the clips and shader
    // Luke Hinojosa: all of it
    */
    void MainMenuScene::onUnload()
    {
        for (Side& side : mSides)
        {
            side.video.unload();
        }
        UnloadShader(mShader);
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Resets the slide and buttons
    // Luke Hinojosa: all of it
    */
    void MainMenuScene::onEnter()
    {
        mSlide = 0.0f;
        mPointed = -1;
        for (Side& side : mSides)
        {
            side.shown = 0.0f;
        }

        // Coming back, the mouse starts on the line, so neither side is picked until it moves
        if (mEnteredBefore)
        {
            if (IsCursorHidden())
            {
                EnableCursor();
            }
            SetMousePosition(GetScreenWidth() / 2, GetScreenHeight() / 2);
        }
        mEnteredBefore = true;
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Slides toward the pointed side and plays clips
    // Luke Hinojosa: all of it
    */
    void MainMenuScene::onUpdate(double frameDt, double /*alpha*/)
    {
        const float dt = (float)frameDt;
        for (Side& side : mSides)
        {
            side.video.update(frameDt);
        }

        // The side pointed at goes by where the line rests, so the line sliding away doesn't change it
        const Vector2 mouse = GetMousePosition();
        const float height = (float)GetScreenHeight();
        const bool betweenTouches = engine::touch().isPrimary() && !engine::touch().pointer().visible;
        if (!betweenTouches)
        {
            mPointed = -1;
        }
        // Between touches the last side tapped stays open, so its button can be tapped next
        if (!betweenTouches && (engine::touch().pointer().visible || IsCursorOnScreen()))
        {
            const float restX = (float)GetScreenWidth() * 0.5f + (height * 0.5f - mouse.y) * std::tan(TILT);
            // Right on the line counts as neither side
            if (std::abs(mouse.x - restX) > LINE_WIDTH * engine::uiScale() * 0.5f)
            {
                mPointed = mouse.x < restX ? LEFT : RIGHT;
            }
        }
        const float target = mPointed == LEFT ? 1.0f : (mPointed == RIGHT ? -1.0f : 0.0f);
        mSlide = approach(mSlide, target, SLIDE_RATE, dt);
        for (int i = 0; i < 2; i++)
        {
            mSides[i].shown = approach(mSides[i].shown, mPointed == i ? 1.0f : 0.0f, BUTTON_RATE, dt);
        }

        if (mPointed < 0 || getScenes().isTransitioning())
        {
            return;
        }
        const bool overButton = CheckCollisionPointCircle(mouse, buttonCentre(mPointed), buttonRadius());
        SetMouseCursor(overButton ? MOUSE_CURSOR_POINTING_HAND : MOUSE_CURSOR_DEFAULT);
        if ((overButton && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) || IsKeyPressed(KEY_ENTER))
        {
            SetMouseCursor(MOUSE_CURSOR_DEFAULT);
            switchTo(mSides[mPointed].scene, engine::SceneTransition::fade(FADE_SECONDS));
        }
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Where the divider crosses
    // Luke Hinojosa: all of it
    */
    // Where the line crosses the middle of the screen, leaving a strip of the other side showing when one slides over
    float MainMenuScene::dividerX() const
    {
        return (float)GetScreenWidth() * (0.5f + mSlide * (SLIDE_SHARE - 0.5f));
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Size of a play button
    // Luke Hinojosa: all of it
    */
    float MainMenuScene::buttonRadius() const
    {
        return std::max(28.0f * engine::uiScale(), (float)GetScreenHeight() * 0.07f);
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Where a play button sits
    // Luke Hinojosa: all of it
    */
    // Each button comes in from its own edge to a fifth of the way across
    Vector2 MainMenuScene::buttonCentre(int side) const
    {
        const float width = (float)GetScreenWidth();
        const float radius = buttonRadius();
        const float shown = easeOut(mSides[side].shown);
        const float hidden = side == LEFT ? -radius * 1.5f : width + radius * 1.5f;
        const float resting = side == LEFT ? width * 0.2f : width * 0.8f;
        return { Lerp(hidden, resting, shown), (float)GetScreenHeight() * 0.5f };
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Draws both clips, divider, and buttons
    // Luke Hinojosa: all of it
    */
    void MainMenuScene::onDraw2D()
    {
        const float width = (float)GetScreenWidth();
        const float height = (float)GetScreenHeight();
        const float middle = dividerX();
        const float top = middle + lean();
        const float bottom = middle - lean();

        // Each side reaches past its edge of the screen, so it keeps its shape while the line slides off
        const float farLeft = std::min({ 0.0f, top, bottom }) - 1.0f;
        const float farRight = std::max({ width, top, bottom }) + 1.0f;
        const Vector2 left[4] = { { farLeft, 0.0f }, { farLeft, height }, { bottom, height }, { top, 0.0f } };
        const Vector2 right[4] = { { top, 0.0f }, { bottom, height }, { farRight, height }, { farRight, 0.0f } };

        // A clip rests centred in its half, then slides to the middle as it takes over or along with the line as it's pushed aside
        const float leftCentre = mSlide >= 0.0f ? Lerp(width * 0.25f, width * 0.5f, mSlide) : middle - width * 0.25f;
        const float rightCentre = mSlide <= 0.0f ? Lerp(width * 0.75f, width * 0.5f, -mSlide) : middle + width * 0.25f;
        if (top > 0.0f || bottom > 0.0f)
        {
            drawSide(LEFT, left, leftCentre);
        }
        if (top < width || bottom < width)
        {
            drawSide(RIGHT, right, rightCentre);
        }

        const float lineWidth = LINE_WIDTH * engine::uiScale();
        const float reach = height * 0.5f + lineWidth;
        const float slope = std::tan(TILT);
        DrawLineEx({ middle + reach * slope, height * 0.5f - reach }, { middle - reach * slope, height * 0.5f + reach }, lineWidth, WHITE);

        drawButton(LEFT);
        drawButton(RIGHT);
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Draws one side's clip
    // Luke Hinojosa: all of it
    */
    void MainMenuScene::drawSide(int side, const Vector2 (&corners)[4], float centreX) const
    {
        const Side& s = mSides[side];
        DrawTriangle(corners[0], corners[1], corners[2], s.fallback);
        DrawTriangle(corners[0], corners[2], corners[3], s.fallback);
        if (!s.video.ready())
        {
            return;
        }
        // Big enough to cover the screen without stretching the picture
        const float width = (float)GetScreenWidth();
        const float height = (float)GetScreenHeight();
        float areaWidth = height * s.video.aspect();
        float areaHeight = height;
        if (areaWidth < width)
        {
            areaWidth = width;
            areaHeight = width / s.video.aspect();
        }
        const Rectangle area = { centreX - areaWidth * 0.5f, (height - areaHeight) * 0.5f, areaWidth, areaHeight };
        s.video.draw(corners, area, mShader);
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Draws a play button
    // Luke Hinojosa: all of it
    */
    void MainMenuScene::drawButton(int side) const
    {
        const Side& s = mSides[side];
        if (s.shown < 0.01f)
        {
            return;
        }
        const Vector2 centre = buttonCentre(side);
        const bool pointed = mPointed == side && CheckCollisionPointCircle(GetMousePosition(), centre, buttonRadius());
        const float radius = buttonRadius() * (pointed ? 1.08f : 1.0f);
        const unsigned char alpha = (unsigned char)(255.0f * Clamp(s.shown * 1.5f, 0.0f, 1.0f));

        const float scale = engine::uiScale();
        DrawCircleV({ centre.x + 3.0f * scale, centre.y + 4.0f * scale }, radius, { 0, 0, 0, (unsigned char)(alpha / 3) });
        DrawCircleV(centre, radius, { 255, 255, 255, alpha });
        // Nudged right so the triangle looks centred in the circle
        const float size = radius * 0.45f;
        const Vector2 tip = { centre.x + size * 1.15f, centre.y };
        const Vector2 upper = { centre.x - size * 0.7f, centre.y - size };
        const Vector2 lower = { centre.x - size * 0.7f, centre.y + size };
        DrawTriangle(upper, lower, tip, { 20, 20, 24, alpha });

        const int fontSize = std::max((int)(18.0f * scale), (int)(radius * 0.5f));
        const int textWidth = MeasureText(s.label, fontSize);
        const int textX = (int)(centre.x - (float)textWidth * 0.5f);
        const int textY = (int)(centre.y + radius * 1.35f);
        const int shadow = std::max(1, (int)(2.0f * scale));
        DrawText(s.label, textX + shadow, textY + shadow, fontSize, { 0, 0, 0, (unsigned char)(alpha / 2) });
        DrawText(s.label, textX, textY, fontSize, { 255, 255, 255, alpha });
    }
}
