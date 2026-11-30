#pragma once

#include <raylib.h>

typedef struct plm_t plm_t;

namespace tenth
{
    // An MPEG-1 clip played round and round without sound. Its frames stay in the video's own colour planes, which
    // a shader turns into colour as they're drawn.
    class VideoLoop
    {
    public:
        // False when the file is missing or isn't a video, leaving nothing to draw
        bool load(const char* path);
        void unload();
        bool ready() const { return mpVideo != nullptr; }

        // Moves the clip on by the time passed, starting it over at the end
        void update(double dt);

        // Fills the corners on screen (top left, bottom left, bottom right, top right) with the part of the frame
        // under them, the whole frame covering the area given
        void draw(const Vector2 (&corners)[4], Rectangle area, const Shader& shader) const;

        float aspect() const { return mHeight > 0 ? (float)mWidth / (float)mHeight : 1.0f; }

    private:
        void showNextFrame();

        plm_t* mpVideo = nullptr;
        Texture2D mLuma{};
        Texture2D mBlue{};
        Texture2D mRed{};
        int mWidth = 0;
        int mHeight = 0;
        double mFrameTime = 1.0 / 30.0;
        double mClock = 0.0;
    };
}
