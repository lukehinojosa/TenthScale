#include "menu/VideoLoop.h"

#include <cstdio>

#include <pl_mpeg.h>
#include <rlgl.h>

namespace tenth
{
    namespace
    {
        /*
        // Author(s): Luke Hinojosa
        // Purpose: Makes a video plane texture
        // Luke Hinojosa: all of it
        */
        Texture2D makePlane(int width, int height)
        {
            Image blank = GenImageColor(width, height, BLACK);
            ImageFormat(&blank, PIXELFORMAT_UNCOMPRESSED_GRAYSCALE);
            Texture2D texture = LoadTextureFromImage(blank);
            UnloadImage(blank);
            SetTextureFilter(texture, TEXTURE_FILTER_BILINEAR);
            SetTextureWrap(texture, TEXTURE_WRAP_CLAMP);
            return texture;
        }
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Opens a video
    // Luke Hinojosa: all of it
    */
    bool VideoLoop::load(const char* path)
    {
        unload();
        mpVideo = plm_create_with_filename(path);
        if (mpVideo == nullptr)
        {
            TraceLog(LOG_WARNING, "VIDEO: Couldn't open %s", path);
            return false;
        }
        if (!plm_probe(mpVideo, 5000 * 1024) || plm_get_width(mpVideo) <= 0)
        {
            TraceLog(LOG_WARNING, "VIDEO: %s has no MPEG-1 video", path);
            unload();
            return false;
        }
        plm_set_audio_enabled(mpVideo, 0);
        plm_set_loop(mpVideo, 1);
        mWidth = plm_get_width(mpVideo);
        mHeight = plm_get_height(mpVideo);
        if (plm_get_framerate(mpVideo) > 0.0)
        {
            mFrameTime = 1.0 / plm_get_framerate(mpVideo);
        }

        // The planes are rounded up to whole 16 pixel blocks, and the colour ones are half size
        const int lumaWidth = (mWidth + 15) / 16 * 16;
        const int lumaHeight = (mHeight + 15) / 16 * 16;
        mLuma = makePlane(lumaWidth, lumaHeight);
        mBlue = makePlane(lumaWidth / 2, lumaHeight / 2);
        mRed = makePlane(lumaWidth / 2, lumaHeight / 2);
        mClock = 0.0;
        showNextFrame();
        return true;
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Frees the video
    // Luke Hinojosa: all of it
    */
    void VideoLoop::unload()
    {
        if (mpVideo == nullptr)
        {
            return;
        }
        plm_destroy(mpVideo);
        mpVideo = nullptr;
        if (mLuma.id != 0)
        {
            UnloadTexture(mLuma);
            UnloadTexture(mBlue);
            UnloadTexture(mRed);
        }
        mLuma = {};
        mBlue = {};
        mRed = {};
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Moves the clip on
    // Luke Hinojosa: all of it
    */
    void VideoLoop::update(double dt)
    {
        if (mpVideo == nullptr)
        {
            return;
        }
        // A long stall skips ahead rather than decoding every missed frame
        mClock += dt < 0.25 ? dt : 0.25;
        while (mClock >= mFrameTime)
        {
            mClock -= mFrameTime;
            showNextFrame();
        }
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Uploads the next frame
    // Luke Hinojosa: all of it
    */
    void VideoLoop::showNextFrame()
    {
        plm_frame_t* pFrame = plm_decode_video(mpVideo);
        if (pFrame == nullptr)
        {
            // The first miss at the end is where it rewinds
            pFrame = plm_decode_video(mpVideo);
        }
        if (pFrame == nullptr || (int)pFrame->y.width != mLuma.width || (int)pFrame->y.height != mLuma.height)
        {
            return;
        }
        UpdateTexture(mLuma, pFrame->y.data);
        UpdateTexture(mBlue, pFrame->cb.data);
        UpdateTexture(mRed, pFrame->cr.data);
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Draws the frame into corners
    // Luke Hinojosa: all of it
    */
    void VideoLoop::draw(const Vector2 (&corners)[4], Rectangle area, const Shader& shader) const
    {
        if (mpVideo == nullptr || area.width <= 0.0f || area.height <= 0.0f)
        {
            return;
        }
        // The part of the planes the frame fills, leaving out the rounding at the edges
        const float usedWidth = (float)mWidth / (float)mLuma.width;
        const float usedHeight = (float)mHeight / (float)mLuma.height;

        BeginShaderMode(shader);
        SetShaderValueTexture(shader, GetShaderLocation(shader, "texture1"), mBlue);
        SetShaderValueTexture(shader, GetShaderLocation(shader, "texture2"), mRed);
        rlSetTexture(mLuma.id);
        rlBegin(RL_QUADS);
        rlColor4ub(255, 255, 255, 255);
        for (const Vector2& corner : corners)
        {
            const float u = (corner.x - area.x) / area.width;
            const float v = (corner.y - area.y) / area.height;
            rlTexCoord2f(u * usedWidth, v * usedHeight);
            rlVertex2f(corner.x, corner.y);
        }
        rlEnd();
        rlSetTexture(0);
        EndShaderMode();
    }
}
