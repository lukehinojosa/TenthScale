#include "flight/EngineSound.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>

namespace tenth
{
    namespace
    {
        constexpr int SAMPLE_RATE = 44100;
        constexpr int BUFFER_FRAMES = 2048; // short, so the sound answers the throttle quickly

        // How quickly the sound follows the throttle and the air, in seconds
        constexpr float LOUDNESS_EASE = 0.08f;
        constexpr float CUT_FADE = 0.2f; // when the throttle snaps shut, the sound fades out evenly over this long
        constexpr float AIR_EASE = 0.4f;

        // Filter corners, in hertz
        constexpr float RUMBLE_CORNER = 180.0f;
        constexpr float ROAR_CORNER = 350.0f;
        constexpr float FLUTTER_CORNER = 6.0f;
        constexpr float CRACKLE_CORNER = 18.0f;
        constexpr float HISS_TOP = 75.0f;

        // Scale each filtered noise to about the same strength before mixing
        constexpr float RUMBLE_SCALE = 4.0f;
        constexpr float ROAR_SCALE = 15.4f;
        constexpr float FLUTTER_SCALE = 86.0f;
        constexpr float CRACKLE_SCALE = 49.0f;
        constexpr float HISS_SCALE = 228.0f;

        // The mix: the air's rumble is loud and shakes, the vacuum's hiss is quiet and even
        constexpr float RUMBLE_MIX = 0.8f;
        constexpr float ROAR_MIX = 0.3f;
        constexpr float AIR_VOLUME = 0.15f;
        constexpr float FLUTTER_DEPTH = 0.4f;
        constexpr float CRACKLE_DEPTH = 0.3f;
        constexpr float VACUUM_VOLUME = 0.08f;

        // A "pfff" of gas when the throttle snaps open in thin air. Easing the throttle moves it too little at once.
        constexpr float PUFF_JUMP = 0.2f; // the least change in throttle from one buffer to the next that counts
        constexpr float BREATH_TOP = 2500.0f; // hertz
        constexpr float BREATH_BOTTOM = 300.0f; // hertz
        constexpr float POP_CORNER = 120.0f; // hertz
        constexpr float BREATH_SCALE = 6.5f;
        constexpr float POP_SCALE = 26.7f;
        constexpr float BREATH_VOLUME = 0.12f;
        constexpr float POP_VOLUME = 0.3f;

        // How the puff unfolds, in seconds
        constexpr float OPEN_RISE = 0.03f;
        constexpr float OPEN_FADE = 0.35f;
        constexpr float POP_FADE = 0.02f;

        /*
        // Author(s): Luke Hinojosa
        // Purpose: Turns a filter corner into a one-pole smoothing factor
        // Luke Hinojosa: all of it
        */
        float smoothing(float corner)
        {
            return 1.0f - std::exp(-2.0f * PI * corner / (float)SAMPLE_RATE);
        }

        /*
        // Author(s): Luke Hinojosa
        // Purpose: Turns an easing time into a per-sample smoothing factor
        // Luke Hinojosa: all of it
        */
        float easing(float seconds)
        {
            return 1.0f - std::exp(-1.0f / (seconds * (float)SAMPLE_RATE));
        }

        // Shared with the audio thread, which only has a bare callback to work with
        struct Voice
        {
            std::atomic<float> loudnessGoal{ 0.0f };
            std::atomic<float> airGoal{ 1.0f };
            std::atomic<float> throttleGoal{ 0.0f };

            float loudness = 0.0f;
            float air = 1.0f;
            std::uint32_t seed = 22222;
            float brown = 0.0f;
            float rumble[2] = {};
            float roar[2] = {};
            float flutter = 0.0f;
            float crackle = 0.0f;
            float pink[3] = {};
            float lastPink = 0.0f;
            float hiss[2] = {};
            float lastThrottle = 0.0f;
            float puffAge = 1000.0f; // seconds since the last puff began
            float puffStrength = 0.0f;
            bool cutting = false; // the throttle snapped shut, so the sound is fading out
            float cutFrom = 0.0f; // how loud it was when it snapped shut
            float cutAge = 0.0f;
            float breath[2] = {};
            float breathFloor = 0.0f;
            float pop[2] = {};
        };
        Voice gVoice;

        /*
        // Author(s): Luke Hinojosa
        // Purpose: A random value from -1 to 1
        // Luke Hinojosa: all of it
        */
        float whiteNoise(std::uint32_t& seed)
        {
            seed ^= seed << 13;
            seed ^= seed >> 17;
            seed ^= seed << 5;
            return (float)seed / 2147483648.0f - 1.0f;
        }

        /*
        // Author(s): Luke Hinojosa
        // Purpose: Fills the stream with the next stretch of engine noise
        // Luke Hinojosa: all of it
        */
        void fillSound(void* pBuffer, unsigned int frames)
        {
            static const float loudnessEase = easing(LOUDNESS_EASE);
            static const float airEase = easing(AIR_EASE);
            static const float rumbleStep = smoothing(RUMBLE_CORNER);
            static const float roarStep = smoothing(ROAR_CORNER);
            static const float flutterStep = smoothing(FLUTTER_CORNER);
            static const float crackleStep = smoothing(CRACKLE_CORNER);
            static const float hissTopStep = smoothing(HISS_TOP);
            static const float breathTopStep = smoothing(BREATH_TOP);
            static const float breathBottomStep = smoothing(BREATH_BOTTOM);
            static const float popStep = smoothing(POP_CORNER);

            Voice& v = gVoice;
            const float loudnessGoal = v.loudnessGoal.load(std::memory_order_relaxed);
            const float airGoal = v.airGoal.load(std::memory_order_relaxed);
            const float throttleGoal = v.throttleGoal.load(std::memory_order_relaxed);
            const float jump = throttleGoal - v.lastThrottle;
            v.lastThrottle = throttleGoal;
            if (jump >= PUFF_JUMP)
            {
                v.puffAge = 0.0f;
                v.puffStrength = jump * jump;
                v.cutting = false;
            }
            else if (jump <= -PUFF_JUMP)
            {
                v.cutting = true;
                v.cutFrom = v.loudness;
                v.cutAge = 0.0f;
            }
            float* pOut = (float*)pBuffer;
            for (unsigned int i = 0; i < frames; i++)
            {
                if (v.cutting)
                {
                    const float left = std::max(0.0f, 1.0f - v.cutAge / CUT_FADE);
                    v.loudness = loudnessGoal + (v.cutFrom - loudnessGoal) * left;
                    v.cutAge += 1.0f / (float)SAMPLE_RATE;
                    v.cutting = left > 0.0f;
                }
                else
                {
                    v.loudness += (loudnessGoal - v.loudness) * loudnessEase;
                }
                v.air += (airGoal - v.air) * airEase;
                const float white = whiteNoise(v.seed);

                // Deep rumble from noise that wanders, and a rougher roar above it
                v.brown = v.brown * 0.995f + white * 0.05f;
                v.rumble[0] += (v.brown - v.rumble[0]) * rumbleStep;
                v.rumble[1] += (v.rumble[0] - v.rumble[1]) * rumbleStep;
                v.roar[0] += (white - v.roar[0]) * roarStep;
                v.roar[1] += (v.roar[0] - v.roar[1]) * roarStep;

                // Slow surges and quick shudders in its strength, like a flame tearing through the air
                v.flutter += (white - v.flutter) * flutterStep;
                v.crackle += (whiteNoise(v.seed) - v.crackle) * crackleStep;
                const float shake = std::max(0.0f, 1.0f + FLUTTER_DEPTH * v.flutter * FLUTTER_SCALE +
                                                       CRACKLE_DEPTH * v.crackle * CRACKLE_SCALE);
                const float thick = (RUMBLE_MIX * v.rumble[1] * RUMBLE_SCALE + ROAR_MIX * v.roar[1] * ROAR_SCALE) *
                                    shake * AIR_VOLUME;

                // Blue noise moved a few octaves down: pink noise with its lows thinned out, then everything above
                // the low mids rolled away
                v.pink[0] = 0.99765f * v.pink[0] + white * 0.0990460f;
                v.pink[1] = 0.96300f * v.pink[1] + white * 0.2965164f;
                v.pink[2] = 0.57000f * v.pink[2] + white * 1.0526913f;
                const float pink = v.pink[0] + v.pink[1] + v.pink[2] + white * 0.1848f;
                const float blue = pink - v.lastPink;
                v.lastPink = pink;
                v.hiss[0] += (blue - v.hiss[0]) * hissTopStep;
                v.hiss[1] += (v.hiss[0] - v.hiss[1]) * hissTopStep;
                const float thin = v.hiss[1] * HISS_SCALE * VACUUM_VOLUME;

                // A low burst for the "p" and then the "fff"
                const float burst = std::exp(-v.puffAge / POP_FADE);
                const float hiss = (1.0f - std::exp(-v.puffAge / OPEN_RISE)) * std::exp(-v.puffAge / OPEN_FADE);
                v.breath[0] += (white - v.breath[0]) * breathTopStep;
                v.breath[1] += (v.breath[0] - v.breath[1]) * breathTopStep;
                v.breathFloor += (v.breath[1] - v.breathFloor) * breathBottomStep;
                v.pop[0] += (white - v.pop[0]) * popStep;
                v.pop[1] += (v.pop[0] - v.pop[1]) * popStep;
                v.puffAge += 1.0f / (float)SAMPLE_RATE;
                const float puff = v.puffStrength * (1.0f - v.air) *
                                   ((v.breath[1] - v.breathFloor) * BREATH_SCALE * BREATH_VOLUME * hiss +
                                    v.pop[1] * POP_SCALE * POP_VOLUME * burst);

                const float mixed = v.loudness * (v.air * thick + (1.0f - v.air) * thin) + puff;
                pOut[i] = std::tanh(mixed); // rounds off peaks instead of clipping
            }
        }
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Opens the stream and starts it playing silently
    // Luke Hinojosa: all of it
    */
    void EngineSound::init()
    {
        if (mPlaying || !IsAudioDeviceReady())
        {
            return;
        }
        gVoice.loudnessGoal = 0.0f;
        gVoice.loudness = 0.0f;
        gVoice.throttleGoal = 0.0f;
        gVoice.lastThrottle = 0.0f;
        gVoice.puffAge = 1000.0f;
        SetAudioStreamBufferSizeDefault(BUFFER_FRAMES);
        mStream = LoadAudioStream(SAMPLE_RATE, 32, 1);
        SetAudioStreamBufferSizeDefault(0);
        if (!IsAudioStreamValid(mStream))
        {
            return;
        }
        SetAudioStreamCallback(mStream, fillSound);
        PlayAudioStream(mStream);
        mPlaying = true;
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Stops and frees the stream
    // Luke Hinojosa: all of it
    */
    void EngineSound::unload()
    {
        if (!mPlaying)
        {
            return;
        }
        StopAudioStream(mStream);
        UnloadAudioStream(mStream);
        mStream = {};
        mPlaying = false;
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Sets how loud the engines are, their throttle, and how thick the air around them is
    // Luke Hinojosa: all of it
    */
    void EngineSound::set(float loudness, float throttle, float air)
    {
        gVoice.throttleGoal.store(std::clamp(throttle, 0.0f, 1.0f), std::memory_order_relaxed);
        gVoice.loudnessGoal.store(std::clamp(loudness, 0.0f, 1.0f), std::memory_order_relaxed);
        gVoice.airGoal.store(std::clamp(air, 0.0f, 1.0f), std::memory_order_relaxed);
    }
}
