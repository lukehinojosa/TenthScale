#pragma once

#include <raylib.h>

namespace tenth
{
    // The engines' roar, made from filtered noise as it plays: a rough rumble in thick air, a soft blue-noise hiss
    // in vacuum, and a puff of gas when the throttle snaps open in thin air.
    class EngineSound
    {
    public:
        void init();
        void unload();

        // How loud, from 0 to 1, the throttle of the burning engines, and how thick the air is, where 1 is sea level
        // and 0 is vacuum. The sound eases toward these, so it can be set once a frame.
        void set(float loudness, float throttle, float air);

    private:
        AudioStream mStream{};
        bool mPlaying = false;
    };
}
