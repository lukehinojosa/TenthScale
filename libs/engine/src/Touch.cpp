#include "engine/Touch.h"

#include <algorithm>

#include <raymath.h>

#include "engine/Display.h"

#ifdef __EMSCRIPTEN__
#include <emscripten/em_js.h>

// Captured before GLFW and raylib, which would take a second finger for the right mouse button. A finger that has
// lifted stays in the list until it's been read, so a quick tap between two frames isn't missed.
EM_JS(void, jsListenForTouch, (), {
    var canvas = Module['canvas'];
    var fingers = Module['fingers'] = [];
    var nextId = 0;
    var handle = function(event) {
        event.preventDefault();
        event.stopImmediatePropagation();
        for (var i = 0; i < event.changedTouches.length; i++) {
            var changed = event.changedTouches[i];
            var finger = fingers.find(function(f) { return !f.lifted && f.browserId === changed.identifier; });
            if (event.type === 'touchstart' && !finger) {
                finger = { browserId: changed.identifier, id: nextId++, lifted: false };
                fingers.push(finger);
            }
            if (finger) {
                finger.x = changed.clientX;
                finger.y = changed.clientY;
                finger.lifted = event.type === 'touchend' || event.type === 'touchcancel';
            }
        }
    };
    ['touchstart', 'touchmove', 'touchend', 'touchcancel'].forEach(function(type) {
        canvas.addEventListener(type, handle, { capture: true, passive: false });
    });
});

EM_JS(int, jsTouchIsPrimary, (), {
    return window.matchMedia('(pointer: coarse)').matches ? 1 : 0;
});

EM_JS(int, jsReadFingers, (float* pOut, int limit), {
    var fingers = Module['fingers'];
    var box = Module['canvas'].getBoundingClientRect();
    var count = Math.min(fingers.length, limit);
    for (var i = 0; i < count; i++) {
        HEAPF32[(pOut >> 2) + i * 3] = fingers[i].id;
        HEAPF32[(pOut >> 2) + i * 3 + 1] = (fingers[i].x - box.left) / box.width;
        HEAPF32[(pOut >> 2) + i * 3 + 2] = (fingers[i].y - box.top) / box.height;
    }
    Module['fingers'] = fingers;
    for (var i = fingers.length - 1; i >= 0; i--) {
        if (fingers[i].lifted) {
            fingers.splice(i, 1);
        }
    }
    return count;
});

EM_JS(void, jsMouse, (const char* pType, float x, float y), {
    var canvas = Module['canvas'];
    var box = canvas.getBoundingClientRect();
    canvas.dispatchEvent(new MouseEvent(UTF8ToString(pType), {
        bubbles: true, cancelable: true, button: 0, clientX: box.left + x * box.width, clientY: box.top + y * box.height
    }));
});

EM_JS(int, jsAskForText, (const char* pPrompt, const char* pCurrent, char* pOut, int size), {
    var answer = window.prompt(UTF8ToString(pPrompt), UTF8ToString(pCurrent));
    if (answer === null) {
        return 0;
    }
    stringToUTF8(answer, pOut, size);
    return 1;
});
EM_JS_DEPS(tenthTouch, "$UTF8ToString,$stringToUTF8");
#endif

namespace engine
{
    namespace
    {
        constexpr double PRESS_DELAY = 0.08; // seconds a finger waits for a second one before it presses
        constexpr float MOVE_SLOP = 6.0f; // GUI units a finger moves before it's a drag

#ifdef __EMSCRIPTEN__
        bool sameState(const Touch::Pointer& a, const Touch::Pointer& b)
        {
            return a.visible == b.visible && a.down == b.down && a.position.x == b.position.x && a.position.y == b.position.y;
        }
#endif
    }

    void Touch::addZone(int zone, Rectangle area)
    {
        mZones.push_back({ zone, area });
    }

    const Touch::Finger* Touch::inZone(int zone) const
    {
        const auto it = std::find_if(mFingers.begin(), mFingers.end(), [zone](const Finger& finger) { return finger.zone == zone; });
        return it != mFingers.end() ? &*it : nullptr;
    }

    void Touch::update(const std::vector<Contact>& contacts, double dt)
    {
        updateFingers(contacts, dt);
        mZones.clear();

        std::vector<Finger*> loose;
        for (Finger& finger : mFingers)
        {
            if (finger.zone < 0)
            {
                loose.push_back(&finger);
            }
        }
        mDrag = {};
        mSlide = {};
        mPinch = 1.0f;
        updatePointer(loose);
        if (loose.size() >= 2)
        {
            const Finger& a = *loose[0];
            const Finger& b = *loose[1];
            mSlide = Vector2Scale(Vector2Add(a.delta, b.delta), 0.5f);
            const float before = Vector2Distance(Vector2Subtract(a.position, a.delta), Vector2Subtract(b.position, b.delta));
            const float now = Vector2Distance(a.position, b.position);
            if (before > 1.0f && now > 1.0f)
            {
                mPinch = now / before;
            }
        }
    }

    void Touch::updateFingers(const std::vector<Contact>& contacts, double dt)
    {
        for (Finger& finger : mFingers)
        {
            finger.present = false;
        }
        for (const Contact& contact : contacts)
        {
            const auto it = std::find_if(mFingers.begin(), mFingers.end(), [&](const Finger& finger) { return finger.id == contact.id; });
            if (it != mFingers.end())
            {
                it->delta = Vector2Subtract(contact.position, it->position);
                it->position = contact.position;
                it->age += dt;
                it->present = true;
                continue;
            }
            Finger finger;
            finger.id = contact.id;
            finger.start = contact.position;
            finger.position = contact.position;
            for (const Zone& zone : mZones)
            {
                if (CheckCollisionPointRec(contact.position, zone.area))
                {
                    finger.zone = zone.id;
                    break;
                }
            }
            mFingers.push_back(finger);
        }
        std::erase_if(mFingers, [](const Finger& finger) { return !finger.present; });
    }

    void Touch::updatePointer(const std::vector<Finger*>& loose)
    {
        const auto held = std::find_if(loose.begin(), loose.end(), [this](const Finger* pFinger) { return pFinger->id == mPointerId; });
        const Finger* pFinger = held != loose.end() ? *held : nullptr;
        switch (mState)
        {
        case State::Idle:
        {
            mPointer.visible = false;
            mPointer.down = false;
            const auto fresh = std::find_if(loose.begin(), loose.end(), [](const Finger* pCandidate) { return !pCandidate->spent; });
            if (fresh == loose.end())
            {
                break;
            }
            // It only points for now, so the GUI knows what's under it before it presses
            mPointerId = (*fresh)->id;
            mPointer.position = (*fresh)->position;
            mPointer.visible = true;
            mState = loose.size() > 1 ? State::Gesture : State::Waiting;
            break;
        }
        case State::Waiting:
            if (pFinger == nullptr)
            {
                mPointer.down = true;
                mState = State::Tapping;
            }
            else if (loose.size() > 1)
            {
                mState = State::Gesture;
            }
            else if (pFinger->age >= PRESS_DELAY || Vector2Distance(pFinger->position, pFinger->start) > MOVE_SLOP)
            {
                // Pressed where it landed, so a drag picks up what was under the finger rather than where it got to
                mPointer.down = true;
                mState = State::Pressed;
            }
            break;
        case State::Tapping:
            mPointer.down = false;
            mState = State::Idle;
            break;
        case State::Pressed:
            if (pFinger == nullptr)
            {
                mPointer.down = false;
                mState = State::Idle;
                break;
            }
            if (loose.size() == 1)
            {
                mDrag = Vector2Subtract(pFinger->position, mPointer.position);
            }
            mPointer.position = pFinger->position;
            break;
        case State::Gesture:
            if (loose.empty())
            {
                mState = State::Idle;
                mPointer.visible = false;
            }
            break;
        }
        if (mState == State::Pressed || mState == State::Gesture)
        {
            for (Finger* pSpent : loose)
            {
                pSpent->spent = true;
            }
        }
    }

    Touch& touch()
    {
        static Touch instance;
        return instance;
    }

    void listenForTouch()
    {
#ifdef __EMSCRIPTEN__
        jsListenForTouch();
        touch().setPrimary(jsTouchIsPrimary() != 0);
#endif
    }

    void pollTouch(double dt)
    {
#ifdef __EMSCRIPTEN__
        constexpr int LIMIT = 10;
        float values[LIMIT * 3];
        const int count = jsReadFingers(values, LIMIT);
        const float width = (float)GetScreenWidth() / uiScale();
        const float height = (float)GetScreenHeight() / uiScale();
        std::vector<Touch::Contact> contacts;
        for (int i = 0; i < count; i++)
        {
            contacts.push_back({ (int)values[i * 3], { values[i * 3 + 1] * width, values[i * 3 + 2] * height } });
        }

        const Touch::Pointer before = touch().pointer();
        touch().update(contacts, dt);
        const Touch::Pointer& now = touch().pointer();
        if (sameState(before, now))
        {
            return;
        }
        // Nothing is pointed at between touches, so the mouse waits well off the screen
        const Vector2 at = now.visible ? Vector2{ now.position.x / width, now.position.y / height } : Vector2{ -10.0f, -10.0f };
        jsMouse("mousemove", at.x, at.y);
        if (now.down != before.down)
        {
            jsMouse(now.down ? "mousedown" : "mouseup", at.x, at.y);
        }
#else
        (void)dt;
#endif
    }

    bool askForText(const char* prompt, std::string& text)
    {
#ifdef __EMSCRIPTEN__
        char answer[256] = {};
        if (jsAskForText(prompt, text.c_str(), answer, sizeof(answer)) == 0)
        {
            return false;
        }
        text = answer;
        return true;
#else
        (void)prompt;
        (void)text;
        return false;
#endif
    }
}
