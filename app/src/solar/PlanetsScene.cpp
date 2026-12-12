#include "solar/PlanetsScene.h"

#include <random>

#include <imgui.h>
#include <raymath.h>
#include <cmath>

#include <engine/Conversions.h>
#include <engine/Touch.h>

#include "shared/SceneNames.h"
#include "shared/TouchGui.h"

using namespace tenth;
        constexpr int ROOM_SIZE = 170;
        constexpr cyclone::real PLANET_RADIUS = 10;
        constexpr cyclone::real PLANET_MASS = 6000;
        constexpr cyclone::real SUN_RADIUS = 14;
        constexpr cyclone::real SUN_MASS = 200000000;
        constexpr cyclone::real ORBIT_SPEED = 1.75; // sideways speed per metre from the sun at launch
        constexpr cyclone::real CLICK_FORCE = 1000000;
        constexpr int MAX_CONTACTS = 1000;
        constexpr double PUSH = 300.0; // how hard the mouse pushes
        constexpr double SPRING = 2.0; // how hard a planet is pulled back to its orbit
        constexpr double DAMPING = 0.8; // how quickly it stops swinging
        constexpr float CLICK_RADIUS = 12.0f; // bigger than the small planets so they're easier to click

        /*
        // Author(s): Luke Hinojosa
        // Purpose: The shared random engine
        // Luke Hinojosa: all of it
        */
        std::mt19937& randomEngine()
        {
            static std::mt19937 engine(std::random_device{}());
            return engine;
        }

        /*
        // Author(s): Luke Hinojosa
        // Purpose: Random whole number in a range
        // Luke Hinojosa: all of it
        */
        int randomBetween(int low, int high)
        {
            return std::uniform_int_distribution<int>(low, high)(randomEngine());
        }

        /*
        // Author(s): Luke Hinojosa
        // Purpose: Pushes a coordinate away from the sun
        // Luke Hinojosa: all of it
        */
        // Pushes a coordinate near the sun out by half the room, so no planet starts inside it
        cyclone::real awayFromCentre(cyclone::real value)
        {
            if (value >= 0 && value < ROOM_SIZE / 3)
            {
                return value + ROOM_SIZE / 2;
            }
            if (value < 0 && value > -ROOM_SIZE / 3)
            {
                return value - ROOM_SIZE / 2;
            }
            return value;
        }

        /*
        // Author(s): Luke Hinojosa
        // Purpose: Draws a mesh as wires
        // Luke Hinojosa: all of it
        */
        // Outlines every triangle with lines, since the web build's graphics have no wireframe mode
        void drawWires(const Mesh& mesh, const Matrix& transform, Color color)
        {
            const int cornerCount = mesh.indices != nullptr ? mesh.triangleCount * 3 : mesh.vertexCount;
            auto corner = [&](int i)
            {
                const int vertex = mesh.indices != nullptr ? mesh.indices[i] : i;
                const Vector3 local = { mesh.vertices[vertex * 3], mesh.vertices[vertex * 3 + 1], mesh.vertices[vertex * 3 + 2] };
                return Vector3Transform(local, transform);
            };
            for (int i = 0; i + 2 < cornerCount; i += 3)
            {
                const Vector3 a = corner(i);
                const Vector3 b = corner(i + 1);
                const Vector3 c = corner(i + 2);
                DrawLine3D(a, b, color);
                DrawLine3D(b, c, color);
                DrawLine3D(c, a, color);
            }
        }
    
    /*
    // Author(s): Luke Hinojosa, Calvin Williams
    // Purpose: Sets up the planet sandbox
    // Luke Hinojosa: the rest
    // Calvin Williams: the solar system and the planet pushes
    */
    PlanetsScene::PlanetsScene(const SolarSystem& system) : mSystem(system), mContacts(MAX_CONTACTS)
    {
        mPushes.resize(mSystem.getBodyCount());

        mCollisionData.contactArray = mContacts.data();
        mResolver.restitution = mRestitution;
        for (int i = 0; i < PLANET_COUNT; i++)
        {
            addBody(i, PLANET_RADIUS, PLANET_MASS, randomPosition());
        }
        addBody(SUN, SUN_RADIUS, SUN_MASS, cyclone::Vector3(0, 0, 0));
        launch();

        
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Adds a planet body
    // Luke Hinojosa: all of it
    */
    void PlanetsScene::addBody(int index, cyclone::real radius, cyclone::real mass, cyclone::Vector3 position)
    {
        Body& body = mBodies[index];
        body.rigidBody.setPosition(position);
        body.rigidBody.setMass(mass);
        const cyclone::real inertia = 0.4 * mass * radius * radius;
        cyclone::Matrix3 tensor;
        tensor.setDiagonal(inertia, inertia, inertia);
        body.rigidBody.setInertiaTensor(tensor);
        body.rigidBody.setAcceleration(cyclone::Vector3(0, 0, 0));
        body.rigidBody.setLinearDamping(1);
        body.rigidBody.setCanSleep(false);
        body.collider.radius = radius;
        body.collider.pBody = &body.rigidBody;
        body.collider.updateInternals();
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Random starting position
    // Luke Hinojosa: all of it
    */
    cyclone::Vector3 PlanetsScene::randomPosition()
    {
        const cyclone::real x = awayFromCentre(randomBetween(-ROOM_SIZE, ROOM_SIZE));
        const cyclone::real y = randomBetween(-ROOM_SIZE, ROOM_SIZE) / 4;
        const cyclone::real z = awayFromCentre(randomBetween(-ROOM_SIZE, ROOM_SIZE));
        return cyclone::Vector3(x, y, z);
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Sends the planets round the sun
    // Luke Hinojosa: all of it
    */
    // Sends each planet sideways around the sun, faster the further out it is, with a random tilt
    void PlanetsScene::launch()
    {
        const cyclone::Vector3 sun = mBodies[SUN].rigidBody.getPosition();
        for (int i = 0; i < PLANET_COUNT; i++)
        {
            const cyclone::Vector3 offset = mBodies[i].rigidBody.getPosition() - sun;
            const cyclone::real tilt = randomBetween(-15, 15);
            mBodies[i].rigidBody.setLinearVelocity(cyclone::Vector3(-offset.z * ORBIT_SPEED, tilt, offset.x * ORBIT_SPEED));
        }
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Puts the planets back at the start
    // Luke Hinojosa: all of it
    */
    void PlanetsScene::resetPositions()
    {
        for (int i = 0; i < PLANET_COUNT; i++)
        {
            mBodies[i].rigidBody.setPosition(randomPosition());
            mBodies[i].collider.updateInternals();
        }
        launch();
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Loads the planet models
    // Luke Hinojosa: all of it
    */
    // The models need the window's graphics context, so they're made on first entry
    void PlanetsScene::onLoad()
    {
        mPlanetModel = LoadModelFromMesh(GenMeshSphere((float)PLANET_RADIUS, 16, 16));
        mSunModel = LoadModelFromMesh(GenMeshSphere((float)SUN_RADIUS, 16, 16));
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Frees the planet models
    // Luke Hinojosa: all of it
    */
    void PlanetsScene::onUnload()
    {
        UnloadModel(mPlanetModel);
        UnloadModel(mSunModel);
    }

    /*
    // Author(s): Luke Hinojosa, Calvin Williams
    // Purpose: Resets the camera and planets
    // Luke Hinojosa: the rest
    // Calvin Williams: the camera's start
    */
    void PlanetsScene::onEnter()
    {
        getCamera().position = { 0.0f, 400.0f, 500.0f };
        getCamera().target = { 0.0f, 0.0f, 0.0f };
        getCamera().up = { 0.0f, 1.0f, 0.0f };
        getCamera().fovy = 45.0f;
        getCamera().projection = CAMERA_PERSPECTIVE;
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Pulls the planets together by gravity
    // Luke Hinojosa: all of it
    */
    // Every body pulls each planet toward it; the sun is held in place
    void PlanetsScene::applyGravity()
    {
        for (int i = 0; i < PLANET_COUNT; i++)
        {
            cyclone::RigidBody& planet = mBodies[i].rigidBody;
            for (int j = 0; j < PLANET_COUNT + 1; j++)
            {
                if (i == j)
                {
                    continue;
                }
                const cyclone::Vector3 difference = mBodies[j].rigidBody.getPosition() - planet.getPosition();
                cyclone::Vector3 direction = difference;
                direction.normalise();
                const cyclone::real inverseSquare = 1 / difference.squareMagnitude();
                planet.addForceAtPoint(difference * inverseSquare * mBodies[j].rigidBody.getMass(), direction * -1);
            }
        }
    }

    /*
    // Author(s): Luke Hinojosa, Calvin Williams
    // Purpose: Pushes a clicked planet
    // Luke Hinojosa: the rest
    // Calvin Williams: finding planets by where they are drawn
    */
    // Holding the left mouse on a planet pushes it away from the camera
    void PlanetsScene::pushClickedPlanet(double dt)
    {
        if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT) || ImGui::GetIO().WantCaptureMouse)
        {
            return;
        }
        const Ray ray = GetScreenToWorldRay(GetMousePosition(), getCamera());
        for (BodyId id = 0; id < mSystem.getBodyCount(); id++)
        {
            const Vec3d at = drawnPosition(id);
            const RayCollision hit = GetRayCollisionSphere(ray, { (float)at.x, (float)at.y, (float)at.z }, CLICK_RADIUS);
            if (hit.hit)
            {
                mPushes[id].velocity += Vec3d{ ray.direction.x, ray.direction.y, ray.direction.z } * (PUSH * dt);
            }
        }
    }

    /*
    // Author(s): Luke Hinojosa, Calvin Williams
    // Purpose: Steps gravity, pushes, and collisions
    // Luke Hinojosa: the rest
    // Calvin Williams: solar system time and the springs back to orbit
    */
    void PlanetsScene::onFixedUpdate(double dt)
    {
        mTime += dt * mSpeed;
        applyGravity();
        pushClickedPlanet(dt);
        for (Push& push : mPushes)
        {
            push.velocity += (push.offset * -SPRING - push.velocity * DAMPING) * dt;
            push.offset += push.velocity * dt;
        }
        mBodies[SUN].rigidBody.setLinearVelocity(cyclone::Vector3(0, 0, 0));
        for (Body& body : mBodies)
        {
            body.rigidBody.integrate((cyclone::real)dt);
            body.collider.updateInternals();
            body.collider.overlapCount = 0;
        }

        mCollisionData.reset(MAX_CONTACTS);
        for (int i = 0; i < (int)mBodies.size(); i++)
        {
            for (int j = i + 1; j < (int)mBodies.size(); j++)
            {
                if (cyclone::CollisionTests::Generate(mBodies[i].collider, mBodies[j].collider, &mCollisionData) > 0)
                {
                    mBodies[i].collider.overlapCount++;
                    mBodies[j].collider.overlapCount++;
                }
            }
        }
        mResolver.restitution = mRestitution;
        mResolver.resolveContacts(mCollisionData.contactArray, mCollisionData.contactCount);
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Handles the camera
    // Luke Hinojosa: all of it
    */
    void PlanetsScene::onUpdate(double frameDt, double /*alpha*/)
    {
        mFlyCamera.update(getCamera(), (float)frameDt);
    }

    /*
    // Author(s): Calvin Williams
    // Purpose: Where a planet is drawn
    // Calvin Williams: all of it
    */
    Vec3d PlanetsScene::drawnPosition(BodyId id) const
    {
        const BodyId parent = mSystem.body(id).parent;
        if (parent == NO_BODY)
        {
            return {};
        }
        const Vec3d offset = mSystem.positionAt(id, mTime) - mSystem.positionAt(parent, mTime);
        return drawnPosition(parent) + offset.normalized() * (std::sqrt(offset.length()) / 1200.0) + mPushes[id].offset;
    }

    /*
    // Author(s): Luke Hinojosa, Calvin Williams
    // Purpose: Draws the planets
    // Luke Hinojosa: the rest
    // Calvin Williams: drawing the solar system's bodies
    */
    void PlanetsScene::onDraw3D()
    {
        ClearBackground(BLACK);
        for (BodyId id = 0; id < mSystem.getBodyCount(); id++)
        {
            const BodyInfo& info = mSystem.body(id);
            const Vec3d at = drawnPosition(id);
            const float radius = (float)(std::sqrt(info.radius) / 300.0);
            const Color color = info.parent == NO_BODY ? YELLOW : (info.name == "Earth" ? LIME : (info.name == "Jupiter" ? BROWN : (info.name == "Mars" ? ORANGE : LIGHTGRAY)));


            DrawSphere({ (float)at.x, (float)at.y, (float)at.z }, radius, color);

        }
    }

    /*
    // Author(s): Luke Hinojosa, Calvin Williams
    // Purpose: Draws the speed controls
    // Luke Hinojosa: the rest
    // Calvin Williams: the speed slider
    */
    void PlanetsScene::onGui()
    {
        const TouchStyle style;
        ImGui::Begin("Planets", nullptr, ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoSavedSettings);

        ImGui::Text("Speeed");
        ImGui::SetNextItemWidth(200.0f);
        ImGui::SliderFloat("##speed", &mSpeed, 0.0f, 1000000.0f);
        ImGui::TextDisabled(engine::touch().isPrimary() ? "Drag to look, pinch or slide two fingers to fly.\nHold a planet to push it."
                                                        : "Hold right mouse to look, WASD to fly.\nHold left mouse on a planet to push it.");
        if (ImGui::Button("Main menu", { 200.0f, 0.0f }))
        {
            switchTo(scenes::MENU);
        }
        ImGui::End();
    }

