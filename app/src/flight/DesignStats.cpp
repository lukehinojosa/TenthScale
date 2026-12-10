#include "flight/DesignStats.h"

#include <algorithm>
#include <cmath>

namespace tenth
{
    /*
    // Author(s): Luke Hinojosa
    // Purpose: How deep each part sits in its section
    // Luke Hinojosa: all of it
    */
    std::vector<int> sectionDepths(const RocketDesign& design)
    {
        // Parents come before children, so each part's depth builds on its parent's
        std::vector<int> depths(design.partCount(), 0);
        for (PartIndex i = 0; i < design.partCount(); i++)
        {
            const PlacedPart& placed = design.part(i);
            const int parentDepth = placed.parent == NO_PART ? 0 : depths[placed.parent];
            depths[i] = parentDepth + (placed.pDefinition->separates ? 1 : 0);
        }
        return depths;
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Where each section starts
    // Luke Hinojosa: all of it
    */
    std::vector<PartIndex> sectionStarts(const RocketDesign& design)
    {
        std::vector<PartIndex> starts(design.partCount(), 0);
        for (PartIndex i = 0; i < design.partCount(); i++)
        {
            const PlacedPart& placed = design.part(i);
            starts[i] = placed.parent == NO_PART || placed.pDefinition->separates ? i : starts[placed.parent];
        }
        return starts;
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Where air pushes on the rocket on average
    // Luke Hinojosa: all of it
    */
    Vec3d centerOfPressure(const RocketDesign& design)
    {
        Vec3d weighted;
        double totalArea = 0.0;
        for (PartIndex i = 0; i < design.partCount(); i++)
        {
            const PlacedPart& placed = design.part(i);
            const PartShape& shape = placed.shape;
            const double area =
                shape.kind == ShapeKind::Box ? shape.height * shape.span : shape.height * (shape.topDiameter + shape.bottomDiameter) * 0.5;
            weighted += placed.position * area;
            totalArea += area;
        }
        return totalArea > 0.0 ? weighted / totalArea : Vec3d{};
    }

    namespace
    {
        /*
        // Author(s): Luke Hinojosa
        // Purpose: Efficiency of engines firing together
        // Luke Hinojosa: all of it
        */
        // Engines firing together act like one engine whose efficiency weighs each by its share of the fuel flow
        double combinedIsp(double totalThrust, double flowSum)
        {
            return flowSum > 0.0 ? totalThrust / flowSum : 0.0;
        }

        /*
        // Author(s): Luke Hinojosa
        // Purpose: Speed change from burning fuel
        // Luke Hinojosa: all of it
        */
        double rocketEquation(double isp, double startMass, double endMass)
        {
            if (isp <= 0.0 || endMass <= 0.0 || startMass <= endMass)
            {
                return 0.0;
            }
            return isp * STANDARD_GRAVITY * std::log(startMass / endMass);
        }

        /*
        // Author(s): Luke Hinojosa
        // Purpose: Drops a decoupler and what hangs off it
        // Luke Hinojosa: all of it
        */
        // Drops the decoupler and everything attached through it; children come after parents, so one pass does it
        void detach(const RocketDesign& design, PartIndex decoupler, std::vector<bool>& attached)
        {
            std::vector<bool> dropped(design.partCount(), false);
            for (PartIndex i = decoupler; i < design.partCount(); i++)
            {
                const PartIndex parent = design.part(i).parent;
                dropped[i] = i == decoupler || (parent != NO_PART && dropped[parent]);
                if (dropped[i])
                {
                    attached[i] = false;
                }
            }
        }
    }

    namespace
    {
        /*
        // Author(s): Luke Hinojosa
        // Purpose: Works out each stage's speed change and thrust
        // Luke Hinojosa: all of it
        */
        // Stages before firstStage have already fired; the one just before it is what's burning now, so it lights
        // nothing new but still counts
        DesignStats simulateStages(const RocketDesign& design, double surfaceGravity, std::vector<double> fuel, std::vector<bool> lit,
                                   int firstStage)
        {
            DesignStats stats;
            if (design.empty())
            {
                return stats;
            }
            stats.centerOfMass = design.centerOfMass();
            stats.centerOfPressure = centerOfPressure(design);
            stats.stable = stats.centerOfPressure.y <= stats.centerOfMass.y;

            const std::vector<PartIndex> starts = sectionStarts(design);
            std::vector<bool> attached(design.partCount(), true);
            stats.stages.resize(std::max(0, firstStage - 1));

            for (int stageIndex = std::max(0, firstStage - 1); stageIndex < design.stageCount(); stageIndex++)
            {
                StageStats stage;
                const std::vector<PartIndex> fired = stageIndex >= firstStage ? design.partsInStage(stageIndex) : std::vector<PartIndex>{};
                for (PartIndex i : fired)
                {
                    const PartDefinition& definition = *design.part(i).pDefinition;
                    if (definition.separates && attached[i])
                    {
                        if (stage.decoupler == NO_PART)
                        {
                            stage.decoupler = i;
                        }
                        detach(design, i, attached);
                    }
                    if (definition.isEngine())
                    {
                        lit[i] = true;
                        stats.hasEngines = true;
                    }
                }

                // Lit engines burn whatever fuel is left in their sections
                std::vector<PartIndex> burningSections;
                double flowVacuum = 0.0;
                double flowSeaLevel = 0.0;
                for (PartIndex i = 0; i < design.partCount(); i++)
                {
                    const PartDefinition& definition = *design.part(i).pDefinition;
                    if (!lit[i] || !attached[i])
                    {
                        continue;
                    }
                    bool hasFuel = false;
                    for (PartIndex j = 0; j < design.partCount(); j++)
                    {
                        hasFuel = hasFuel || (attached[j] && starts[j] == starts[i] && fuel[j] > 0.0);
                    }
                    if (!hasFuel)
                    {
                        continue;
                    }
                    const double thrustSeaLevel = definition.thrustVacuum * definition.ispSeaLevel / definition.ispVacuum;
                    stage.engines.push_back(i);
                    stage.thrustVacuum += definition.thrustVacuum;
                    stage.thrustSeaLevel += thrustSeaLevel;
                    flowVacuum += definition.thrustVacuum / definition.ispVacuum;
                    flowSeaLevel += thrustSeaLevel / definition.ispSeaLevel;
                    if (std::find(burningSections.begin(), burningSections.end(), starts[i]) == burningSections.end())
                    {
                        burningSections.push_back(starts[i]);
                    }
                }

                for (PartIndex i = 0; i < design.partCount(); i++)
                {
                    if (!attached[i])
                    {
                        continue;
                    }
                    stage.startMass += design.part(i).dryMass() + fuel[i];
                    if (std::find(burningSections.begin(), burningSections.end(), starts[i]) != burningSections.end())
                    {
                        stage.fuelMass += fuel[i];
                        fuel[i] = 0.0;
                    }
                }
                stage.endMass = stage.startMass - stage.fuelMass;
                stage.ispVacuum = combinedIsp(stage.thrustVacuum, flowVacuum);
                stage.ispSeaLevel = combinedIsp(stage.thrustSeaLevel, flowSeaLevel);
                stage.deltaVVacuum = rocketEquation(stage.ispVacuum, stage.startMass, stage.endMass);
                stage.deltaVSeaLevel = rocketEquation(stage.ispSeaLevel, stage.startMass, stage.endMass);
                stage.twrSeaLevel = stage.thrustSeaLevel / (stage.startMass * surfaceGravity);
                if (!stage.engines.empty() && stats.liftoffTwr <= 0.0)
                {
                    stats.liftoffTwr = stage.twrSeaLevel;
                }
                stats.totalDeltaVVacuum += stage.deltaVVacuum;
                stats.stages.push_back(stage);
            }
            return stats;
        }
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Stage stats for a design
    // Luke Hinojosa: all of it
    */
    DesignStats computeStats(const RocketDesign& design, double surfaceGravity)
    {
        std::vector<double> fuel;
        for (PartIndex i = 0; i < design.partCount(); i++)
        {
            fuel.push_back(design.part(i).pDefinition->fuelMass);
        }
        return simulateStages(design, surfaceGravity, fuel, std::vector<bool>(design.partCount(), false), 0);
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Stage stats for a flying vehicle
    // Luke Hinojosa: all of it
    */
    DesignStats computeStats(const Vehicle& vehicle, double surfaceGravity)
    {
        return simulateStages(vehicle.design, surfaceGravity, vehicle.fuel, vehicle.lit, vehicle.nextStage);
    }
}
