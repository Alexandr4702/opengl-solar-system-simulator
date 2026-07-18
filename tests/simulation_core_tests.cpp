#include "world.h"

#include <cassert>
#include <cmath>
#include <stdexcept>
#include <thread>
#include <chrono>

int main()
{
    World world;
    BodyState star;
    BodyState planet;
    planet.postition = {10.0, 0.0, 0.0};

    world.addBody(1000.0, star);
    world.addBody(1.0, planet);

    assert(world.bodyCount() == 2);
    const auto snapshot = world.snapshot();
    assert(snapshot->size() == 2);
    assert((*snapshot)[1].state.postition.isApprox(planet.postition));

    world.setTimeScale(20000.0);
    assert(std::abs(world.getTimeScale() - 10000.0) < 1.0e-12);

    bool rejectedInvalidMass = false;
    try
    {
        world.addBody(0.0, BodyState{});
    }
    catch (const std::invalid_argument &)
    {
        rejectedInvalidMass = true;
    }
    assert(rejectedInvalidMass);

    world.StartSimulations();
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    const auto acceleratedSnapshot = world.snapshot();
    for (const BodySnapshot &body : *acceleratedSnapshot)
    {
        const BodyState &state = body.state;
        assert(state.postition.allFinite());
        assert(state.velocity.allFinite());
        assert(state.orientation.coeffs().allFinite());
    }
    return 0;
}
