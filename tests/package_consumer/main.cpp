#include <manivecta/manivecta.h>

#include <cmath>
#include <cstdio>
#include <vector>

int main() {
    manivecta::World world(manivecta::BackendType::Cpu);
    world.addStaticPlane({0.0f, 1.0f, 0.0f}, 0.0f);
    const manivecta::BodyId wall = world.addBox({3.0f, 1.0f, 0.0f},
                                            {0.25f, 1.0f, 1.0f}, 0.0f);
    const manivecta::BodyId sphere = world.addSphere({0.0f, 2.0f, 0.0f}, 0.5f, 1.0f);
    world.setLinearVelocity(sphere, {2.0f, 0.0f, 0.0f});

    manivecta::CharacterController controller(world);
    controller.SetPosition({-1.0f, 1.21f, 0.0f});
    const manivecta::CharacterControllerResult character = controller.Move({0.25f, 0.0f, 0.0f});

    for (int frame = 0; frame < 180; ++frame) {
        world.step(1.0f / 60.0f);
    }

    const manivecta::WorldSnapshot snapshot = world.saveSnapshot();
    const manivecta::Body beforeRestore = world.bodyState(sphere);
    world.step(1.0f / 60.0f);
    world.restoreSnapshot(snapshot);
    const manivecta::Body afterRestore = world.bodyState(sphere);

    const manivecta::RayHit hit = world.rayCast({0.0f, 1.0f, 0.0f}, {1.0f, 0.0f, 0.0f}, 10.0f);
    std::vector<manivecta::BodyId> nearby;
    world.overlapSphere({0.0f, 1.0f, 0.0f}, 5.0f, nearby);
    const bool finite = std::isfinite(afterRestore.position.x) &&
                        std::isfinite(afterRestore.position.y) &&
                        std::isfinite(character.finalPosition.x);
    const bool restored = manivecta::length(beforeRestore.position - afterRestore.position) < 1.0e-6f;

    if (!world.isValid(sphere) || !world.isValid(wall) || !finite || !restored ||
        !hit.hit || nearby.empty() || manivecta::versionString()[0] == '\0') {
        std::fputs("installed Manivecta package consumer failed\n", stderr);
        return 1;
    }
    std::puts("installed Manivecta package consumer passed");
    return 0;
}
