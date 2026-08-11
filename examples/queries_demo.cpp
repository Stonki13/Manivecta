#include <manivecta/manivecta.h>

#include <cstdio>
#include <vector>

int main() {
    manivecta::World world(manivecta::BackendType::Cpu);
    world.addStaticPlane({0, 1, 0}, 0.0f);
    world.addBox({0, 1, 0}, {0.5f, 0.5f, 0.5f}, 1.0f);
    world.step(0.0f);

    const manivecta::RayHit ray = world.rayCast({0, 4, 0}, {0, -1, 0}, 10.0f);
    std::vector<manivecta::BodyId> overlaps;
    world.overlapSphere({0, 1, 0}, 1.0f, overlaps);
    const manivecta::ShapeCastHit cast =
        world.sphereCast({0, 4, 0}, 0.25f, {0, -1, 0}, 10.0f);

    const bool ok = ray.hit && cast.hit && !overlaps.empty();
    std::printf("queries_demo: %s\n", ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}
