#include <manivecta/manivecta.h>
#include <cstdio>

int main() {
    manivecta::World world(manivecta::BackendType::Cpu);
    world.addStaticPlane({0, 1, 0}, 0.0f);
    const manivecta::BodyId sensor = world.addBox({0, 1, 0}, {1, 0.1f, 1}, 0.0f);
    world.body(sensor).sensor = 1;
    world.addSphere({0, 3, 0}, 0.5f, 1.0f);
    int begins = 0, persists = 0;
    for (int i = 0; i < 180; ++i) {
        world.step(1.0f / 60.0f);
        for (const manivecta::ContactEvent& event : world.contactEvents()) {
            begins += event.type == manivecta::ContactEventType::Begin && event.sensor;
            persists += event.type == manivecta::ContactEventType::Persist && event.sensor;
        }
    }
    std::printf("contact_events: begin=%d persist=%d\n", begins, persists);
    return begins > 0 && persists > 0 ? 0 : 1;
}
