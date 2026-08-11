#include <manivecta/manivecta.h>

#include <cstdio>
#include <thread>

int main() {
    manivecta::World world(manivecta::BackendType::Cpu);
    world.setThreadSafetyPolicy(manivecta::ThreadSafetyPolicy::Relaxed);
    world.addStaticPlane({0, 1, 0}, 0.0f);

    bool hit = false;
    std::thread queryThread([&] {
        hit = world.rayCast({0, 2, 0}, {0, -1, 0}, 4.0f).hit;
    });
    queryThread.join();

    std::printf("multi_threaded: %s\n", hit ? "PASS" : "FAIL");
    return hit ? 0 : 1;
}
