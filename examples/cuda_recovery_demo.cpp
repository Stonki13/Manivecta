#include <manivecta/manivecta.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>

namespace {

void setCudaFailure(const char* value) {
#ifdef _WIN32
    _putenv_s("MANIVECTA_CUDA_TEST_FAIL", value ? value : "");
#else
    if (value) setenv("MANIVECTA_CUDA_TEST_FAIL", value, 1);
    else unsetenv("MANIVECTA_CUDA_TEST_FAIL");
#endif
}

void addScene(manivecta::World& world, manivecta::BodyId& ball) {
    world.gravity = {0, -9.81f, 0};
    world.addStaticPlane({0, 1, 0}, 0.0f);
    ball = world.addSphere({0, 2, 0}, 0.25f, 1.0f);
}

bool finiteBody(const manivecta::Body& body) {
    return std::isfinite(body.position.x) && std::isfinite(body.position.y) &&
           std::isfinite(body.position.z) && std::isfinite(body.velocity.x) &&
           std::isfinite(body.velocity.y) && std::isfinite(body.velocity.z);
}

} // namespace

int main() {
    manivecta::World probe(manivecta::BackendType::Auto);
    if (std::string(probe.backendName()) != "cuda") {
        std::puts("cuda_recovery_demo: CUDA unavailable; skipped");
        return 0;
    }

    bool ok = true;
    manivecta::BodyId ball;
    addScene(probe, ball);
    probe.setDeviceLossPolicy(manivecta::DeviceLossPolicy::FallbackToCPU);
    setCudaFailure("oom");
    probe.step(1.0f / 60.0f);
    setCudaFailure(nullptr);
    ok &= probe.isOnCPUBackend() && finiteBody(probe.bodyState(ball));

    const bool restoredCuda = probe.resetCUDABackend();
    ok &= restoredCuda && !probe.isOnCPUBackend();
    probe.step(1.0f / 60.0f);
    ok &= finiteBody(probe.bodyState(ball));

    manivecta::World deviceLoss(manivecta::BackendType::Auto);
    manivecta::BodyId deviceLossBall;
    addScene(deviceLoss, deviceLossBall);
    deviceLoss.setDeviceLossPolicy(manivecta::DeviceLossPolicy::FallbackToCPU);
    setCudaFailure("device-loss");
    deviceLoss.step(1.0f / 60.0f);
    setCudaFailure(nullptr);
    ok &= deviceLoss.isOnCPUBackend() && finiteBody(deviceLoss.bodyState(deviceLossBall));
    ok &= deviceLoss.resetCUDABackend() && !deviceLoss.isOnCPUBackend();

    manivecta::World throwing(manivecta::BackendType::Auto);
    manivecta::BodyId throwingBall;
    addScene(throwing, throwingBall);
    throwing.setDeviceLossPolicy(manivecta::DeviceLossPolicy::ThrowException);
    bool propagated = false;
    setCudaFailure("device-loss");
    try {
        throwing.step(1.0f / 60.0f);
    } catch (const manivecta::BackendFailure& failure) {
        propagated = failure.kind() == manivecta::BackendFailureKind::DeviceLost;
    }
    setCudaFailure(nullptr);
    ok &= propagated && !throwing.isOnCPUBackend();

    std::printf("cuda_recovery_demo: %s\n", ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}
