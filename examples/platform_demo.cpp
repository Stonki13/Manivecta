#include <manivecta/platform.h>

#include <cstdio>

int main() {
    const int platforms = MANIVECTA_PLATFORM_WINDOWS + MANIVECTA_PLATFORM_LINUX +
                          MANIVECTA_PLATFORM_MACOS;
    const int architectures = MANIVECTA_ARCH_X86_64 + MANIVECTA_ARCH_ARM64;
    const int platformArchitectures = MANIVECTA_PLATFORM_MACOS_X86 +
                                      MANIVECTA_PLATFORM_MACOS_ARM +
                                      MANIVECTA_PLATFORM_LINUX_X86 +
                                      MANIVECTA_PLATFORM_LINUX_ARM;
    const bool ok = platforms == 1 && architectures == 1 &&
                    (MANIVECTA_PLATFORM_WINDOWS || platformArchitectures == 1);
    std::printf("platform_demo: os=%d arch=%d specific=%d %s\n", platforms,
                architectures, platformArchitectures, ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}
