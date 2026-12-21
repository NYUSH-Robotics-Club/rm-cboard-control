/*
 * Central registration list for future application features. Add only modules
 * that can start after all required controllers and run without blocking.
 */
#include "app_manifest.h"
#include "vision_service.h"

static const AppModule s_optional_modules[] = {
    {.name = "vision_bridge", .init = VisionService_Init}
};

const AppModule *AppManifest_GetOptionalModules(size_t *count) {
    if (count) {
        *count = sizeof(s_optional_modules) / sizeof(s_optional_modules[0]);
    }
    return s_optional_modules;
}
