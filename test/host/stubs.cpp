// Link stubs for pieces of the host platform the drift tests don't exercise.
#include <sys/select.h>
#include <cstdint>
#include "esphome/core/application.h"
namespace esphome {
// ESPHome >= 2026.12 defines these entity lists in the generated main.cpp, which the tests don't build.
namespace app_lists {
#define ENTITY_TYPE_(type, singular, plural, count, upper) type* const APP_##upper##_LIST[count]{};
#define ENTITY_CONTROLLER_TYPE_(type, singular, plural, count, upper, callback) \
    ENTITY_TYPE_(type, singular, plural, count, upper)
#include "esphome/core/entity_types.h"
#undef ENTITY_TYPE_
#undef ENTITY_CONTROLLER_TYPE_
}  // namespace app_lists
void wake_loop_threadsafe() {}
void wake_scheduler_threadsafe() {}  // ESPHome >= 2026.11
void wake_setup() {}
namespace internal {
int g_wake_socket_fd = -1;
fd_set g_read_fds;
void wakeable_delay(uint32_t) {}
}  // namespace internal
namespace host {
char** get_argv() { return nullptr; }
const char* get_reexec_path() { return nullptr; }
}  // namespace host
}  // namespace esphome
void setup() {}
void loop() {}
