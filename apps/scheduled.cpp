#include "ranging.hpp"
#include "screen.hpp"
#include "settings.h"
#include "supervisor.hpp"
#include "watchdog.hpp"
#include <FreeRTOS.h>
#include <queue.h>
#include <task.h>
#include <type_traits>
#ifdef near
#undef near // Legacy Windows memory qualifier in the desktop port.
#endif

namespace {
using namespace trail;
using namespace trail::settings;
volatile bool running = false;

// Stop scheduling before shutting down the bridge. A failed assertion may
// originate in the kernel itself, so this path must not use a queue or delay.
[[noreturn]] void halt(unsigned status) {
    taskDISABLE_INTERRUPTS();
    wheels(0, 0, false);
    diagnostics.status = status;
    for (;;) {
    }
}

// FreeRTOS copies the entire object. A single slot bounds latency; the motor
// task explicitly detects skipped packets while the screen may skip freely.
template <class T> class Latest {
    static_assert(std::is_trivially_copyable_v<T>);
    StaticQueue_t storage_{};
    uint8_t bytes_[sizeof(T)]{};
    QueueHandle_t queue_ = xQueueCreateStatic(1, sizeof(T), bytes_, &storage_);

  public:
    Latest() { configASSERT(queue_); }
    Latest(const Latest &) = delete;
    Latest &operator=(const Latest &) = delete;
    void send(const T &item) { xQueueOverwrite(queue_, &item); }
    bool receive(T &item, TickType_t wait = portMAX_DELAY) {
        return xQueueReceive(queue_, &item, wait) == pdPASS;
    }
};

struct Sample {
    Stamp stamp;
    Input input;
    bool is_near = false;
};
struct Command {
    Stamp stamp;
    DisplayData view;
    Stage stage = Stage::Idle;
};
struct Pipeline {
    Latest<Sample> samples;
    Latest<Command> commands;
    Latest<DisplayData> display;
};

void sensor_task(void *arg) {
    auto &pipe = *static_cast<Pipeline *>(arg);
    Reflectance reflect{trail_f103_line_geometry()};
    Button button{TRAIL_F103_BUTTON_DEBOUNCE_MS};
    RangeFilter echo{TRAIL_F103_ECHO_FRESHNESS_MS};
    Sample sample;
    TickType_t wake = xTaskGetTickCount();
    constexpr auto INTERVAL = pdMS_TO_TICKS(CommandWatchdog::PERIOD_MS);
    for (;;) {
        const auto now = millis();
        sample.stamp.sampled_ms = now;
        sample.input.line = reflect.sample(sensors(), true, VOTE);
        sample.input.pressed = button.press(now, key_down());
        sample.input.range = measure(echo, now, sample.is_near);
        pipe.samples.send(sample);
        ++sample.stamp.sequence;
        // Never replay a late sample to catch up with the original clock.
        if (xTaskDelayUntil(&wake, INTERVAL) == pdFALSE) {
            vTaskDelay(INTERVAL);
            wake = xTaskGetTickCount();
        }
    }
}

void control_task(void *arg) {
    auto &pipe = *static_cast<Pipeline *>(arg);
    Supervisor mission(SETTINGS, COURSE);
    Sample sample;
    Command command;
    for (;;) {
        if (!pipe.samples.receive(sample))
            continue;
        command.stamp = sample.stamp;
        auto &view = command.view;
        view.input = sample.input;
        view.is_near = sample.is_near;
        view.motion = mission.tick(view.input);
        view.feedback = mission.feedback();
        command.stage = mission.state();
        view.message = mission.message(view.input);
        pipe.commands.send(command);
    }
}

void publish(Pipeline &pipe, const Command &command) {
    diagnostics.phase = unsigned(command.view.motion.phase);
    diagnostics.fault = unsigned(command.view.motion.fault);
    diagnostics.supervisor = unsigned(command.stage);
    pipe.display.send(command.view);
}

void safety_task(void *arg) {
    running = true; // First task to run; HAL initialization ticks are now past.
    auto &pipe = *static_cast<Pipeline *>(arg);
    CommandWatchdog guard;
    Command command;
    while (pipe.commands.receive(command, pdMS_TO_TICKS(CommandWatchdog::TIMEOUT_MS)) &&
           guard.accept(command.stamp, millis())) {
        const auto &drive = command.view.motion.applied;
        command.view.motor_output = wheels(drive.left, drive.right, drive.brake);
        ++diagnostics.heartbeat;
        publish(pipe, command);
    }

    // Keep diagnostics and the screen live, but never accept another command
    // after a broken control chain. Restart requires a board reset.
    wheels(0, 0, false);
    diagnostics.status = 4;
    command = {};
    command.stage = Stage::Fault;
    command.view.motion.phase = Phase::Fault;
    command.view.motion.fault = Fault::Deadline;
    command.view.message = "DEADLINE";
    publish(pipe, command);
    for (;;)
        vTaskSuspend(nullptr);
}

void display_task(void *arg) {
    auto &pipe = *static_cast<Pipeline *>(arg);
    Screen panel(ROTATION);
    DisplayData view;
    for (;;) {
        if (pipe.display.receive(view)) {
            panel.draw(Mode::Avoid, view);
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }
}

template <unsigned Words> struct Task {
    StaticTask_t storage{};
    StackType_t stack[Words]{};
    void start(TaskFunction_t entry, const char *name, unsigned priority, Pipeline &pipe) {
        if (!xTaskCreateStatic(entry, name, Words, &pipe, priority, stack, &storage))
            halt(5);
    }
};
} // namespace

#ifdef TRAIL_CORTEX_M3
extern "C" void xPortSysTickHandler(void);
extern "C" void scheduler_tick(void) {
    if (running)
        xPortSysTickHandler();
}
#endif
extern "C" void kernel_assert_failed(void) {
    halt(6);
}
extern "C" void vApplicationStackOverflowHook(TaskHandle_t, char *) {
    halt(7);
}

int main() {
    if (!board_start(true, true, true, false))
        halt(1);
    if (!panel_start(ROTATION))
        halt(2);
    backlight();
    // The Cortex-M port reclaims the startup stack. Anything referenced by
    // the scheduler must have static storage, including queue backing buffers.
    static Pipeline pipe;
    static Task<512> safety, sensor;
    static Task<768> control;
    static Task<1024> display;
    safety.start(safety_task, "safety", 4, pipe);
    control.start(control_task, "control", 3, pipe);
    sensor.start(sensor_task, "sensor", 2, pipe);
    display.start(display_task, "display", 1, pipe);
    diagnostics.status = 3;
    vTaskStartScheduler();
    halt(5);
}
