// kiichigo_sim: run the real MotionCore + HostLink against simulated motors and limit
// switches, in real time, on a virtual serial port (Linux/macOS pseudo-terminal).
//
//   ./build-tests/kiichigo_sim            # prints e.g. "serial port: /dev/pts/5"
//   python3 host/python/examples/home_and_move.py /dev/pts/5
//
// Lets you develop and test host code with no hardware. The simulated machine mirrors the
// kiichigo board config (x, y in mm on belts, z in mm on a lead screw, min-end switches).

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <thread>

#include "kiichigo/core/HostLink.h"
#include "kiichigo/core/MotionCore.h"

using namespace kiichigo;

namespace {
volatile std::sig_atomic_t g_stop = 0;

struct SimDriver : StepperDriver {
    int64_t pos = 0;
    bool dir = true;
    void step_high() override { pos += dir ? 1 : -1; }
    void step_low() override {}
    void set_direction(bool f) override { dir = f; }
    void set_enabled(bool) override {}
};

struct SimSwitch : DigitalInput {
    const SimDriver* drv;
    int64_t threshold;
    SimSwitch(const SimDriver* d, int64_t t) : drv(d), threshold(t) {}
    bool read() override { return drv->pos <= threshold; }
};

struct PtyStream : ByteStream {
    int fd;
    explicit PtyStream(int f) : fd(f) {}
    int read_byte() override {
        uint8_t b;
        return ::read(fd, &b, 1) == 1 ? b : -1;
    }
    void write(const uint8_t* d, size_t n) override {
        while (n > 0) {
            const ssize_t w = ::write(fd, d, n);
            if (w <= 0) return;  // nobody attached / buffer full: drop
            d += w;
            n -= size_t(w);
        }
    }
};
}  // namespace

int main(int argc, char** argv) {
    std::signal(SIGINT, [](int) { g_stop = 1; });
    const bool verbose = argc > 1 && std::string(argv[1]) == "-v";

    const int fd = posix_openpt(O_RDWR | O_NOCTTY);
    if (fd < 0 || grantpt(fd) != 0 || unlockpt(fd) != 0) {
        std::perror("pty");
        return 1;
    }
    termios tio;
    tcgetattr(fd, &tio);
    cfmakeraw(&tio);
    tcsetattr(fd, TCSANOW, &tio);
    fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK);
    std::printf("serial port: %s\n", ptsname(fd));
    std::fflush(stdout);

    SimDriver dx, dy, dz;
    const float xy_spu = 200.0f * 16 / 72.0f, z_spu = 200.0f * 16 / 8.0f;  // 1/16 microstepping, GT2 36T and T8, as the firmware
    // Machine powers up away from the switches; switches sit 30 mm / 8 mm below power-up.
    SimSwitch sx(&dx, -int64_t(30 * xy_spu)), sy(&dy, -int64_t(30 * xy_spu)), sz(&dz, -int64_t(8 * z_spu));

    ControllerConfig cfg;
    JointConfig j[3];
    j[0].name = "x"; j[0].driver = &dx; j[0].steps_per_unit = xy_spu;
    j[0].max_velocity = 100; j[0].max_acceleration = 300; j[0].min_switch = &sx;
    j[0].homing.enabled = true; j[0].homing.seek_velocity = 20; j[0].homing.locate_velocity = 2;
    j[0].homing.backoff = 5; j[0].homing.max_travel = 500;
    j[0].requires_homing = true; j[0].max_start_error = 1.0f;
    // Soft limits must sit inside the switches (the switch trigger point is 0 after homing).
    j[0].soft_limits = true; j[0].min_position = 1; j[0].max_position = 300;
    j[1] = j[0]; j[1].name = "y"; j[1].driver = &dy; j[1].min_switch = &sy;
    j[2].name = "z"; j[2].driver = &dz; j[2].steps_per_unit = z_spu;
    j[2].max_velocity = 5; j[2].max_acceleration = 25; j[2].min_switch = &sz;
    j[2].homing.enabled = true; j[2].homing.seek_velocity = 2; j[2].homing.locate_velocity = 0.5f;
    j[2].homing.backoff = 1; j[2].homing.max_travel = 200;
    j[2].requires_homing = true; j[2].max_start_error = 0.5f;
    j[2].soft_limits = true; j[2].min_position = 0.5f; j[2].max_position = 100;

    MotionCore core(cfg, j, 3);
    if (const char* err = core.begin()) {
        std::fprintf(stderr, "config error: %s\n", err);
        return 1;
    }
    PtyStream io(fd);
    HostLink link(core, io);

    using clock = std::chrono::steady_clock;
    const auto t0 = clock::now();
    uint64_t sim_us = 0;
    const uint32_t ticks_per_servo = cfg.servo_period_us / cfg.step_period_us;
    State last_state = State::Disabled;
    while (!g_stop) {
        // Advance simulated time to wall-clock time, one servo period at a time.
        const uint64_t wall_us = std::chrono::duration_cast<std::chrono::microseconds>(clock::now() - t0).count();
        while (sim_us + cfg.servo_period_us <= wall_us) {
            for (uint32_t k = 0; k < ticks_per_servo; ++k) core.step_tick();
            sim_us += cfg.servo_period_us;
            core.servo_update(sim_us);
        }
        link.poll(sim_us);
        if (verbose) {
            Status s;
            core.read_status(s);
            if (s.state != last_state) {
                std::printf("[%8.3f s] state %d  pos %.3f %.3f %.3f\n", sim_us * 1e-6, int(s.state),
                            s.position[0], s.position[1], s.position[2]);
                last_state = s.state;
            }
        }
        std::this_thread::sleep_for(std::chrono::microseconds(200));
    }
    close(fd);
    return 0;
}
