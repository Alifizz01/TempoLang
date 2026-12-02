// demo.cpp: hand-written C++ version of demo.tempo, for comparison with the Tempo JIT.
// Same maths and operation order, doubles, same integer conversions, same CAN packing.
// Usage: demo N [T]   runs N ticks and prints the state (to compare with Tempo), then times
//                     the best of 7 runs of T ticks (default N), state carried over between runs.
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>

static double target = 30, speed = 0, filtered = 0, throttle = 0, integ = 0, rpm = 800, odo = 0;
static int64_t gear = 1, overspeed = 0, alive = 0;
static uint8_t can_data[8];
static int64_t can_count = 0, tick = 0;

// same tie rules as Python's max/min, as used by the Tempo reference backend
static double mx(double a, double b) { return b > a ? b : a; }
static double mn(double a, double b) { return b < a ? b : a; }
static double clamp(double x, double lo, double hi) { return mn(mx(x, lo), hi); }

static void vehicle() {
    double force = throttle * 4000 / (double)gear - 0.4 * speed * speed - 150;
    speed = mx(speed + force / 1200 * 0.001, 0);
    odo = odo + speed * 0.001;
    rpm = mx(800, speed * 600 / (double)gear);
}

static void cruise() {
    for (int i = 0; i < 4; i++) filtered = filtered + (speed - filtered) * 0.25;
    double err = target - filtered;
    integ = clamp(integ + err * 0.01, -5, 5);
    throttle = clamp(0.08 * err + 0.05 * integ, 0, 1);
}

static void gearbox() {
    if (rpm > 3500 && gear < 6) gear = (int64_t)((double)gear + 1);
    else if (rpm < 1500 && gear > 1) gear = (int64_t)((double)gear - 1);
}

static void supervisor() {
    overspeed = speed > 35 ? 1 : 0;
    alive = (int64_t)((double)alive + 1) & 0xFF;
}

static void can_1a0() {
    int64_t r0 = (int64_t)(rpm / 0.25) & 0xFFFF;
    int64_t r1 = (int64_t)(speed / 0.01) & 0xFFFF;
    int64_t r2 = (int64_t)((double)gear / 1.0) & 0xFF;
    int64_t r3 = (int64_t)((double)alive / 1.0) & 0xFF;
    can_data[0] = r0 & 255; can_data[1] = (r0 >> 8) & 255;
    can_data[2] = r1 & 255; can_data[3] = (r1 >> 8) & 255;
    can_data[4] = r2; can_data[5] = r3;
    can_count++;
}

static void run(int64_t n) {
    for (int64_t i = 0; i < n; i++) {
        int64_t t = tick;
        vehicle();
        if (t % 10 == 0) cruise();
        if (t % 100 == 0) { gearbox(); supervisor(); }
        if (t % 20 == 0) can_1a0();
        tick = t + 1;
    }
}

int main(int argc, char** argv) {
    int64_t n = argc > 1 ? atoll(argv[1]) : 60000, t = argc > 2 ? atoll(argv[2]) : n;
    run(n);
    printf("S target %.17g\nS speed %.17g\nS filtered %.17g\nS throttle %.17g\nS integ %.17g\n", target, speed, filtered, throttle, integ);
    printf("S rpm %.17g\nS gear %.17g\nS odo %.17g\nS overspeed %.17g\nS alive %.17g\n", rpm, (double)gear, odo, (double)overspeed, (double)alive);
    printf("CAN %lld ", (long long)can_count);
    for (int i = 0; i < 8; i++) printf("%02x", can_data[i]);
    printf("\n");
    double best = 1e30;
    for (int rep = 0; rep < 7; rep++) {
        auto t0 = std::chrono::steady_clock::now();
        run(t);
        double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        if (s < best) best = s;
    }
    printf("NS %.4f\n", best / (double)t * 1e9);
    return 0;
}
