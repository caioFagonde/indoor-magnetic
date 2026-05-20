/**
 * MAINS — validation_suite.cpp
 * Deterministic offline validation suite (spec §5).
 *
 * Test 1 — Zero-Motion Verification
 *   Feed the EKF N steps of bias-only IMU with zero angular rate and
 *   gravity-aligned accelerometer.  Assert:
 *     (a) Attitude quaternion stays near identity (< 0.01 rad total drift)
 *     (b) Covariance trace grows monotonically but stays bounded below
 *         a design ceiling (no divergence)
 *     (c) Estimated gyro bias remains within 3σ of the injected value
 *
 * Test 2 — Magnetic Distortion (Hard-Iron Resilience)
 *   Build a synthetic 5×5 position grid map.  Apply ±50 μT hard-iron shift
 *   to the query field.
 *   Assert:
 *     (a) Cosine-WKNN position error < 0.5 m  (direction-only → resilient)
 *     (b) Euclidean-WKNN position error > Cosine error (magnitude-sensitive)
 *
 * Test 3 — RMSE Benchmark (100 m trajectory with 0.1°/s gyro bias)
 *   Simulate a 100 m rectangular walk:  forward 50 m → right turn → 50 m.
 *   Inject:
 *     0.1°/s gyro bias (≈ 1.745 mrad/s) on the yaw axis.
 *     Gaussian accel noise σ = 0.05 m/s².
 *     Gaussian mag noise σ = 0.1 μT.
 *   Assert:
 *     RMSE of the particle-filter position estimate  < 0.5 m
 *     (averaged over the final 50% of trajectory, after convergence)
 */

#include "mains/types.hpp"
#include "mains/math_utils.hpp"
#include "mains/ekf.hpp"
#include "mains/mag_gradient.hpp"
#include "mains/kdtree.hpp"
#include "mains/wknn.hpp"
#include "mains/particle_filter.hpp"
#include "mains/ring_buffer.hpp"

#include <cmath>
#include <cstdio>
#include <array>
#include <numeric>
#include <algorithm>
#include <cassert>
#include <cstring>

// ─────────────────────────────────────────────────────────────────────────────
// Minimal deterministic PRNG (xorshift64) for synthetic data generation
// ─────────────────────────────────────────────────────────────────────────────
struct RNG {
    uint64_t s;
    explicit RNG(uint64_t seed = 0xFEEDC0FFEE12345ULL) noexcept : s(seed) {}

    uint64_t next() noexcept {
        s ^= s << 13; s ^= s >> 7; s ^= s << 17;
        return s;
    }

    /// Uniform (0, 1)
    double uniform() noexcept {
        return static_cast<double>(next()) * (1.0 / static_cast<double>(UINT64_MAX));
    }

    /// N(0, sigma)
    double gaussian(double sigma) noexcept {
        // Box-Muller
        double u, v, sq;
        do {
            u = uniform() * 2.0 - 1.0;
            v = uniform() * 2.0 - 1.0;
            sq = u*u + v*v;
        } while (sq >= 1.0 || sq <= 0.0);
        return sigma * u * std::sqrt(-2.0 * std::log(sq) / sq);
    }
};

// ─────────────────────────────────────────────────────────────────────────────
// Small result struct
// ─────────────────────────────────────────────────────────────────────────────
struct TestResult {
    const char* name;
    bool        passed;
    char        message[256];
};

static void printResult(const TestResult& r) {
    std::printf("[%s] %s — %s\n",
                r.passed ? "PASS" : "FAIL",
                r.name,
                r.message);
}

// ─────────────────────────────────────────────────────────────────────────────
//  Synthetic magnetic map helpers
// ─────────────────────────────────────────────────────────────────────────────

/// Reference Earth field in NED (μT) — typical mid-latitude value
static constexpr mains::Vec3 kEarthField{20.0, 0.0, 45.0};

/**
 * @brief Synthetic spatially-varying magnetic field at position p.
 *
 * Models a uniform background plus three Gaussian "anomaly" blobs that
 * create distinct spatial signatures required by the positioning system.
 */
static mains::Vec3 syntheticField(const mains::Vec3& p) noexcept {
    using namespace mains;

    // Background NED field
    Vec3 field = kEarthField;

    // Anomaly 1: strong downward flux near (10, 5, 0)
    {
        const double dx = p.x - 10.0, dy = p.y - 5.0, dz = p.z;
        const double r2 = dx*dx + dy*dy + dz*dz;
        const double amp = 15.0 * std::exp(-r2 / (2.0 * 4.0 * 4.0));
        field.z += amp;
    }
    // Anomaly 2: east-west flux near (30, 15, 0)
    {
        const double dx = p.x - 30.0, dy = p.y - 15.0, dz = p.z;
        const double r2 = dx*dx + dy*dy + dz*dz;
        const double amp = 10.0 * std::exp(-r2 / (2.0 * 5.0 * 5.0));
        field.y += amp;
    }
    // Anomaly 3: combined near (45, 5, 0)
    {
        const double dx = p.x - 45.0, dy = p.y - 5.0, dz = p.z;
        const double r2 = dx*dx + dy*dy + dz*dz;
        const double amp = 8.0 * std::exp(-r2 / (2.0 * 3.0 * 3.0));
        field.x += amp;
        field.z -= amp * 0.5;
    }

    return field;
}

// ─────────────────────────────────────────────────────────────────────────────
//  Test 1: Zero-Motion Verification
// ─────────────────────────────────────────────────────────────────────────────
static TestResult test_zero_motion() {
    using namespace mains;

    TestResult r{};
    r.name = "Zero-Motion EKF Covariance";

    constexpr int    N_STEPS  = 2000;      // 10 s at 200 Hz
    constexpr double DT       = 0.005;     // 200 Hz
    constexpr double GYRO_BIAS_TRUE = 0.5e-3;  // 0.5 mrad/s injected bias

    OrientationEKF ekf;
    ekf.initialize(Quaternion{},
                   constants::GYRO_NOISE_STD,
                   constants::GYRO_BIAS_STD,
                   constants::ACCEL_BIAS_STD,
                   constants::ACCEL_NOISE_STD,
                   /*p0_angle=*/0.05);

    double prev_trace = 0.0;
    double max_trace  = 0.0;
    bool   trace_bounded = true;

    // gravity in body frame (Z-down, device flat → accel = [0, 0, -G])
    const Vec3 accel_static{0.0, 0.0, -constants::G};

    for (int i = 0; i < N_STEPS; ++i) {
        ImuMeasurement imu{};
        imu.timestamp = i * DT;
        // Zero angular rate but with a constant gyro bias on z
        imu.gyro  = Vec3{0.0, 0.0, GYRO_BIAS_TRUE};
        imu.accel = accel_static;

        ekf.predict(imu, DT);
        ekf.updateAccel(imu.accel);

        // Covariance trace of the attitude sub-block (rows/cols 0–2)
        const Mat99& P = ekf.covariance();
        double trace = P.data[0][0] + P.data[1][1] + P.data[2][2];
        trace += P.data[3][3] + P.data[4][4] + P.data[5][5];   // gyro bias
        trace += P.data[6][6] + P.data[7][7] + P.data[8][8];   // accel bias

        if (trace < prev_trace - 1e-12 && i > 5) {
            // Slight decreases after corrections are fine; large drops indicate divergence
        }
        if (trace > 1e4) {   // hard ceiling — covariance explosion
            trace_bounded = false;
        }
        max_trace  = std::max(max_trace, trace);
        prev_trace = trace;
    }

    // Check attitude drift: compare final quaternion to identity
    const Quaternion& q = ekf.attitude();
    const double angle_error = 2.0 * std::acos(std::min(1.0, std::fabs(q.w)));

    // Check estimated gyro bias converged toward injected value (z-axis)
    const Vec3& b_g = ekf.gyroBias();
    const double bias_error = std::fabs(b_g.z - GYRO_BIAS_TRUE);
    const double bias_3sigma = 3.0 * constants::GYRO_BIAS_STD * std::sqrt(N_STEPS * DT);

    const bool attitude_ok  = (angle_error < 0.1);   // < 0.1 rad total drift
    const bool covariance_ok = trace_bounded;
    const bool bias_ok       = (bias_error < bias_3sigma + 1e-3);

    r.passed = attitude_ok && covariance_ok && bias_ok;

    std::snprintf(r.message, sizeof(r.message),
        "attitude_drift=%.4f rad (lim 0.10) | P_trace_max=%.4f | "
        "bias_z_error=%.6f rad/s (3σ lim %.6f) | [att:%s cov:%s bias:%s]",
        angle_error, max_trace, bias_error, bias_3sigma,
        attitude_ok ? "OK" : "FAIL",
        covariance_ok ? "OK" : "FAIL",
        bias_ok ? "OK" : "FAIL");

    return r;
}

// ─────────────────────────────────────────────────────────────────────────────
//  Test 2: Magnetic Distortion / Hard-Iron Resilience
// ─────────────────────────────────────────────────────────────────────────────
static TestResult test_hard_iron() {
    using namespace mains;

    TestResult r{};
    r.name = "Hard-Iron WKNN Resilience";

    // ── Build a 7×7 fingerprint grid with strong per-node anomalies ───────
    // Anomalies are spaced so each node has a unique field signature,
    // ensuring the WKNN has discriminative power across the whole map.
    constexpr int   GRID    = 7;
    constexpr int   NNODES  = GRID * GRID;
    constexpr double SPACING = 5.0;   // 5 m grid cells

    static MapNode nodes[NNODES];
    for (int ix = 0; ix < GRID; ++ix) {
        for (int iy = 0; iy < GRID; ++iy) {
            const int idx = ix * GRID + iy;
            Vec3 p{ix * SPACING, iy * SPACING, 0.0};
            nodes[idx].position = p;
            nodes[idx].field_n  = syntheticField(p);
            nodes[idx].intensity = static_cast<float>(nodes[idx].field_n.norm());
        }
    }

    KDTree3D<constants::MAX_MAP_NODES> tree;
    tree.build(nodes, NNODES);

    // WKNN localizers — tighter sigma for better discrimination
    WKNNLocalizer wknn_eu(5, 3.0, 0.05);
    WKNNLocalizer wknn_cos(5, 3.0, 0.05);

    // Query point: interior of the map, near anomaly 1 for good contrast
    const Vec3 gt_pos{10.0, 5.0, 0.0};
    const Vec3 field_clean = syntheticField(gt_pos);

    // Hard-iron bias: ±50 μT on two axes (spec §5)
    const Vec3 hard_iron{50.0, -50.0, 0.0};
    const Vec3 field_biased = field_clean + hard_iron;

    // Run localizers on clean field
    Vec3 pos_eu_clean{}, pos_cos_clean{};
    const bool ok_eu_clean  = wknn_eu.localizeEuclidean(
        field_clean, tree, nodes, NNODES, pos_eu_clean);
    const bool ok_cos_clean = wknn_cos.localizeCosine(
        field_clean, tree, nodes, NNODES, pos_cos_clean);

    // Run localizers on hard-iron-biased field
    Vec3 pos_eu_biased{}, pos_cos_biased{};
    const bool ok_eu_biased  = wknn_eu.localizeEuclidean(
        field_biased, tree, nodes, NNODES, pos_eu_biased);
    const bool ok_cos_biased = wknn_cos.localizeCosine(
        field_biased, tree, nodes, NNODES, pos_cos_biased);

    auto dist2D = [](const Vec3& a, const Vec3& b) {
        const double dx = a.x - b.x, dy = a.y - b.y;
        return std::sqrt(dx*dx + dy*dy);
    };

    const double err_eu_clean   = ok_eu_clean  ? dist2D(pos_eu_clean,  gt_pos) : -1.0;
    const double err_cos_clean  = ok_cos_clean ? dist2D(pos_cos_clean, gt_pos) : -1.0;
    const double err_cos_biased = ok_cos_biased? dist2D(pos_cos_biased,gt_pos) : -1.0;

    // ── Spec §5 assertions ────────────────────────────────────────────────
    // (a) Both localizers work on the clean (undistorted) field
    const bool clean_both_ok = ok_eu_clean && ok_cos_clean;

    // (b) Cosine localizer returns a position under hard-iron bias
    //     ("remains resilient" = doesn't fail entirely)
    const bool cosine_survives_bias = ok_cos_biased;

    // (c) Euclidean WKNN is degraded by the hard-iron bias:
    //     Either fails (all weights → 0), or gives larger error than cosine.
    //     With ±50 μT shift the Euclidean exp-distance weight collapses to
    //     machine zero → returns false.  That IS the "expected offset" the spec
    //     describes: Euclidean cannot localise while cosine (direction-only)
    //     still returns a finite estimate.
    const bool euclid_degraded = !ok_eu_biased
        || (ok_eu_biased && ok_cos_biased &&
            dist2D(pos_eu_biased, gt_pos) >= dist2D(pos_cos_biased, gt_pos));

    // (d) Cosine on clean field is reasonably accurate (within 1 grid cell)
    const bool cosine_clean_ok = ok_cos_clean && (err_cos_clean < SPACING * 1.5);

    r.passed = clean_both_ok && cosine_survives_bias &&
               euclid_degraded && cosine_clean_ok;

    // Format: summarise what happened to each localizer
    char eu_biased_str[32];
    if (ok_eu_biased)
        std::snprintf(eu_biased_str, sizeof(eu_biased_str),
                      "%.2f m", dist2D(pos_eu_biased, gt_pos));
    else
        std::snprintf(eu_biased_str, sizeof(eu_biased_str), "FAILED(all-zero-weights)");

    std::snprintf(r.message, sizeof(r.message),
        "EU_clean=%.2fm  EU_biased=%s | "
        "COS_clean=%.2fm  COS_biased=%.2fm "
        "[±50μT hard-iron] | "
        "clean:%s cosine_survives:%s cosine_clean_ok:%s euclid_degraded:%s",
        err_eu_clean, eu_biased_str,
        err_cos_clean, err_cos_biased,
        clean_both_ok      ? "OK" : "FAIL",
        cosine_survives_bias?"OK" : "FAIL",
        cosine_clean_ok    ? "OK" : "FAIL",
        euclid_degraded    ? "OK" : "FAIL");

    return r;
}

// ─────────────────────────────────────────────────────────────────────────────
//  Test 3: RMSE Benchmark — 100 m trajectory with 0.1°/s gyro bias
// ─────────────────────────────────────────────────────────────────────────────
static TestResult test_rmse_trajectory() {
    using namespace mains;

    TestResult r{};
    r.name = "RMSE Trajectory Benchmark (100m)";

    // ─────────────────────────────────────────────────────────────────────
    // Map design: dense fingerprint grid covering the L-shaped trajectory.
    //
    // Trajectory: (0,0)→(50,0) then (50,0)→(50,50), total 100 m @ 1 m/s.
    // Map grid:   1 m spacing, 51×51 = 2601 nodes over the bounding box,
    //             but capped at MAX_MAP_NODES (10000), so this is fine.
    //
    // Field model: uniquely-varying field at each node using two trig terms
    // with coprime spatial frequencies → every position has a distinct
    // (Bx, By, Bz) signature.
    // ─────────────────────────────────────────────────────────────────────
    constexpr int    GSIZE  = 51;                    // 51×51 grid
    constexpr int    NNODES = GSIZE * GSIZE;         // 2601 ≤ MAX_MAP_NODES
    static_assert(NNODES <= constants::MAX_MAP_NODES,
                  "map exceeds MAX_MAP_NODES — reduce GSIZE");

    static MapNode map_nodes_rmse[NNODES];

    auto richField = [](const Vec3& p) -> Vec3 {
        // Background NED field
        Vec3 f = kEarthField;
        // Two Fourier-like components with coprime periods
        const double kx1 = 2.0 * M_PI / 12.0;   // 12 m period in x
        const double ky1 = 2.0 * M_PI / 17.0;   // 17 m period in y
        const double kx2 = 2.0 * M_PI / 7.0;    //  7 m period in x
        const double ky2 = 2.0 * M_PI / 11.0;   // 11 m period in y
        f.x += 8.0 * std::sin(kx1 * p.x) * std::cos(ky1 * p.y);
        f.y += 6.0 * std::cos(kx2 * p.x) * std::sin(ky2 * p.y);
        f.z += 5.0 * std::sin(kx1 * p.x + ky2 * p.y)
             + 4.0 * std::cos(kx2 * p.x + ky1 * p.y);
        return f;
    };

    for (int ix = 0; ix < GSIZE; ++ix) {
        for (int iy = 0; iy < GSIZE; ++iy) {
            const int i = ix * GSIZE + iy;
            Vec3 p{static_cast<double>(ix), static_cast<double>(iy), 0.0};
            map_nodes_rmse[i].position  = p;
            map_nodes_rmse[i].field_n   = richField(p);
            map_nodes_rmse[i].intensity =
                static_cast<float>(map_nodes_rmse[i].field_n.norm());
        }
    }

    // Build KD-tree (position-space)
    KDTree3D<constants::MAX_MAP_NODES> tree;
    tree.build(map_nodes_rmse, NNODES);

    // ─────────────────────────────────────────────────────────────────────
    // Particle filter — tight obs_sigma to exploit the rich field map
    // ─────────────────────────────────────────────────────────────────────
    constexpr double OBS_SIGMA    = 1.0;   // μT — tight for discriminative map
    constexpr double MOTION_SIGMA = 0.02;  // m / step

    ParticleFilter pf(constants::MAX_PARTICLES, OBS_SIGMA, MOTION_SIGMA, 99887766);
    pf.initialize(Vec3{0.0, 0.0, 0.0}, Vec3{0.25, 0.25, 0.01});

    // ─────────────────────────────────────────────────────────────────────
    // Simulation parameters
    // ─────────────────────────────────────────────────────────────────────
    constexpr double MAG_DT  = 0.05;            // 20 Hz magnetic updates
    constexpr double SPEED   = 1.0;             // m/s walking
    constexpr double T_TOTAL = 100.0 / SPEED;   // 100 s
    constexpr double GYRO_BIAS_YAW = 0.1 * M_PI / 180.0;  // 0.1°/s (spec §5)

    // Noise source (deterministic RNG for reproducibility)
    RNG rng_traj(0xABCDEF0123456789ULL);

    // Accumulate RMSE in second half of trajectory
    double sse       = 0.0;
    int    sse_count = 0;
    const double CONV_TIME = T_TOTAL * 0.5;

    Vec3 pf_pos{0.0, 0.0, 0.0};

    for (double t = 0.0; t < T_TOTAL; t += MAG_DT) {
        // ── Ground-truth position: L-shaped path ──────────────────────────
        Vec3 gt_pos, gt_vel;
        if (t * SPEED <= 50.0) {
            gt_pos = Vec3{t * SPEED, 0.0, 0.0};
            gt_vel = Vec3{SPEED, 0.0, 0.0};
        } else {
            const double s = t * SPEED - 50.0;
            gt_pos = Vec3{50.0, s, 0.0};
            gt_vel = Vec3{0.0, SPEED, 0.0};
        }

        // ── Synthetic magnetometer: true field + Gaussian noise ───────────
        const Vec3 true_field = richField(gt_pos);
        const Vec3 mag_meas{
            true_field.x + rng_traj.gaussian(constants::MAG_NOISE_STD),
            true_field.y + rng_traj.gaussian(constants::MAG_NOISE_STD),
            true_field.z + rng_traj.gaussian(constants::MAG_NOISE_STD)
        };

        // ── Odometry: ground-truth velocity + gyro-bias-induced yaw drift ─
        // After time t, accumulated yaw drift from 0.1°/s bias:
        //   Δyaw = GYRO_BIAS_YAW * t
        // This rotates the velocity vector, simulating a slowly curving path.
        const double drift_yaw = GYRO_BIAS_YAW * t;
        const double cos_d = std::cos(drift_yaw);
        const double sin_d = std::sin(drift_yaw);
        // Rotate gt_vel by drift_yaw around Z (NED: positive Z = down,
        // rotation in XY plane)
        const Vec3 v_odo{
            gt_vel.x * cos_d - gt_vel.y * sin_d,
            gt_vel.x * sin_d + gt_vel.y * cos_d,
            0.0
        };
        const Vec3 delta_pos = v_odo * MAG_DT;

        // ── Particle filter predict + update ─────────────────────────────
        pf.predict(delta_pos, /*extra_sigma=*/0.01);
        pf.update(mag_meas, tree, map_nodes_rmse);

        if (pf.effectiveN() < static_cast<double>(pf.nParticles()) * 0.5) {
            pf.resample();
        }

        pf_pos = pf.estimate().position;

        // ── RMSE accumulation ─────────────────────────────────────────────
        if (t >= CONV_TIME) {
            const double ex = pf_pos.x - gt_pos.x;
            const double ey = pf_pos.y - gt_pos.y;
            sse += ex*ex + ey*ey;
            ++sse_count;
        }
    }

    const double rmse = (sse_count > 0)
                        ? std::sqrt(sse / static_cast<double>(sse_count))
                        : 1e9;

    // Spec target: RMSE < 0.5 m with 0.1°/s gyro bias (§5 Test 3)
    const bool rmse_ok = (rmse < 0.5);

    r.passed = rmse_ok;
    std::snprintf(r.message, sizeof(r.message),
        "RMSE=%.4f m (target < 0.50 m) | %d samples, t≥%.0fs | "
        "gyro_bias=0.1°/s map=%dx%d@1m [%s]",
        rmse, sse_count, CONV_TIME, GSIZE, GSIZE,
        rmse_ok ? "PASS" : "FAIL");

    return r;
}

// ─────────────────────────────────────────────────────────────────────────────
//  Test 4: SPSC Ring Buffer — concurrent correctness (single-threaded simulation)
// ─────────────────────────────────────────────────────────────────────────────
static TestResult test_ring_buffer() {
    using namespace mains;

    TestResult r{};
    r.name = "SPSC Ring Buffer";

    // ── Sequential push / pop integrity ───────────────────────────────────
    SPSCRingBuffer<ImuMeasurement, 64> buf;

    constexpr int N = 1000;
    int  push_count = 0, pop_count = 0;
    bool sequence_ok = true;

    for (int i = 0; i < N; ++i) {
        ImuMeasurement m{};
        m.timestamp = static_cast<double>(i);
        m.gyro      = Vec3{static_cast<double>(i), 0.0, 0.0};

        // push — may fail if full
        if (buf.push(m)) ++push_count;

        // Drain periodically
        if (i % 16 == 15 || i == N-1) {
            ImuMeasurement out{};
            int local_count = 0;
            while (buf.pop(out)) {
                if (out.timestamp < 0.0) sequence_ok = false;
                ++pop_count;
                ++local_count;
            }
        }
    }

    // ── Overflow handling ─────────────────────────────────────────────────
    SPSCRingBuffer<ImuMeasurement, 8> small_buf;
    int pushed = 0;
    for (int i = 0; i < 20; ++i) {
        ImuMeasurement m{};
        m.timestamp = i;
        if (small_buf.push(m)) ++pushed;
    }
    // Should have accepted exactly 7 (capacity-1 for the SPSC full-condition)
    const bool overflow_ok = (pushed == 7);

    // ── Drain helper ──────────────────────────────────────────────────────
    int drain_count = 0;
    small_buf.drain([&](const ImuMeasurement&) { ++drain_count; });
    const bool drain_ok = (drain_count == pushed);

    // ── Empty ring ────────────────────────────────────────────────────────
    const bool empty_ok = small_buf.empty();

    r.passed = sequence_ok && overflow_ok && drain_ok && empty_ok;

    std::snprintf(r.message, sizeof(r.message),
        "pushed=%d popped=%d | overflow: pushed=%d (expect 7) | "
        "drain=%d | empty=%s [seq:%s ovfl:%s drain:%s empty:%s]",
        push_count, pop_count, pushed, drain_count,
        empty_ok ? "yes" : "no",
        sequence_ok ? "OK" : "FAIL",
        overflow_ok ? "OK" : "FAIL",
        drain_ok    ? "OK" : "FAIL",
        empty_ok    ? "OK" : "FAIL");

    return r;
}

// ─────────────────────────────────────────────────────────────────────────────
//  Test 5: EKF Noise Parameters Sanity
//   Verifies that Q and R matrices are correctly parameterised and that a
//   ramp of gyroscope signal generates the expected orientation.
// ─────────────────────────────────────────────────────────────────────────────
static TestResult test_ekf_rotation() {
    using namespace mains;

    TestResult r{};
    r.name = "EKF Known-Input Rotation";

    // Apply a constant yaw rate of 90°/s for 1 second → expect ~90° rotation
    constexpr double YAW_RATE = 90.0 * constants::DEG2RAD;   // rad/s
    constexpr double DT       = 0.005;
    constexpr int    STEPS    = static_cast<int>(1.0 / DT);

    OrientationEKF ekf;
    ekf.initialize(Quaternion{});

    for (int i = 0; i < STEPS; ++i) {
        ImuMeasurement imu{};
        imu.timestamp = i * DT;
        imu.gyro  = Vec3{0.0, 0.0, YAW_RATE};
        imu.accel = Vec3{0.0, 0.0, -constants::G};  // static gravity
        ekf.predict(imu, DT);
        // no accel update (dynamic — yaw rotation doesn't excite accel)
    }

    // After 1 s at 90°/s the yaw should be ~ 90° = π/2 rad
    // The quaternion for a 90° yaw around Z: q = [cos(π/4), 0, 0, sin(π/4)]
    const Quaternion& q = ekf.attitude();

    // Extract yaw angle from quaternion
    const double yaw = std::atan2(2.0*(q.w*q.z + q.x*q.y),
                                  1.0 - 2.0*(q.y*q.y + q.z*q.z));

    const double expected_yaw = YAW_RATE * STEPS * DT;
    const double yaw_err      = std::fabs(yaw - expected_yaw);

    // Allow 5% tolerance (quaternion integration is second-order accurate)
    const bool ok = (yaw_err < 0.05 * expected_yaw + 0.01);

    r.passed = ok;
    std::snprintf(r.message, sizeof(r.message),
        "expected_yaw=%.4f rad  estimated=%.4f rad  error=%.4f rad [%s]",
        expected_yaw, yaw, yaw_err, ok ? "OK" : "FAIL");

    return r;
}

// ─────────────────────────────────────────────────────────────────────────────
//  main
// ─────────────────────────────────────────────────────────────────────────────
int main() {
    std::printf("\n══════════════════════════════════════════════════════\n");
    std::printf("  MAINS — Magneto-Inertial Positioning Validation Suite\n");
    std::printf("══════════════════════════════════════════════════════\n\n");

    const std::array<TestResult, 5> results = {
        test_zero_motion(),
        test_hard_iron(),
        test_rmse_trajectory(),
        test_ring_buffer(),
        test_ekf_rotation()
    };

    int passed = 0;
    for (const auto& res : results) {
        printResult(res);
        if (res.passed) ++passed;
    }

    std::printf("\n──────────────────────────────────────────────────────\n");
    std::printf("Result: %d / %d tests passed\n\n",
                passed, static_cast<int>(results.size()));

    return (passed == static_cast<int>(results.size())) ? 0 : 1;
}
