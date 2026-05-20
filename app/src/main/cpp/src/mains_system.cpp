/**
 * MAINS — mains_system.cpp
 * Top-level system orchestrator implementation.
 *
 * Threading model recap:
 *   • Hot path  — runs inline in the sensor callback thread:
 *                 pushIMU()     → EKF predict → state_ring_ push
 *                 pushMag()     → mag_ring_  push + LF wakeup
 *
 *   • LF thread — woken by mag arrivals or at lf_rate_hz:
 *                 drains state_ring_ (takes latest EKF pose)
 *                 drains mag_ring_  (processes each mag sample)
 *                 runs gradient estimator → WKNN → PF update → PF resample
 *                 publishes PositionEstimate → pose_ring_
 *
 *   • UI thread — calls pollPose() / pollEKFState() at any rate; non-blocking.
 */

#include "mains/mains_system.hpp"
#include "mains/math_utils.hpp"

#include <chrono>
#include <cmath>
#include <algorithm>
#include <cstring>

namespace mains {

using Clock = std::chrono::steady_clock;

// ─────────────────────────────────────────────────────────────────────────────
// Destructor — stop threads cleanly before member destruction
// ─────────────────────────────────────────────────────────────────────────────
MAINSSystem::~MAINSSystem() noexcept {
    stop();
}

// ─────────────────────────────────────────────────────────────────────────────
// initialize()
// ─────────────────────────────────────────────────────────────────────────────
bool MAINSSystem::initialize(const SystemConfig& cfg,
                              const MapData&      map,
                              bool                use_gpr) noexcept
{
    if (map.count <= 0 || map.nodes == nullptr) return false;
    if (cfg.n_particles < 1) return false;

    cfg_     = cfg;
    use_gpr_ = use_gpr;

    // ── 1. Copy map nodes (up to MAX_MAP_NODES) ───────────────────────────
    map_count_ = std::min(map.count, constants::MAX_MAP_NODES);
    for (int i = 0; i < map_count_; ++i) {
        map_nodes_[i] = map.nodes[i];
    }

    // ── 2. Build KD-tree ──────────────────────────────────────────────────
    kdtree_.build(map_nodes_.data(), map_count_);

    // ── 3. Optionally fit GPR model ───────────────────────────────────────
    if (use_gpr_) {
        gpr_ = GPRMap(cfg_.gpr_length_scale,
                      cfg_.gpr_signal_var,
                      cfg_.gpr_noise_var);

        const int gpr_n = std::min(map_count_, constants::MAX_GPR_POINTS);
        for (int i = 0; i < gpr_n; ++i) {
            [[maybe_unused]] bool _gpr_ok = gpr_.addTrainingPoint(map_nodes_[i].position, map_nodes_[i].field_n);
        }
        if (!gpr_.buildModel()) {
            // GPR build failed — fall back to WKNN-only
            use_gpr_ = false;
        }
    }

    // ── 4. Configure EKF ──────────────────────────────────────────────────
    ekf_.initialize(Quaternion{},                  // identity orientation
                    cfg_.gyro_noise_std,
                    cfg_.gyro_bias_std,
                    cfg_.accel_bias_std,
                    cfg_.accel_noise_std);

    // ── 5. Configure WKNN ────────────────────────────────────────────────
    wknn_ = WKNNLocalizer(cfg_.wknn_k,
                          cfg_.wknn_sigma,
                          cfg_.wknn_sigma_cos);

    // ── 6. Configure particle filter ─────────────────────────────────────
    pf_ = ParticleFilter(cfg_.n_particles,
                         cfg_.pf_obs_sigma,
                         cfg_.pf_motion_sigma,
                         cfg_.pf_seed);

    pf_.initialize(cfg_.initial_position, cfg_.initial_pos_cov);
    last_position_n_ = cfg_.initial_position;

    // ── 7. Reset rings and counters ───────────────────────────────────────
    imu_ring_.reset();
    mag_ring_.reset();
    state_ring_.reset();
    pose_ring_.reset();

    imu_count_.store(0);
    mag_count_.store(0);
    pf_count_.store(0);
    imu_overflow_.store(0);
    mag_overflow_.store(0);

    last_imu_ts_ = -1.0;
    initialized_ = true;
    return true;
}

// ─────────────────────────────────────────────────────────────────────────────
// start() / stop()
// ─────────────────────────────────────────────────────────────────────────────
void MAINSSystem::start() noexcept {
    if (!initialized_ || running_.load(std::memory_order_relaxed)) return;

    running_.store(true, std::memory_order_relaxed);
    lf_thread_ = std::thread([this] { lfThreadLoop(); });
}

void MAINSSystem::stop() noexcept {
    if (!running_.load(std::memory_order_relaxed)) return;

    running_.store(false, std::memory_order_release);

    // Wake the LF thread so it can see running_ == false
    {
        std::lock_guard<std::mutex> lk(lf_cv_mutex_);
        lf_wakeup_.store(true, std::memory_order_relaxed);
    }
    lf_cv_.notify_all();

    if (lf_thread_.joinable()) {
        lf_thread_.join();
    }
}

// ─────────────────────────────────────────────────────────────────────────────
// pushIMU()  — HOT PATH, sensor callback thread
// ─────────────────────────────────────────────────────────────────────────────
void MAINSSystem::pushIMU(const ImuMeasurement& imu) noexcept {
    if (!initialized_) return;

    // ── Compute dt ────────────────────────────────────────────────────────
    double dt = 0.0;
    if (last_imu_ts_ >= 0.0) {
        dt = imu.timestamp - last_imu_ts_;
    } else {
        // First sample — use nominal rate
        dt = (cfg_.imu_rate_hz > 0.0) ? (1.0 / cfg_.imu_rate_hz) : 0.005;
    }
    last_imu_ts_ = imu.timestamp;

    // Clamp dt to sane range (handles timestamp glitches / reset)
    if (dt <= 0.0 || dt > 0.5) {
        dt = (cfg_.imu_rate_hz > 0.0) ? (1.0 / cfg_.imu_rate_hz) : 0.005;
    }

    // ── EKF predict ───────────────────────────────────────────────────────
    ekf_.predict(imu, dt);
    ekf_.updateAccel(imu.accel);

    imu_count_.fetch_add(1, std::memory_order_relaxed);

    // ── Publish EKF state snapshot → state_ring_ ─────────────────────────
    // (The LF thread picks up the latest snapshot; intermediate frames are
    //  overwritten — only the most recent state matters for position fusion.)
    const EKFState snap = ekf_.state();

    if (!state_ring_.push(snap)) {
        imu_overflow_.fetch_add(1, std::memory_order_relaxed);
        // Drain one stale entry to make room (best-effort; SPSC rules allow
        // this only if we're the sole consumer — in the real system the LF
        // thread is the consumer, so we must not pop here; just drop)
    }

    // Cache for mag rotation (read by pushMagBody — same thread)
    latest_ekf_ = snap;
}

// ─────────────────────────────────────────────────────────────────────────────
// pushMag()  — already in nav-frame
// ─────────────────────────────────────────────────────────────────────────────
void MAINSSystem::pushMag(const MagMeasurement& mag) noexcept {
    if (!initialized_) return;

    last_mag_n_ = mag.field;

    if (!mag_ring_.push(mag)) {
        mag_overflow_.fetch_add(1, std::memory_order_relaxed);
    }

    mag_count_.fetch_add(1, std::memory_order_relaxed);

    // Notify LF thread
    {
        std::lock_guard<std::mutex> lk(lf_cv_mutex_);
        lf_wakeup_.store(true, std::memory_order_relaxed);
    }
    lf_cv_.notify_one();
}

// ─────────────────────────────────────────────────────────────────────────────
// pushMagBody()  — rotate to nav-frame first
// ─────────────────────────────────────────────────────────────────────────────
void MAINSSystem::pushMagBody(const MagMeasurement& mag_body) noexcept {
    if (!initialized_) return;

    // Rotate body-frame field to navigation frame using current DCM
    const Mat33 R   = math::quatToDCM(latest_ekf_.q);   // R: b→n
    const Vec3  fn  = math::mat33MulVec(R, mag_body.field);

    MagMeasurement mag_n;
    mag_n.timestamp = mag_body.timestamp;
    mag_n.field     = fn;

    pushMag(mag_n);
}

// ─────────────────────────────────────────────────────────────────────────────
// pollPose()  — UI thread
// ─────────────────────────────────────────────────────────────────────────────
bool MAINSSystem::pollPose(PositionEstimate& out) noexcept {
    // Drain all pending estimates; return the most recent
    bool got_one = false;
    PositionEstimate tmp{};

    pose_ring_.drain([&](const PositionEstimate& pe) {
        tmp     = pe;
        got_one = true;
    });

    if (got_one) out = tmp;
    return got_one;
}

// ─────────────────────────────────────────────────────────────────────────────
// pollEKFState()
// ─────────────────────────────────────────────────────────────────────────────
bool MAINSSystem::pollEKFState(EKFState& out) noexcept {
    // Drain state ring and take the most-recent entry
    bool got_one = false;
    EKFState tmp{};

    state_ring_.drain([&](const EKFState& s) {
        tmp     = s;
        got_one = true;
    });

    if (got_one) out = tmp;
    return got_one;
}

// ─────────────────────────────────────────────────────────────────────────────
// getDiagnostics()
// ─────────────────────────────────────────────────────────────────────────────
MAINSSystem::Diagnostics MAINSSystem::getDiagnostics() const noexcept {
    Diagnostics d;
    d.imu_samples_processed = imu_count_.load(std::memory_order_relaxed);
    d.mag_samples_processed = mag_count_.load(std::memory_order_relaxed);
    d.pf_updates            = pf_count_.load(std::memory_order_relaxed);
    d.imu_ring_overflows    = imu_overflow_.load(std::memory_order_relaxed);
    d.mag_ring_overflows    = mag_overflow_.load(std::memory_order_relaxed);
    d.last_lf_cycle_ms      = last_lf_ms_;
    return d;
}

// ─────────────────────────────────────────────────────────────────────────────
// lfThreadLoop()  — Low-frequency processing thread body
// ─────────────────────────────────────────────────────────────────────────────
void MAINSSystem::lfThreadLoop() noexcept {
    // Maximum wait before a forced LF cycle (battery guard: avoids busy-waiting)
    const double lf_period_ms =
        (cfg_.lf_rate_hz > 0.0) ? (1000.0 / cfg_.lf_rate_hz) : 66.6;

    const auto timeout =
        std::chrono::milliseconds(static_cast<int>(lf_period_ms));

    while (running_.load(std::memory_order_acquire)) {
        // ── Wait for new mag data or timeout ──────────────────────────────
        {
            std::unique_lock<std::mutex> lk(lf_cv_mutex_);
            lf_cv_.wait_for(lk, timeout, [this] {
                return lf_wakeup_.load(std::memory_order_relaxed) ||
                       !running_.load(std::memory_order_acquire);
            });
            lf_wakeup_.store(false, std::memory_order_relaxed);
        }

        if (!running_.load(std::memory_order_acquire)) break;

        // ── Run one LF fusion cycle ────────────────────────────────────────
        const auto t0 = Clock::now();
        runLFCycle();
        const auto t1 = Clock::now();

        last_lf_ms_ = std::chrono::duration<double, std::milli>(t1 - t0).count();
    }
}

// ─────────────────────────────────────────────────────────────────────────────
// runLFCycle()  — Core low-frequency fusion step
//
// Called each time a new magnetometer sample (or LF timeout) fires.
//
// Pipeline:
//   1. Drain state_ring_ → get latest EKF orientation + position
//   2. Drain mag_ring_  → process every new mag sample:
//        a. addSample() to magnetic gradient estimator
//        b. estimateGradient() → J_M (symmetric traceless)
//        c. computeVelocity()  → v_odo
//        d. Predict particle filter with Δpos = v_odo * Δt
//   3. Update particle filter with latest mag observation
//   4. Resample if Neff < N/2
//   5. Publish PositionEstimate to pose_ring_
// ─────────────────────────────────────────────────────────────────────────────
void MAINSSystem::runLFCycle() noexcept {
    // ── Step 1: drain latest EKF state snapshot ───────────────────────────
    EKFState latest_state{};
    bool     have_state = false;

    state_ring_.drain([&](const EKFState& s) {
        latest_state = s;
        have_state   = true;
    });

    if (!have_state) {
        latest_state = latest_ekf_;
    } else {
        latest_ekf_ = latest_state;
    }

    // Angular velocity used for gradient odometry compensation.
    // A production system would pass gyro_raw via its own ring; here we
    // conservatively use zero (equivalent to assuming slow rotation).
    const Vec3 omega_now{0.0, 0.0, 0.0};
    (void)omega_now;   // suppress unused-variable warning when gradient is unavailable

    // ── Step 2: drain and process all new magnetometer samples ───────────
    double last_mag_ts   = -1.0;
    Vec3   last_mag_field{};
    Vec3   prev_mag_field{};
    double prev_mag_ts   = -1.0;
    bool   have_mag      = false;

    mag_ring_.drain([&](const MagMeasurement& mag) {
        mag_grad_.addSample(last_position_n_, mag.field, mag.timestamp);

        if (have_mag) {
            Mat33 J_M{};
            if (mag_grad_.estimateGradient(J_M)) {
                const double dt_mag = mag.timestamp - prev_mag_ts;
                if (dt_mag > 1e-6) {
                    const Vec3 mag_dot =
                        (mag.field - prev_mag_field) * (1.0 / dt_mag);

                    Vec3 v_odo{};
                    const Vec3 zero_omega{0.0, 0.0, 0.0};
                    if (mag_grad_.computeVelocity(mag_dot, zero_omega, mag.field, v_odo)) {
                        pf_.predict(v_odo * dt_mag);
                        last_position_n_ = pf_.estimate().position;
                    }
                }
            }
        }

        prev_mag_field = mag.field;
        prev_mag_ts    = mag.timestamp;
        last_mag_field = mag.field;
        last_mag_ts    = mag.timestamp;
        have_mag       = true;
    });

    if (!have_mag) return;

    // ── Step 3: Particle filter magnetic observation update ───────────────
    pf_.update(last_mag_field, kdtree_, map_nodes_.data());
    pf_count_.fetch_add(1, std::memory_order_relaxed);

    // ── Step 4: Resample if Neff < N/2 ────────────────────────────────────
    if (pf_.effectiveN() < static_cast<double>(pf_.nParticles()) * 0.5) {
        pf_.resample();
    }

    // ── Step 5: Build and publish PositionEstimate ────────────────────────
    PositionEstimate pe = pf_.estimate();
    pe.timestamp = last_mag_ts;

    // Augment confidence with WKNN cosine-similarity localizer result
    Vec3 wknn_pos{};
    const bool wknn_ok =
        wknn_.localizeCosine(last_mag_field, kdtree_,
                              map_nodes_.data(), map_count_, wknn_pos);
    if (wknn_ok) {
        // Use a fixed WKNN confidence of 0.5 (conservative);
        // blend geometrically with PF confidence
        pe.confidence = std::sqrt(pe.confidence * 0.5);
        (void)wknn_pos;
    }

    last_position_n_ = pe.position;

    if (!pose_ring_.push(pe)) {
        // Pose ring full (UI thread lagging) — drop oldest; safe for SPSC
        // because UI thread is the sole consumer.
        PositionEstimate discard{};
        [[maybe_unused]] bool _popped = pose_ring_.pop(discard);
        [[maybe_unused]] bool _pushed = pose_ring_.push(pe);
    }
}

} // namespace mains
