/**
 * MAINS — mains_system.hpp
 * Top-level system orchestrator: wires all modules together with the
 * three-thread pipeline defined in the architecture specification.
 *
 * Thread model:
 *
 *   ┌──────────────────────┐
 *   │ High-Frequency Thread│  IMU @ 100-400 Hz
 *   │  EKF predict step    │──► imu_ring_ ──────────────┐
 *   │  State snapshots     │──► state_ring_ ─────────────┤
 *   └──────────────────────┘                             │
 *                                                        ▼
 *   ┌──────────────────────┐                 ┌───────────────────────┐
 *   │ Magnetometer Thread  │  Mag @ 10-20 Hz │ Low-Frequency Thread  │
 *   │  (external push)     │──► mag_ring_ ──►│  Mag gradient         │
 *   └──────────────────────┘                 │  WKNN localizer       │
 *                                            │  Particle filter      │
 *                                            │──► pose_ring_         │
 *                                            └───────────────────────┘
 *                                                        │
 *                                                        ▼
 *                                            ┌───────────────────────┐
 *                                            │ UI / Consumer Thread  │
 *                                            │  pollPose()           │
 *                                            └───────────────────────┘
 *
 * All inter-thread data travels through lock-free SPSC ring buffers.
 * No mutex, no condition variable on the hot IMU path.
 *
 * Memory: zero heap allocations after construction.
 */
#pragma once

#include "types.hpp"
#include "ekf.hpp"
#include "mag_gradient.hpp"
#include "wknn.hpp"
#include "particle_filter.hpp"
#include "gpr_map.hpp"
#include "kdtree.hpp"
#include "ring_buffer.hpp"

#include <atomic>
#include <thread>
#include <condition_variable>
#include <mutex>
#include <cstdint>
#include <array>

namespace mains {

// ─────────────────────────────────────────────────────────────────────────────
// System configuration — pass to MAINSSystem::initialize()
// ─────────────────────────────────────────────────────────────────────────────
struct SystemConfig {
    // ── Sensor rates ───────────────────────────────────────────────────
    double imu_rate_hz{200.0};   ///< Expected IMU sample rate (Hz)
    double mag_rate_hz{20.0};    ///< Expected mag sample rate (Hz)
    double lf_rate_hz{15.0};     ///< Low-frequency processing rate (Hz)

    // ── EKF noise parameters ────────────────────────────────────────────
    double gyro_noise_std{constants::GYRO_NOISE_STD};
    double gyro_bias_std{constants::GYRO_BIAS_STD};
    double accel_noise_std{constants::ACCEL_NOISE_STD};
    double accel_bias_std{constants::ACCEL_BIAS_STD};

    // ── Particle filter ─────────────────────────────────────────────────
    int    n_particles{constants::MAX_PARTICLES};
    double pf_motion_sigma{constants::PF_MOTION_SIGMA};
    double pf_obs_sigma{constants::PF_MEAS_SIGMA};
    uint64_t pf_seed{42};

    // ── GPR map ─────────────────────────────────────────────────────────
    double gpr_length_scale{constants::GPR_LENGTH_SCALE};
    double gpr_signal_var{constants::GPR_SIGNAL_VAR};
    double gpr_noise_var{constants::GPR_NOISE_VAR};

    // ── WKNN ────────────────────────────────────────────────────────────
    int    wknn_k{7};
    double wknn_sigma{2.0};    ///< μT
    double wknn_sigma_cos{0.05};

    // ── Initial position estimate ────────────────────────────────────────
    Vec3 initial_position{0.0, 0.0, 0.0};
    Vec3 initial_pos_cov{4.0, 4.0, 1.0};   ///< diagonal (m²)
};

// ─────────────────────────────────────────────────────────────────────────────
// MapData — caller-owned magnetic map; must outlive MAINSSystem
// ─────────────────────────────────────────────────────────────────────────────
struct MapData {
    const MapNode* nodes{nullptr};  ///< Pointer to pre-built map node array
    int            count{0};        ///< Number of nodes
};

// ─────────────────────────────────────────────────────────────────────────────
// MAINSSystem
// ─────────────────────────────────────────────────────────────────────────────
class MAINSSystem {
public:
    // ── Lifecycle ─────────────────────────────────────────────────────────
    MAINSSystem() noexcept = default;
    ~MAINSSystem() noexcept;

    MAINSSystem(const MAINSSystem&)            = delete;
    MAINSSystem& operator=(const MAINSSystem&) = delete;

    /**
     * @brief Configure and build the internal map structures.
     *
     * Must be called before start(). Builds the KD-tree and (optionally)
     * the GPR model from the provided map data.
     *
     * @param cfg      System configuration
     * @param map      Magnetic fingerprint map (caller owns; must outlive system)
     * @param use_gpr  If true, also fit the GPR model (may take ~50 ms for
     *                 MAX_GPR_POINTS points; do on a background thread).
     * @return true on success; false if map is empty or config is invalid.
     */
    [[nodiscard]] bool initialize(const SystemConfig& cfg,
                                  const MapData&      map,
                                  bool                use_gpr = false) noexcept;

    /**
     * @brief Start the low-frequency processing thread.
     *
     * The high-frequency path runs inline (pushIMU / pushMag are called
     * directly from the sensor callback thread — no thread is spawned for it).
     */
    void start() noexcept;

    /**
     * @brief Signal all threads to stop and join them.
     *
     * Blocks until the LF thread has exited. Safe to call from any thread.
     */
    void stop() noexcept;

    // ── Sensor ingestion (hot path — call from sensor callback thread) ──
    /**
     * @brief Push one IMU sample into the pipeline.
     *
     * Runs the EKF predict step inline (no thread hop).
     * Drops the sample if the ring buffer is full.
     *
     * @param imu  Calibrated IMU measurement in body-frame.
     */
    void pushIMU(const ImuMeasurement& imu) noexcept;

    /**
     * @brief Push one magnetometer sample into the pipeline.
     *
     * The field must be expressed in the navigation frame
     * (rotate by the current DCM before calling, or call pushMagBody()
     *  if you want the system to rotate it using the current attitude).
     *
     * @param mag  Calibrated magnetometer sample in navigation frame (μT).
     */
    void pushMag(const MagMeasurement& mag) noexcept;

    /**
     * @brief Push one magnetometer sample expressed in the body frame.
     *
     * The system rotates it into the navigation frame using the most recent
     * EKF quaternion estimate.
     */
    void pushMagBody(const MagMeasurement& mag_body) noexcept;

    // ── Output (UI thread) ────────────────────────────────────────────────
    /**
     * @brief Non-blocking poll for the latest fused position estimate.
     *
     * Drains the pose ring and returns the most recent entry.
     *
     * @param[out] out  Populated with the latest estimate on success.
     * @return true if a new estimate was available; false if ring was empty.
     */
    [[nodiscard]] bool pollPose(PositionEstimate& out) noexcept;

    /**
     * @brief Non-blocking poll for the latest EKF orientation state.
     * @param[out] out  Populated with the latest EKF state on success.
     * @return true if new state was available.
     */
    [[nodiscard]] bool pollEKFState(EKFState& out) noexcept;

    // ── Diagnostics ───────────────────────────────────────────────────────
    struct Diagnostics {
        uint64_t imu_samples_processed{0};
        uint64_t mag_samples_processed{0};
        uint64_t pf_updates{0};
        uint64_t imu_ring_overflows{0};
        uint64_t mag_ring_overflows{0};
        double   last_lf_cycle_ms{0.0};  ///< Wall-clock time of last LF step
    };

    [[nodiscard]] Diagnostics getDiagnostics() const noexcept;

private:
    // ── Module instances (all on the stack / BSS) ─────────────────────────
    OrientationEKF      ekf_{};
    MagGradientEstimator mag_grad_{};
    WKNNLocalizer       wknn_{};
    ParticleFilter      pf_{};
    GPRMap              gpr_{};

    using Tree = KDTree3D<constants::MAX_MAP_NODES>;
    Tree kdtree_{};

    // Local copy of map nodes (up to MAX_MAP_NODES)
    std::array<MapNode, constants::MAX_MAP_NODES> map_nodes_{};
    int  map_count_{0};

    // ── Inter-thread ring buffers ─────────────────────────────────────────
    ImuRingBuffer    imu_ring_{};     ///< HF → LF (EKF state snapshots)
    MagRingBuffer    mag_ring_{};     ///< Mag callbacks → LF thread
    StateRingBuffer  state_ring_{};   ///< EKF states for LF thread
    PoseRingBuffer   pose_ring_{};    ///< LF → UI

    // ── Thread control ────────────────────────────────────────────────────
    std::atomic<bool>       running_{false};
    std::thread             lf_thread_{};

    // Condition variable to wake the LF thread when new mag data arrives
    std::mutex              lf_cv_mutex_{};
    std::condition_variable lf_cv_{};
    std::atomic<bool>       lf_wakeup_{false};

    // ── Configuration snapshot ────────────────────────────────────────────
    SystemConfig cfg_{};
    bool         initialized_{false};
    bool         use_gpr_{false};

    // ── State shared across hot-path calls ────────────────────────────────
    // Protected by the fact that only one sensor-callback thread writes:
    double       last_imu_ts_{-1.0};
    Vec3         last_mag_n_{};       ///< Most recent nav-frame mag field
    Vec3         last_position_n_{};  ///< Position from last PF estimate
    EKFState     latest_ekf_{};       ///< Snapshot for mag rotation

    // ── Atomics for diagnostics ───────────────────────────────────────────
    std::atomic<uint64_t> imu_count_{0};
    std::atomic<uint64_t> mag_count_{0};
    std::atomic<uint64_t> pf_count_{0};
    std::atomic<uint64_t> imu_overflow_{0};
    std::atomic<uint64_t> mag_overflow_{0};
    // last_lf_ms_ written only from LF thread; read from diagnostics
    double last_lf_ms_{0.0};

    // ── LF thread function ────────────────────────────────────────────────
    void lfThreadLoop() noexcept;

    /**
     * @brief Run one low-frequency fusion cycle.
     * Called from the LF thread each time the condition variable fires.
     *
     * Drains the state ring, runs gradient estimation, WKNN, PF update,
     * PF resample, and publishes a PositionEstimate to pose_ring_.
     */
    void runLFCycle() noexcept;
};

} // namespace mains
