/**
 * MAINS — mains_jni.cpp
 * * Direct High-Frequency Native JNI Bridge linking Android Hardware 
 * Sensor callbacks to the C++ MAINS Core Engine.
 * * This bridge maintains strict memory-safe pointer alignment and
 * maximizes CPU registers on AArch64 targets by keeping memory copies
 * completely flat.
 */

#include <jni.h>
#include <android/log.h>
#include "types.hpp"
#include "mains_system.hpp"

#define LOG_TAG "MAINS_JNI"
#define LOGD(...) __android_log_print(ANDROID_LOG_DEBUG, LOG_TAG, __VA_ARGS__)
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, LOG_TAG, __VA_ARGS__)

// Static global instantiation of the MAINS engine
static mains::MAINSSystem g_mains_system;

// Global array to store initialized map nodes safely
static std::vector<mains::MapNode> g_map_nodes;

extern "C" {

/**
 * JNI Method: Java_org_mains_MainsSensorService_nativeInitialize
 * * Sets up configurations, unpacks the spatial magnetic database,
 * builds the balanced KD-Tree, and instantiates the state vectors.
 */
JNIEXPORT jboolean JNICALL
Java_org_mains_MainsSensorService_nativeInitialize(
    JNIEnv* env,
    jobject thiz,
    jdouble initial_x,
    jdouble initial_y,
    jdouble initial_z,
    jfloatArray map_coords,
    jfloatArray map_fields,
    jint node_count
) {
    if (node_count <= 0) {
        LOGE("Initialization failed: Map node count is zero.");
        return JNI_FALSE;
    }

    // Capture elements from the Java arrays
    jfloat* coords = env->GetFloatArrayElements(map_coords, nullptr);
    jfloat* fields = env->GetFloatArrayElements(map_fields, nullptr);

    if (!coords || !fields) {
        LOGE("Initialization failed: Unable to acquire map array references.");
        return JNI_FALSE;
    }

    // Allocate and format our map cache
    g_map_nodes.clear();
    g_map_nodes.resize(node_count);

    for (int i = 0; i < node_count; ++i) {
        g_map_nodes[i].position.x = coords[i * 3 + 0];
        g_map_nodes[i].position.y = coords[i * 3 + 1];
        g_map_nodes[i].position.z = coords[i * 3 + 2];

        g_map_nodes[i].field_n.x  = fields[i * 3 + 0];
        g_map_nodes[i].field_n.y  = fields[i * 3 + 1];
        g_map_nodes[i].field_n.z  = fields[i * 3 + 2];

        g_map_nodes[i].intensity  = static_cast<float>(g_map_nodes[i].field_n.norm());
    }

    // Release native references
    env->ReleaseFloatArrayElements(map_coords, coords, JNI_ABORT);
    env->ReleaseFloatArrayElements(map_fields, fields, JNI_ABORT);

    // Populate system config with robust, field-tested mobile parameters
    mains::SystemConfig cfg;
    cfg.imu_rate_hz = 200.0;
    cfg.mag_rate_hz = 20.0;
    cfg.lf_rate_hz  = 15.0;

    cfg.gyro_noise_std  = 0.0012; // rad/s/sqrt(Hz)
    cfg.gyro_bias_std   = 0.0001; // rad/s^2/sqrt(Hz)
    cfg.accel_noise_std = 0.015;  // m/s^2/sqrt(Hz)
    cfg.accel_bias_std  = 0.0002; // m/s^3/sqrt(Hz)

    cfg.initial_position = mains::Vec3{initial_x, initial_y, initial_z};
    cfg.initial_pos_cov  = mains::Vec3{1.0, 1.0, 0.1}; // 1 meter uncertainty

    mains::MapData map_data;
    map_data.nodes = g_map_nodes.data();
    map_data.count = node_count;

    bool result = g_mains_system.initialize(cfg, map_data, false);
    if (result) {
        LOGD("MAINS successfully initialized at position: [%.2f, %.2f, %.2f]", initial_x, initial_y, initial_z);
        return JNI_TRUE;
    } else {
        LOGE("MAINS initialization returned failure during setup.");
        return JNI_FALSE;
    }
}

/**
 * JNI Method: Java_org_mains_MainsSensorService_nativeStart
 */
JNIEXPORT void JNICALL
Java_org_mains_MainsSensorService_nativeStart(JNIEnv* env, jobject thiz) {
    g_mains_system.start();
    LOGD("Low-Frequency background processing thread launched.");
}

/**
 * JNI Method: Java_org_mains_MainsSensorService_nativeStop
 */
JNIEXPORT void JNICALL
Java_org_mains_MainsSensorService_nativeStop(JNIEnv* env, jobject thiz) {
    g_mains_system.stop();
    LOGD("Low-Frequency background thread stopped.");
}

/**
 * JNI Method: Java_org_mains_MainsSensorService_nativePushImu
 * * Feeds high-frequency (200Hz+) IMU vector readings directly into
 * the lock-free state ring buffer.
 */
JNIEXPORT void JNICALL
Java_org_mains_MainsSensorService_nativePushImu(
    JNIEnv* env,
    jobject thiz,
    jdouble timestamp,
    jdouble ax, jdouble ay, jdouble az,
    jdouble gx, jdouble gy, jdouble gz
) {
    mains::ImuMeasurement imu;
    imu.timestamp = timestamp;
    imu.accel = mains::Vec3{ax, ay, az};
    imu.gyro  = mains::Vec3{gx, gy, gz};

    g_mains_system.pushIMU(imu);
}

/**
 * JNI Method: Java_org_mains_MainsSensorService_nativePushMag
 * * Feeds localized magnetic vectors from the physical sensor.
 */
JNIEXPORT void JNICALL
Java_org_mains_MainsSensorService_nativePushMag(
    JNIEnv* env,
    jobject thiz,
    jdouble timestamp,
    jdouble mx, jdouble my, jdouble mz
) {
    mains::MagMeasurement mag;
    mag.timestamp = timestamp;
    mag.field = mains::Vec3{mx, my, mz};

    g_mains_system.pushMagBody(mag); // Auto-rotates via the internal EKF DCM
}

/**
 * JNI Method: Java_org_mains_MainsSensorService_nativePollPose
 * * Non-blocking query to poll current state estimations.
 * Packs coordinates and confidence values into a flat float array.
 */
JNIEXPORT jboolean JNICALL
Java_org_mains_MainsSensorService_nativePollPose(
    JNIEnv* env,
    jobject thiz,
    jfloatArray out_pose // [x, y, z, confidence]
) {
    mains::PositionEstimate estimate;
    if (g_mains_system.pollPose(estimate)) {
        jfloat buffer[4];
        buffer[0] = static_cast<float>(estimate.position.x);
        buffer[1] = static_cast<float>(estimate.position.y);
        buffer[2] = static_cast<float>(estimate.position.z);
        buffer[3] = static_cast<float>(estimate.confidence);

        env->SetFloatArrayRegion(out_pose, 0, 4, buffer);
        return JNI_TRUE;
    }
    return JNI_FALSE;
}

/**
 * JNI Method: Java_org_mains_MainsSensorService_nativePollDiagnostics
 * * Exposes internal metrics (underflows, overflows, processing delays)
 * to verify thread behavior during active navigation.
 */
JNIEXPORT jdoubleArray JNICALL
Java_org_mains_MainsSensorService_nativePollDiagnostics(JNIEnv* env, jobject thiz) {
    mains::MAINSSystem::Diagnostics diag = g_mains_system.getDiagnostics();

    jdouble buffer[6];
    buffer[0] = static_cast<jdouble>(diag.imu_samples_processed);
    buffer[1] = static_cast<jdouble>(diag.mag_samples_processed);
    buffer[2] = static_cast<jdouble>(diag.pf_updates);
    buffer[3] = static_cast<jdouble>(diag.imu_ring_overflows);
    buffer[4] = static_cast<jdouble>(diag.mag_ring_overflows);
    buffer[5] = diag.last_lf_cycle_ms;

    jdoubleArray out = env->NewDoubleArray(6);
    env->SetDoubleArrayRegion(out, 0, 6, buffer);
    return out;
}

}