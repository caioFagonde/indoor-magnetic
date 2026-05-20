package org.mains

import android.app.Notification
import android.app.NotificationChannel
import android.app.NotificationManager
import android.app.Service
import android.content.Context
import android.content.Intent
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener2
import android.hardware.SensorManager
import android.os.Build
import android.os.IBinder
import android.util.Log
import java.util.concurrent.Executors
import java.util.concurrent.ScheduledExecutorService
import java.util.concurrent.TimeUnit

/**
 * MainsSensorService.kt
 * * Android Background Foreground Service capturing high-frequency physical sensors
 * and feeding measurements into the MAINS C++ engine via direct JNI interfaces.
 */
class MainsSensorService : Service(), SensorEventListener2 {

    private lateinit var sensorManager: SensorManager
    private var accelSensor: Sensor? = null
    private var gyroSensor: Sensor? = null
    private var magSensor: Sensor? = null

    private var scheduler: ScheduledExecutorService? = null

    // Temporal storage for aligning high-frequency streams
    private var lastAccel = FloatArray(3)
    private var lastGyro = FloatArray(3)
    private var hasAccel = false
    private var hasGyro = false

    companion object {
        private const val TAG = "MAINS_Service"
        private const val CHANNEL_ID = "MainsSensorChannel"
        private const val NOTIFICATION_ID = 2601

        init {
            // Load compiled native binary containing JNI methods
            System.loadLibrary("mains_native")
        }
    }

    // Define native functions matching mains_jni.cpp
    private native fun nativeInitialize(
        initialX: Double, initialY: Double, initialZ: Double,
        mapCoords: FloatArray, mapFields: FloatArray, nodeCount: Int
    ): Boolean

    private native fun nativeStart()
    private native fun nativeStop()
    private native fun nativePushImu(
        timestamp: Double,
        ax: Double, ay: Double, az: Double,
        gx: Double, gy: Double, gz: Double
    )
    private native fun nativePushMag(
        timestamp: Double,
        mx: Double, my: Double, mz: Double
    )

    override fun onCreate() {
        super.onCreate()
        sensorManager = getSystemService(Context.SENSOR_SERVICE) as SensorManager
        
        accelSensor = sensorManager.getDefaultSensor(Sensor.TYPE_ACCELEROMETER)
        gyroSensor = sensorManager.getDefaultSensor(Sensor.TYPE_GYROSCOPE)
        magSensor = sensorManager.getDefaultSensor(Sensor.TYPE_MAGNETIC_FIELD)

        createNotificationChannel()
    }

    override fun onStartCommand(intent: Intent?, flags: Int, startId: Int): Int {
        // Enforce foreground execution state to bypass Android CPU limits
        startForeground(NOTIFICATION_ID, buildForegroundNotification())

        // Load synthetic testing map arrays
        val (coords, fields) = generateSyntheticMap()
        
        // Initialize at local origin (0, 0, 0)
        val initSuccess = nativeInitialize(0.0, 0.0, 0.0, coords, fields, coords.size / 3)
        
        if (initSuccess) {
            nativeStart()
            registerSensors()
            startStatePolling()
        } else {
            Log.e(TAG, "Initialization of C++ Engine failed.")
            stopSelf()
        }

        return START_NOT_STICKY
    }

    private fun registerSensors() {
        // Register at maximum possible rate: SENSOR_DELAY_FASTEST (~200Hz - 400Hz depending on hardware)
        accelSensor?.let { sensorManager.registerListener(this, it, SensorManager.SENSOR_DELAY_FASTEST) }
        gyroSensor?.let { sensorManager.registerListener(this, it, SensorManager.SENSOR_DELAY_FASTEST) }
        magSensor?.let { sensorManager.registerListener(this, it, SensorManager.SENSOR_DELAY_FASTEST) }
    }

    private fun startStatePolling() {
        scheduler = Executors.newSingleThreadScheduledExecutor()
        val poseBuffer = FloatArray(4) // [x, y, z, confidence]

        scheduler?.scheduleAtFixedRate({
            if (nativePollPose(poseBuffer)) {
                Log.d(TAG, String.format(
                    "Fused Update -> Pos: [%.3f, %.3f, %.3f] | Conf: %.2f%%",
                    poseBuffer[0], poseBuffer[1], poseBuffer[2], poseBuffer[3] * 100.0
                ))
                // Broadcast this update to the React UI context if active
                sendLocationBroadcast(poseBuffer[0], poseBuffer[1], poseBuffer[2], poseBuffer[3])
            }
        }, 0, 50, TimeUnit.MILLISECONDS) // 20 Hz output polling
    }

    private fun sendLocationBroadcast(x: Float, y: Float, z: Float, conf: Float) {
        val intent = Intent("MAINS_POSE_UPDATE").apply {
            putExtra("x", x)
            putExtra("y", y)
            putExtra("z", z)
            putExtra("confidence", conf)
        }
        sendBroadcast(intent)
    }

    override fun onSensorChanged(event: SensorEvent?) {
        if (event == null) return

        // Native calls expect timestamp in seconds
        val timestampSec = event.timestamp / 1_000_000_000.0

        when (event.sensor.type) {
            Sensor.TYPE_ACCELEROMETER -> {
                System.arraycopy(event.values, 0, lastAccel, 0, 3)
                hasAccel = true
                dispatchImu(timestampSec)
            }
            Sensor.TYPE_GYROSCOPE -> {
                System.arraycopy(event.values, 0, lastGyro, 0, 3)
                hasGyro = true
                dispatchImu(timestampSec)
            }
            Sensor.TYPE_MAGNETIC_FIELD -> {
                // Microtesla input aligns perfectly with our C++ definitions
                nativePushMag(
                    timestampSec,
                    event.values[0].toDouble(),
                    event.values[1].toDouble(),
                    event.values[2].toDouble()
                )
            }
        }
    }

    private fun dispatchImu(timestampSec: Double) {
        if (hasAccel && hasGyro) {
            nativePushImu(
                timestampSec,
                lastAccel[0].toDouble(), lastAccel[1].toDouble(), lastAccel[2].toDouble(),
                lastGyro[0].toDouble(), lastGyro[1].toDouble(), lastGyro[2].toDouble()
            )
            hasAccel = false
            hasGyro = false
        }
    }

    private fun generateSyntheticMap(): Pair<FloatArray, FloatArray> {
        // Build a synthetic 5x5 grid map matching C++ spec (validation_suite.cpp)
        val grid = 5
        val spacing = 5.0f
        val count = grid * grid
        val coords = FloatArray(count * 3)
        val fields = FloatArray(count * 3)

        for (ix in 0 until grid) {
            for (iy in 0 until grid) {
                val idx = ix * grid + iy
                val px = ix * spacing
                val py = iy * spacing
                val pz = 0.0f

                coords[idx * 3 + 0] = px
                coords[idx * 3 + 1] = py
                coords[idx * 3 + 2] = pz

                // Flat earth field approximation (20.0, 0.0, 45.0) μT
                fields[idx * 3 + 0] = 20.0f
                fields[idx * 3 + 1] = 0.0f
                fields[idx * 3 + 2] = 45.0f
            }
        }
        return Pair(coords, fields)
    }

    override fun onFlushCompleted(sensor: Sensor?) {}

    override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) {
        Log.d(TAG, "Sensor ${sensor?.name} accuracy changed to: $accuracy")
    }

    override fun onBind(intent: Intent?): IBinder? = null

    override fun onDestroy() {
        sensorManager.unregisterListener(this)
        scheduler?.shutdown()
        nativeStop()
        super.onDestroy()
    }

    private fun buildForegroundNotification(): Notification {
        return Notification.Builder(this, CHANNEL_ID)
            .setContentTitle("MAINS Core Active")
            .setContentText("Synthesizing 9-Axis sensor topology in real-time.")
            .setSmallIcon(android.R.drawable.ic_menu_compass)
            .setOngoing(true)
            .build()
    }

    private fun createNotificationChannel() {
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.O) {
            val serviceChannel = NotificationChannel(
                CHANNEL_ID,
                "MAINS Tracking Channel",
                NotificationManager.IMPORTANCE_LOW
            )
            val manager = getSystemService(NotificationManager::class.java)
            manager?.createNotificationChannel(serviceChannel)
        }
    }

    private native fun nativePollPose(outPose: FloatArray): Boolean
    private native fun nativePollDiagnostics(): DoubleArray
}