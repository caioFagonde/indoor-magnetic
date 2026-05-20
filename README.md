MAINS: Magneto-Inertial Indoor Positioning System

This repository hosts the core source files, continuous-time mathematical models, and deployment configurations for the Magneto-Inertial Indoor Positioning System (MAINS).

Designed for high-performance navigation in GNSS-denied environments, the engine resolves orientation and tracking drift without pre-installed radio infrastructure by treating local building magnetic distortions as a spatially stable topological landscape.

1. Mathematical Architecture & Concepts

1.1 9-Axis Extended Kalman Filter (EKF)

Physical gyroscope sensors suffer from an unbounded, stochastic bias drift. Because yaw (heading) is unobservable through local gravity, gyroscope integration errors scale quadratically over time.

The MAINS EKF solves this by tracking a 10-dimensional state vector $\mathbf{x} \in \mathbb{R}^{10}$ consisting of the orientation unit quaternion $\mathbf{q}$, 3-axis gyroscope biases $\mathbf{b}_g$, and 3-axis accelerometer biases $\mathbf{b}_a$:


$$\mathbf{x} = \begin{bmatrix} \mathbf{q}^T & \mathbf{b}_g^T & \mathbf{b}_a^T \end{bmatrix}^T$$

Prediction Step (High-Frequency, ~200Hz - 400Hz): Propagates state kinematics using raw angular velocity values ($\boldsymbol{\omega}_m$) mapped into the quaternion derivative.

Correction Step (Low-Frequency, ~15Hz): Anchors state variables by evaluating measurement residuals against the local gravity vector and georeferenced magnetic reference maps rotated using the Direction Cosine Matrix (DCM).

1.2 Maxwell-Compliant Magnetic Odometry

According to Maxwell's magnetostatic equations, in an environment free of local charge currents, the spatial magnetic gradient matrix $\mathbf{J}_M \in \mathbb{R}^{3 \times 3}$ must be strictly symmetric and traceless:


$$\nabla \cdot \mathbf{M} = 0 \implies \operatorname{tr}(\mathbf{J}_M) = 0$$

$$\nabla \times \mathbf{M} = \mathbf{0} \implies \mathbf{J}_M = \mathbf{J}_M^T$$

By evaluating the temporal derivative of the magnetic field measurement ($\dot{\mathbf{M}}$) and decoupling the device's angular velocities ($\boldsymbol{\omega}$), the system inverts the gradient matrix to extract relative linear translation velocity ($\mathbf{v}$):


$$\mathbf{v} = \mathbf{J}_M^{-1} \left( \dot{\mathbf{M}} + \boldsymbol{\omega} \times \mathbf{M} \right)$$

This velocity vector drives the propagation step of a Monte Carlo Particle Filter, bounding dead reckoning drift.

2. Directory Structure

MainsPositioning/
├── app/
│   ├── build.gradle.kts       # Gradle module configuration
│   └── src/
│       └── main/
│           ├── AndroidManifest.xml
│           ├── cpp/
│           │   ├── CMakeLists.txt  # Native cross-compilation definitions
│           │   ├── mains_jni.cpp   # Zero-copy native memory bridge
│           │   ├── include/        # Core C++ header definitions
│           │   └── src/            # Core C++ source files
│           └── kotlin/
│               └── org/mains/
│                   ├── MainActivity.kt
│                   └── MainsSensorService.kt  # High-frequency foreground service
├── tests/
│   └── validation_suite.cpp   # Host-side deterministic tests
├── install.sh                 # Unified automation utility
├── .gitignore
└── README.md


3. High-Performance Mobile Threading Model

To preserve battery and prevent UI stutter, execution is split into three decoupled threads communicating via lock-free, Cache-friendly, Single-Producer/Single-Consumer (SPSC) ring buffers:

High-Frequency Thread (Android Sensor Event, ~200Hz+): Captures raw IMU values, runs the EKF prediction step, and pushes state snapshots to state_ring_.

Low-Frequency Worker Thread (Background, ~15Hz): Drains state_ring_ and mag_ring_. Computes magnetic odometry, queries KD-tree spatial landmarks, runs particle filter corrections, and outputs fused positions to pose_ring_.

UI/Consumer Thread (Main Thread, ~60Hz/120Hz): Periodically polls pose_ring_ without locks or context switches, rendering coordinates smoothly on the map canvas.

4. Pure-CLI Build, Test, and Deployment Workflows

Since this project rejects IDE dependency bloat, you can manage the entire application lifecycle directly from the terminal.

4.1 Automated Bootstrap and Deployment

The absolute simplest way to compile, run tests, and deploy to your phone is by executing install.sh.

This script checks for dependencies, installs missing SDK/NDK elements, verifies the math on your host system, compiles the code for Android, transfers the APK, and opens a telemetry log output:

chmod +x install.sh
./install.sh


4.2 Manual Commands Breakdown

Running C++ Math Verification on the Host

Verify EKF stability, covariance bounds, and GPR regression correctness on your local CPU before compiling for the mobile device:

mkdir -p tests/build_host
cd tests/build_host
cmake ../..
make mains_validate
./mains_validate
cd ../..


Compiling the ARM64 Android Binary

Assemble the debug package from the command line using the Gradle Wrapper:

./gradlew assembleDebug


The compiled installation package will be generated at:

app/build/outputs/apk/debug/app-debug.apk

Deploying and Querying Telemetry Logs

To manually install the compiled package and stream live JNI logs:

# Push binary to phone
adb install -r app/build/outputs/apk/debug/app-debug.apk

# Launch foreground tracking service
adb shell am start-foreground-service -n org.mains/.MainsSensorService

# Stream real-time positioning updates and EKF states
adb logcat -s MAINS_JNI:V MAINS_Service:D
