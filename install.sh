#!/usr/bin/env bash

# ==============================================================================
#  MAINS — AUTOMATED CLI BUILD, TEST, AND DEPLOYMENT SCRIPT
#  Designed for Linux and macOS environments. Zero-IDE setup.
# ==============================================================================

set -uo pipefail

# --- Color Definitions for UI/UX Telemetry ---
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[0;33m'
BLUE='\033[0;34m'
CYAN='\033[0;36m'
BOLD='\033[1m'
NC='\033[0m' # No Color

# --- Console Logging Helpers ---
log_info() {
    printf "${BLUE}${BOLD}[INFO]${NC} %b\n" "$1"
}
log_warn() {
    printf "${YELLOW}${BOLD}[WARN]${NC} %b\n" "$1"
}
log_error() {
    printf "${RED}${BOLD}[ERROR]${NC} %b\n" "$1" >&2
}
log_success() {
    printf "${GREEN}${BOLD}[SUCCESS]${NC} %b\n" "$1"
}

# --- Banner ---
clear
printf "${CYAN}${BOLD}"
printf "======================================================================\n"
printf "  MAINS Engine — CLI Boostrapper, Test Runner & Android Deployer     \n"
printf "======================================================================\n"
printf "${NC}\n"

# ==============================================================================
#  1. PRE-FLIGHT SYSTEM VERIFICATION
# ==============================================================================

log_info "Initiating system pre-flight verification..."

# Check basic core utilities
for cmd in git cmake make curl unzip; do
    if ! command -v "$cmd" &>/dev/null; then
        log_error "Missing required core utility: ${BOLD}$cmd${NC}. Please install it via your package manager."
        exit 1
    fi
done
log_success "Core utilities verified (git, cmake, make, curl, unzip)."

# Check for Java JDK
if ! command -v java &>/dev/null; then
    log_error "Java runtime not detected. Gradle requires JDK 17 or JDK 21 to build target SDK 34."
    log_error "Please install a JDK (e.g., OpenJDK 17) and try again."
    exit 1
else
    java_ver=$(java -version 2>&1 | head -n 1 | awk -F '"' '{print $2}' | cut -d'.' -f1)
    if [ -z "$java_ver" ]; then
        # Handle different output formats (e.g. openjdk 17.x.x vs 1.8.x)
        java_ver=$(java -version 2>&1 | head -n 1 | awk '{print $3}' | tr -d '"' | cut -d'.' -f1)
    fi
    log_info "Detected Java version: ${BOLD}$java_ver${NC}"
fi

# ==============================================================================
#  2. DETECT OR BOOTSTRAP ANDROID SDK / NDK
# ==============================================================================

# Attempt to locate existing Android SDK
if [ -z "${ANDROID_HOME:-}" ]; then
    log_warn "ANDROID_HOME environment variable not set. Searching default system paths..."
    DEFAULT_PATHS=(
        "$HOME/Android/Sdk"
        "$HOME/Library/Android/sdk"
        "/usr/lib/android-sdk"
        "/Library/Android/sdk"
    )
    for path in "${DEFAULT_PATHS[@]}"; do
        if [ -d "$path" ]; then
            export ANDROID_HOME="$path"
            log_success "Found Android SDK dynamically at: ${BOLD}$ANDROID_HOME${NC}"
            break
        fi
    done
else
    log_info "Using ANDROID_HOME from environment: ${BOLD}$ANDROID_HOME${NC}"
fi

# If SDK still not found, offer to bootstrap it locally in the home directory
if [ -z "${ANDROID_HOME:-}" ]; then
    log_warn "Android SDK was not found on your system."
    read -p "Would you like this script to download and bootstrap Android SDK commandline-tools? [y/N]: " -n 1 -r
    echo ""
    if [[ $reply =~ ^[Yy]$ || $REPLY =~ ^[Yy]$ ]]; then
        export ANDROID_HOME="$HOME/Android/Sdk"
        log_info "Bootstrapping Android SDK at: ${BOLD}$ANDROID_HOME${NC}"
        mkdir -p "$ANDROID_HOME/cmdline-tools"
        
        # Determine platform OS for download link
        OS_NAME=$(uname -s | tr '[:upper:]' '[:lower:]')
        if [ "$OS_NAME" = "darwin" ]; then
            SDK_URL="https://dl.google.com/android/repository/commandlinetools-mac-11076708_latest.zip"
        else
            SDK_URL="https://dl.google.com/android/repository/commandlinetools-linux-11076708_latest.zip"
        fi
        
        log_info "Downloading latest official commandline tools..."
        curl -L -o /tmp/cmdline-tools.zip "$SDK_URL"
        log_info "Unpacking commandline-tools..."
        unzip -q /tmp/cmdline-tools.zip -d "$ANDROID_HOME/cmdline-tools"
        # Google's zip unpacks into a 'cmdline-tools' folder. We must format it to 'latest' as per current sdkmanager structure requirements
        mv "$ANDROID_HOME/cmdline-tools/cmdline-tools" "$ANDROID_HOME/cmdline-tools/latest"
        rm /tmp/cmdline-tools.zip
        log_success "Command-line tools successfully installed."
    else
        log_error "Cannot compile the Android project without an Android SDK. Aborting."
        exit 1
    fi
fi

# Add SDK tools to temporary path for this execution loop
export PATH="$ANDROID_HOME/cmdline-tools/latest/bin:$ANDROID_HOME/platform-tools:$PATH"

if ! command -v sdkmanager &>/dev/null; then
    log_error "Could not execute sdkmanager. Ensure command-line tools are placed correctly."
    exit 1
fi

# Accept Licenses
log_info "Accepting Android SDK licenses..."
yes | sdkmanager --licenses > /dev/null

# Install target platforms, compile tools, NDK and CMake via SDK Manager
log_info "Syncing local Android SDK components via sdkmanager..."
sdkmanager "platform-tools" \
           "platforms;android-34" \
           "build-tools;34.0.0" \
           "cmake;3.22.1" \
           "ndk;25.1.8937393" > /dev/null

log_success "SDK Platform-Tools, SDK 34, and native compiler configurations (NDK r25) synced."

# Export native NDK paths for build tasks
export ANDROID_NDK_HOME="$ANDROID_HOME/ndk/25.1.8937393"
log_info "Configured native compiler root path to: ${BOLD}$ANDROID_NDK_HOME${NC}"

# ==============================================================================
#  3. NATIVE HOST VALIDATION TESTS
# ==============================================================================

log_info "Running deterministic C++ host-side verification tests first..."

# Create a clean temporary directory on the host to compile validation_suite
HOST_BUILD_DIR="tests/build_host"
mkdir -p "$HOST_BUILD_DIR"

cd "$HOST_BUILD_DIR"
log_info "Configuring host-native C++ build environment..."
# Note: Host-native validation uses system compiler to verify math guarantees
if cmake -DCMAKE_BUILD_TYPE=Release ../..; then
    log_info "Compiling test binaries..."
    if make mains_validate; then
        log_success "Validation suite compiled successfully."
        log_info "Executing mathematical algorithms assertions..."
        
        # Execute tests and check output
        if ./mains_validate; then
            log_success "Mathematical models, GPR, and EKF logic passed host validation checks!"
        else
            log_error "Host-native validation suite failed. Mathematical models violated constraints. Aborting build."
            exit 1
        fi
    else
        log_error "Compilation of validation suite failed."
        exit 1
    fi
else
    log_error "CMake configuration of validation suite failed."
    exit 1
fi

# Return back to main directory root
cd ../..

# ==============================================================================
#  4. CROSS-COMPILING ANDROID APK VIA GRADLE
# ==============================================================================

log_info "Generating local.properties with validated SDK and NDK paths..."
cat << EOF > local.properties
sdk.dir=${ANDROID_HOME}
ndk.dir=${ANDROID_NDK_HOME}
EOF

log_info "Configuring execution permissions on Gradle Wrapper..."
chmod +x gradlew

log_info "Executing Gradle Clean and cross-compiling Debug APK..."
# AssembleDebug automatically invokes CMake cross-compilation for native static libs via Android Gradle Plugin
if ./gradlew clean assembleDebug; then
    log_success "Android APK cross-compiled successfully!"
else
    log_error "Gradle build failed. Read compiler output logs above for diagnostics."
    exit 1
fi

# ==============================================================================
#  5. DETECT DEVICE AND DEPLOY
# ==============================================================================

log_info "Detecting USB-connected physical Android devices via ADB..."

if ! command -v adb &>/dev/null; then
    log_error "ADB utility not found in system path or ANDROID_HOME. Cannot deploy."
    exit 1
fi

# Check adb device connectivity
adb_devices_output=$(adb devices | tail -n +2 | grep -v '^$')
device_count=$(echo "$adb_devices_output" | grep -c "device" || true)

if [ "$device_count" -eq 0 ]; then
    log_warn "No online, authorized physical USB device was detected."
    # Check if there is an unauthorized device (waiting for user permission prompt)
    unauthorized_count=$(echo "$adb_devices_output" | grep -c "unauthorized" || true)
    if [ "$unauthorized_count" -gt 0 ]; then
        log_error "An attached device was found but is ${BOLD}UNAUTHORIZED${NC}."
        log_error "Please unlock your phone screen and authorize 'Allow USB Debugging' on the prompt."
    else
        log_error "Ensure your device is connected via USB, with Developer Options & USB Debugging enabled."
    fi
    exit 1
fi

# Fetch the first online device ID
target_device=$(echo "$adb_devices_output" | grep "device" | head -n 1 | awk '{print $1}')
log_success "Found active USB target: ${BOLD}$target_device${NC}"

# Target output binary paths
APK_PATH="app/build/outputs/apk/debug/app-debug.apk"
PACKAGE_NAME="org.mains"

log_info "Deploying APK to physical target phone..."
if adb -s "$target_device" install -r "$APK_PATH"; then
    log_success "Application successfully installed over ADB."
else
    log_error "Deployment failed during APK transfer. Check USB link state."
    exit 1
fi

# Force run background foreground service on target
log_info "Launching MAINS Foreground Sensor Service on physical target device..."
adb -s "$target_device" shell am start-foreground-service -n "$PACKAGE_NAME/.MainsSensorService"

log_success "Service initiated."
log_info "Starting real-time logcat inspection stream... Press [Ctrl+C] to close pipeline."
printf "${YELLOW}======================================================================${NC}\n"

# Open JNI pipeline filter logcat stream directly
adb -s "$target_device" logcat -s "MAINS_JNI:V" "MAINS_Service:D"