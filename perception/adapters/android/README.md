# Android adapter

The same C++ core as iOS and Linux, built with the NDK, and a Kotlin wrapper. It needs no ARCore:
it tracks from the camera plus the phone's gravity and gyroscope sensors.

1. In the app module, point `externalNativeBuild.cmake.path` at `src/main/cpp/CMakeLists.txt`
   and add `src/main/java` to the source sets (or copy `PerceptionEngine.kt`).
2. CameraX `ImageAnalysis` with `OUTPUT_IMAGE_FORMAT_YUV_420_888`, analyser on one executor:
   `engine.process(image, intrinsics, imu, sensorOrientationDeg)`.
   Intrinsics come from `LENS_INTRINSIC_CALIBRATION`, or from `px calibrate` on a host.
3. Call `engine.navCommand(System.nanoTime())` at 5–10 Hz and send `v, w, ttlMs` to the robot
   adapter. The ESP32 expires commands by itself.

Status: the JNI bridge compiles against the JDK headers on the dev laptop. The Kotlin and the NDK
build are not yet built in Android Studio. That is phase P2 in `perception/docs/PLAN.md`.
