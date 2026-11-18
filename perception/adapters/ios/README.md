# iOS adapter

`PerceptionEngine.swift` wraps the C API. Each ARFrame's luma and chroma planes are shrunk to
320×240 with `px_resize_plane`; gravity comes from the frame and the gyro from CoreMotion. ARKit
VIO is optional (`useARKitPose`, config `odometry.source: "auto"`).

To add it to the app (`mobile/ios/project.yml`, phase P3), add these to the Flamy target:

- `sources`: `../../perception/core/src` and `../../perception/adapters/ios/PerceptionEngine.swift`
- `settings.base`: `SWIFT_OBJC_BRIDGING_HEADER: ../../perception/adapters/ios/PXPerception-Bridging-Header.h`,
  `HEADER_SEARCH_PATHS: $(SRCROOT)/../../perception/core/include`, `CLANG_CXX_LANGUAGE_STANDARD: c++17`

Status: written against the C API, not compiled. It needs the ios-ci workflow (macOS minutes are
billed, so build it once it is wired in).
