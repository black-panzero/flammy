/*
 * PerceptX Perception — C API.
 *
 * One engine = one robot's perception host: visual SLAM (ground-plane visual odometry + gyro,
 * keyframes, loop closure, pose graph), the occupancy world model and navigation.
 * Portable C++17 behind a C ABI so the same core runs in an iOS app (Swift imports this header),
 * an Android app (JNI, adapters/android), and on Linux hosts (Python ctypes, Pi / Jetson / laptop).
 *
 * Nothing here depends on ARKit, ARCore, OpenCV or any OS API. Platform VIO is an optional extra
 * pose source (px_engine_ingest_external_pose); without it the engine tracks from camera + IMU alone.
 *
 * Threading: an engine is NOT thread-safe. Call it from one thread / serial queue.
 * Strings returned by px_engine_get_json stay valid until the next call on the same engine.
 * Units: metres, radians, nanoseconds (monotonic clock of the caller's choice, one clock per engine).
 */
#ifndef PX_PERCEPTION_H
#define PX_PERCEPTION_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PX_API_VERSION 1

typedef struct px_engine px_engine;

/* Tracking states (contracts: pose_estimate.tracking_states). */
enum {
    PX_TRACK_INITIALIZING = 0,
    PX_TRACK_TRACKING = 1,
    PX_TRACK_LIMITED = 2,
    PX_TRACK_LOST = 3,
    PX_TRACK_RELOCALIZING = 4
};

/*
 * One camera frame. Luma is required (8-bit, any stride): the Y plane of the NV12 / YUV420 buffer
 * that iOS and Android cameras deliver, so no conversion is needed. Chroma is optional (interleaved
 * CbCr at half resolution, i.e. the NV12 UV plane) and only improves floor segmentation.
 *
 * Camera convention: optical frame, x right, y down, z forward. Intrinsics are for THIS image size
 * (scale them if you downsample).
 *
 * gravity_cam: unit vector of gravity ("down") in the camera optical frame, from the phone's
 * accelerometer / attitude. has_gravity = 0 falls back to the configured mount pitch.
 * gyro_cam: angular rate (rad/s) in the camera optical frame, averaged since the previous frame.
 * camera_height_m: lens height above the floor now (a balancing robot's camera bobs); <= 0 uses config.
 */
typedef struct {
    int64_t timestamp_ns;
    int32_t width, height;
    const uint8_t* luma;
    int32_t luma_stride;
    const uint8_t* chroma_uv; /* optional, NULL if absent */
    int32_t chroma_stride;
    double fx, fy, cx, cy;
    double gravity_cam[3];
    int32_t has_gravity;
    double gyro_cam[3];
    int32_t has_gyro;
    double camera_height_m;
} px_frame;

/* Velocity command for the robot's base_link (x forward, z up). Always obey ttl_ms. */
typedef struct {
    int64_t timestamp_ns;
    double v;      /* m/s, + forward along base_link x */
    double w;      /* rad/s, + turn left */
    int32_t ttl_ms;
    int32_t active; /* 0 = stop / no autonomous motion requested */
    int32_t status; /* PX_NAV_* */
} px_nav_command;

enum {
    PX_NAV_IDLE = 0,
    PX_NAV_DRIVING = 1,
    PX_NAV_REACHED = 2,
    PX_NAV_BLOCKED = 3,
    PX_NAV_NO_PATH = 4,
    PX_NAV_UNSAFE = 5,     /* tracking lost / stale pose / stale perception: controlled stop */
    PX_NAV_EXPLORED = 6    /* exploration finished: no reachable frontier left */
};

/* Grid window export: one byte per cell, 0 unknown, 1 free, 2 occupied, 3 dynamic obstacle. */
typedef struct {
    double origin_x, origin_y; /* map-frame position of cell (0,0)'s corner */
    double resolution;
    int32_t width, height;
    int64_t revision;
} px_grid_info;

/* config_json: see perception/docs/CONFIG.md. NULL or "{}" = defaults. Returns NULL on bad config. */
px_engine* px_engine_create(const char* config_json);
void px_engine_destroy(px_engine* e);
int px_api_version(void);

/* Returns the tracking state after the frame. */
int px_engine_process_frame(px_engine* e, const px_frame* f);

/* Optional: a floor mask from a learned segmentation model for the most recent frame
 * (same size as the frame, 0 = not floor, >0 = floor). Replaces the built-in appearance floor
 * detector for the next process_frame call. */
int px_engine_set_floor_mask(px_engine* e, const uint8_t* mask, int32_t width, int32_t height, int32_t stride);

/* Optional: a metric depth image (metres, 0 / NaN = invalid) aligned to the NEXT frame's camera,
 * from LiDAR, an RGB-D camera, a learned depth model or a simulator. */
int px_engine_set_depth(px_engine* e, const float* depth, int32_t width, int32_t height, int32_t stride_floats,
                        double fx, double fy, double cx, double cy, const char* source_id);

/* Optional external pose (ARKit / ARCore VIO, overhead AprilTag tracker, ...): T_world_camera as a
 * row-major 4x4, camera optical frame, world z or y up (see config external_world_up). */
int px_engine_ingest_external_pose(px_engine* e, int64_t timestamp_ns, const double T_world_cam[16],
                                   int tracking_state, const char* source_id);

/* Goals (contracts: navigation_goal). JSON, e.g.
 *   {"goal_type":"navigate_to_pose","x":1.2,"y":0.4}
 *   {"goal_type":"navigate_to_place","place":"kitchen"}
 *   {"goal_type":"explore_frontier"}
 *   {"goal_type":"stop"}                                     Returns 0 on success, <0 on error. */
int px_engine_set_goal(px_engine* e, const char* goal_json);

/* Name the robot's current position (a place for navigate_to_place). */
int px_engine_add_place(px_engine* e, const char* name);

/* Navigation tick (5-10 Hz). Writes a command that is always safe to forward to the robot adapter. */
int px_engine_nav_command(px_engine* e, int64_t now_ns, px_nav_command* out);

/* JSON views: "pose", "status", "delta" (map tiles changed since the last "delta"), "snapshot"
 * (all tiles), "path", "frontiers", "places", "keyframes", "world". */
const char* px_engine_get_json(px_engine* e, const char* what);

/* Copy a window of the occupancy map. Pass out = NULL to get only the info (size of the known map). */
int px_engine_get_grid(px_engine* e, uint8_t* out, int32_t capacity, px_grid_info* info);

/* Persistence: a world directory (world.json + world.bin). load puts tracking in RELOCALIZING
 * until a frame matches a stored keyframe. */
/* Area-average resize of an 8-bit plane with `channels` interleaved bytes per pixel (1 = luma,
 * 2 = NV12 CbCr). Phones deliver 1440p-1080p frames; the engine is tuned for ~320x240. */
int px_resize_plane(const uint8_t* src, int32_t width, int32_t height, int32_t stride, int32_t channels,
                    uint8_t* dst, int32_t dst_width, int32_t dst_height);

int px_engine_save(px_engine* e, const char* dir);
int px_engine_load(px_engine* e, const char* dir);
int px_engine_reset(px_engine* e);

#ifdef __cplusplus
}
#endif

#endif
