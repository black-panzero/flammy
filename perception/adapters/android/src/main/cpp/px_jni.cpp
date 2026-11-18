// JNI bridge: Kotlin PerceptionEngine <-> the portable C core (perception/core).
// Frames arrive as direct ByteBuffers from CameraX (YUV_420_888); nothing is copied in Kotlin.
#include <jni.h>

#include <cstring>
#include <vector>

#include "px/px_perception.h"

namespace {
struct Handle {
    px_engine* e;
    std::vector<uint8_t> y, uv;  // downsampled planes, reused
};
inline Handle* H(jlong h) { return reinterpret_cast<Handle*>(h); }
}  // namespace

extern "C" {

JNIEXPORT jlong JNICALL Java_ai_perceptx_perception_PerceptionEngine_nativeCreate(JNIEnv* env, jclass, jstring cfg) {
    const char* c = cfg ? env->GetStringUTFChars(cfg, nullptr) : nullptr;
    px_engine* e = px_engine_create(c);
    if (c) env->ReleaseStringUTFChars(cfg, c);
    if (!e) return 0;
    return reinterpret_cast<jlong>(new Handle{e, {}, {}});
}

JNIEXPORT void JNICALL Java_ai_perceptx_perception_PerceptionEngine_nativeDestroy(JNIEnv*, jclass, jlong h) {
    if (!h) return;
    px_engine_destroy(H(h)->e);
    delete H(h);
}

// y: Y plane (pixel stride 1). uv: the U plane buffer when the device delivers semi-planar chroma
// (U plane pixelStride == 2, i.e. interleaved CbCr), else null. Intrinsics are for the FULL frame.
JNIEXPORT jint JNICALL Java_ai_perceptx_perception_PerceptionEngine_nativeProcess(
    JNIEnv* env, jclass, jlong h, jlong t_ns, jobject y, jint width, jint height, jint y_stride, jobject uv,
    jint uv_stride, jint out_width, jint out_height, jdouble fx, jdouble fy, jdouble cx, jdouble cy,
    jdoubleArray gravity, jdoubleArray gyro, jdouble camera_height) {
    if (!h || !y) return -1;
    Handle* hd = H(h);
    const uint8_t* ys = static_cast<const uint8_t*>(env->GetDirectBufferAddress(y));
    if (!ys) return -1;
    hd->y.resize((size_t)out_width * out_height);
    px_resize_plane(ys, width, height, y_stride, 1, hd->y.data(), out_width, out_height);
    const uint8_t* uvs = uv ? static_cast<const uint8_t*>(env->GetDirectBufferAddress(uv)) : nullptr;
    if (uvs) {
        hd->uv.resize((size_t)out_width * (out_height / 2));
        // Android's U buffer of a semi-planar frame stops one byte short of the last V: resize
        // with one row less so the read never runs past it.
        px_resize_plane(uvs, width / 2, height / 2 - 1, uv_stride, 2, hd->uv.data(), out_width / 2, out_height / 2);
    }
    double s = (double)out_width / width;
    px_frame f;
    std::memset(&f, 0, sizeof f);
    f.timestamp_ns = t_ns;
    f.width = out_width;
    f.height = out_height;
    f.luma = hd->y.data();
    f.luma_stride = out_width;
    f.chroma_uv = uvs ? hd->uv.data() : nullptr;
    f.chroma_stride = out_width;
    f.fx = fx * s; f.fy = fy * s; f.cx = cx * s; f.cy = cy * s;
    if (gravity && env->GetArrayLength(gravity) == 3) {
        env->GetDoubleArrayRegion(gravity, 0, 3, f.gravity_cam);
        f.has_gravity = 1;
    }
    if (gyro && env->GetArrayLength(gyro) == 3) {
        env->GetDoubleArrayRegion(gyro, 0, 3, f.gyro_cam);
        f.has_gyro = 1;
    }
    f.camera_height_m = camera_height;
    return px_engine_process_frame(hd->e, &f);
}

JNIEXPORT jstring JNICALL Java_ai_perceptx_perception_PerceptionEngine_nativeJson(JNIEnv* env, jclass, jlong h, jstring what) {
    if (!h) return env->NewStringUTF("{}");
    const char* w = env->GetStringUTFChars(what, nullptr);
    jstring out = env->NewStringUTF(px_engine_get_json(H(h)->e, w));
    env->ReleaseStringUTFChars(what, w);
    return out;
}

JNIEXPORT jint JNICALL Java_ai_perceptx_perception_PerceptionEngine_nativeSetGoal(JNIEnv* env, jclass, jlong h, jstring goal) {
    if (!h) return -1;
    const char* g = env->GetStringUTFChars(goal, nullptr);
    int rc = px_engine_set_goal(H(h)->e, g);
    env->ReleaseStringUTFChars(goal, g);
    return rc;
}

JNIEXPORT jint JNICALL Java_ai_perceptx_perception_PerceptionEngine_nativeAddPlace(JNIEnv* env, jclass, jlong h, jstring name) {
    if (!h) return -1;
    const char* n = env->GetStringUTFChars(name, nullptr);
    int rc = px_engine_add_place(H(h)->e, n);
    env->ReleaseStringUTFChars(name, n);
    return rc;
}

// out: [v, w, ttl_ms, active, status]
JNIEXPORT void JNICALL Java_ai_perceptx_perception_PerceptionEngine_nativeNavCommand(JNIEnv* env, jclass, jlong h, jlong now,
                                                                                    jdoubleArray out) {
    if (!h || !out) return;
    px_nav_command c;
    px_engine_nav_command(H(h)->e, now, &c);
    double v[5] = {c.v, c.w, (double)c.ttl_ms, (double)c.active, (double)c.status};
    env->SetDoubleArrayRegion(out, 0, 5, v);
}

JNIEXPORT jint JNICALL Java_ai_perceptx_perception_PerceptionEngine_nativeSave(JNIEnv* env, jclass, jlong h, jstring dir) {
    if (!h) return -1;
    const char* d = env->GetStringUTFChars(dir, nullptr);
    int rc = px_engine_save(H(h)->e, d);
    env->ReleaseStringUTFChars(dir, d);
    return rc;
}

JNIEXPORT jint JNICALL Java_ai_perceptx_perception_PerceptionEngine_nativeLoad(JNIEnv* env, jclass, jlong h, jstring dir) {
    if (!h) return -1;
    const char* d = env->GetStringUTFChars(dir, nullptr);
    int rc = px_engine_load(H(h)->e, d);
    env->ReleaseStringUTFChars(dir, d);
    return rc;
}

}  // extern "C"
