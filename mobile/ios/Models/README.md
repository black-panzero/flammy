# Phone models

The iPhone's vision model is **Mirage** from Cactus Compute: one small model for scene description, object
detection, OCR, segmentation and embeddings. It runs on the phone through the Cactus runtime (a static C
library), not Core ML.

| What | Path | Size | Source (pinned) |
|---|---|---|---|
| Mirage weights, phone format | `mirage/mirage.cact` | 21.6 MB | `huggingface.co/Cactus-Compute/mirage` @ `3d03cee` |
| Mirage config and model card | `mirage/config.json`, `mirage/MODEL_CARD.md` | | same |
| Cactus runtime 4.0.0, iPhone | `cactus/ios-arm64/libcactus.a`, `cactus.h` | 2.0 MB | `huggingface.co/Cactus-Compute/cactus` @ `1a028f5` |
| Cactus runtime 4.0.0, Simulator (Apple Silicon) | `cactus/ios-sim-arm64/libcactus.a`, `cactus.h` | 2.0 MB | same |

Both are Apache-2.0 (`cactus/LICENSE`). The `.cact` and `.a` files are not in git; `./fetch_models.sh` downloads
them and checks their SHA-256. The 216 MB `mirage.safetensors` (for training and conversion) is not fetched.

## Not done yet

Nothing in the app uses these files yet. To wire Mirage in:

1. `project.yml`: add `mirage/mirage.cact` as a bundle resource, link `libcactus.a` for the built SDK (device or
   simulator), add `cactus/ios-arm64` to the header search paths with a bridging header that includes `cactus.h`.
2. Load once: read `mirage.cact` into memory and call `cactus_load(bytes, count)`; check `cactus_last_error()`.
3. Per camera frame: `cactus_describe(rgb, width, height, options, language, keywords, out, capacity)` with a
   packed RGB buffer, off the main thread. The output is text; map it into `Perception/PerceptionTypes.swift`.

The meaning of `options` and the output format are not in the header. Read the Cactus docs or source
(`github.com/cactus-compute/cactus`) before step 3, and measure the per-frame time on the iPhone 13: no timing
for this model on an A15 is known yet.
