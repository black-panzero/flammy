# Testing with this PC's camera

Test order: PC camera first, then Android, then iPhone. The same core runs on all three.

## 1. Room scan (3D reconstruction)

The laptop camera works for this.

1. Start the app: `./perception/px serve --camera 0`, then open http://localhost:8770 and go to **Room scan**.
2. Set **Camera height** to the camera's height above the floor while you scan (laptop on a
   swivel chair: about 0.7–0.9 m). Leave the field of view empty if you don't know it: a live scan uses
   the camera's `--hfov-deg` (60° by default), an upload assumes 66°. A calibration from
   `px calibrate` is better than both.
3. Press **Start live scan** and turn slowly through one full circle in 20–40 s. The camera must
   move on a circle, not spin about itself: hold the laptop or phone out in front of you, or sit
   on a swivel chair with the laptop on your knees and its screen (and camera) facing the room, away from you.
4. Press **Stop and build 3D**. Processing takes a few minutes on this PC. Then switch between
   **A**, **B** and **C**, show the **Floor plan**, and orbit with the mouse.

You can also record the video on a phone, Android or iPhone, and use **Upload video**. Open
`http://<this-pc>:8770` on the phone itself to upload straight from its gallery.

## 2. Robot SLAM (ground-plane camera odometry)

This mode expects what a robot sees: a camera at a known height looking a little down at the floor.

1. Put a USB camera, or the laptop, at a fixed height (for example 0.30 m on a box) tilted down
   about 25–35°. Run `./perception/px serve --camera 0 --height 0.30 --pitch-deg 30`.
2. In **Robot**, the dashed line on the camera image is where the configured horizon is.
   Tilt the camera until the real horizon (where the floor meets the walls far away) lies on it.
   Green dots are floor features used for odometry.
3. Push the box slowly across the floor. The pose arrow and trail should follow, and free floor
   (light) and obstacles (dark) appear on the map. Coming back to the start closes the loop.

The laptop's built-in camera pointing at you is not this mode: it sees no floor, and the ground
plane maths has nothing to measure. Use the room scan for that view.

Record a run for later with `--record perception/data/sessions/<name>`, and replay it with
`./perception/px serve --replay perception/data/sessions/<name>`.
