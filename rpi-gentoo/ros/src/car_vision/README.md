# car_vision

| node | in | out |
|---|---|---|
| `semaphore_node` | `/camera/<leading end>/image_raw`, `/drive/active_end` | `/vision/semaphore` (`red`/`yellow`/`green`/`none`), `/vision/detections` (`semaphore_<colour>`), `/vision/semaphore/debug/compressed` |
| `detector_node` | `/camera/<leading end>/image_raw` (optionally the other end every Nth), `/drive/active_end` | `/vision/detections` (`box`, `sign_<name>`) |

```sh
ros2 launch car_vision vision.launch.py
ros2 launch car_vision vision.launch.py detector_model:=/path/detector.onnx detector:=true semaphore:=true
ros2 run car_vision semaphore_render --out /tmp/sem     # synthetic semaphore frames for the folder camera backend
```

Parameters: `config/vision.yaml`.

- `semaphore.py`: the detector (no training data). It finds lit, saturated
  blobs and accepts one only if the dark housing of the FPGA scene is around it
  where the top / middle / bottom lamp hypothesis predicts; position and hue
  together give the colour. `semaphore_scene.py` reproduces `scene.v` and
  simulates a camera looking at the monitor; `test/test_semaphore.py` and
  `vision/tools/eval_semaphore.py` measure the detector on it.
- `onnx_detector.py`: ONNX Runtime inference for the sign/box model. The model
  file carries its class names and input size; they become `class_id` as they
  are. `models/detector.onnx` is what the node loads by default. Training,
  export and shipping a model: `../../../vision/README.md`.
- Both nodes look only at the camera of the leading end (`/drive/active_end`,
  `default_end` until the first message).

## Semaphore: assumptions and limits

- The semaphore is the picture of `fpga/src/semaphore/scene.v` on a monitor
  (any size, 4:3 or stretched to 16:9), roughly upright in the image (roll
  within about +-8 degrees), seen from up to about 40 degrees to the side.
  Exactly one lamp is lit; red is the top lamp, yellow the middle, green the
  bottom one.
- The lit lamp must be at least about 6 px across in the 640 px wide frame
  (the monitor picture then is about 45 px wide); below that the answer is
  `none`. With the 66 degree lens that is roughly a 50 cm wide monitor at 6 m.
- A lit blob counts only with the dark housing around it: both housing sides
  next to the lamp and the top or the bottom end. Very close (housing ends out
  of the frame) the sides and the hue decide. If position and hue clearly
  disagree the answer is `none`.
- The answer is `none` rather than a guess when the lamp is hidden, washed out
  completely (a white blob without a coloured rim) or the housing cannot be
  told from the background. `/vision/semaphore` is a majority vote over the
  last 3 frames (`filter_window`, `filter_min_votes`).
- Not tested on the real monitor and camera yet: only on the simulation in
  `semaphore_scene.py` (perspective, stretch, bezel, black level, moire,
  refresh bands, bloom, clipping, white balance, crosstalk, blur, noise,
  occluders, coloured distractors).
