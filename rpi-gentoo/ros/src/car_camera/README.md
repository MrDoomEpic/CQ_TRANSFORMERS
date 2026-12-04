# car_camera

Publishes the two Camera Module 3 sensors of the car (ROS 2 Jazzy, picamera2).

| topic | type | notes |
|---|---|---|
| `/camera/{front,back}/image_raw` | `sensor_msgs/Image` `bgr8` | frame_id `camera_{front,back}_optical` |
| `/camera/{front,back}/image_raw/compressed` | `sensor_msgs/CompressedImage` jpeg | encoded only while subscribed, at most `jpeg_fps` |
| `/camera/{front,back}/camera_info` | `sensor_msgs/CameraInfo` | only with `<end>_camera_info_file` |
| `/drive/active_end` (in) | `std_msgs/String` | the other camera drops to `idle_fps` |

```sh
ros2 launch car_camera camera.launch.py                        # car
ros2 launch car_camera camera.launch.py backend:=synthetic     # laptop: test pattern
ros2 launch car_camera camera.launch.py backend:=folder front_source:=/path/to/images
ros2 launch car_camera camera.launch.py backend:=video front_source:=/path/to/file.mp4
ros2 run car_camera camera_check                               # car: list libcamera ids
ros2 run car_camera camera_check --camera i2c@88000 --save /tmp/f.jpg
```

All parameters with comments: `config/camera.yaml`.

- **Which camera is front**: `front_camera` / `back_camera` take an index or any
  part of the libcamera id (`i2c@88000` is the CAM/DISP 0 connector on a Pi 5,
  `i2c@80000` CAM/DISP 1, per the device tree's i2c_csi_dsi0/1). On this car
  the front camera is on CAM/DISP 1 (`i2c@80000`) and the back camera on
  CAM/DISP 0 (`i2c@88000`), verified with frames from both; swap the two
  values if the cameras are ever re-plugged. `<end>_rotate_180` for a
  camera mounted upside down.
- **CPU**: the ISP scales to `width` x `height` and converts to BGR in hardware;
  per published frame the node copies it once and serialises it. The sensor runs
  at `fps`; the camera of the non-leading end is published at `idle_fps` and its
  dropped frames are never copied. JPEG is encoded with simplejpeg
  (libjpeg-turbo) only when the compressed topic has a subscriber.
- **Colour stability** (matters for the semaphore): start with `awb_mode: auto`.
  At the venue, read the `ColourGains` the node logs every
  `log_metadata_period` seconds once they have settled and write them to
  `colour_gains` to freeze the white balance. `ev` < 0 protects the lit lamp
  from clipping. For full manual exposure set `ae_enable: false`,
  `exposure_time_us`, `analogue_gain`. `flicker_period_us: 10000` removes
  banding from 50 Hz lighting.
- **Focus**: `af_mode: manual` with `lens_position` in dioptres (1/m) keeps the
  lens still while driving; `continuous` is available.
- **Backends**: `picamera2_backend.py` is the only module that imports
  picamera2/libcamera. `backends.py` (folder, video file or webcam, synthetic
  pattern) has neither ROS nor hardware imports.
