# Research: libcamera C++ dual IMX296 raw capture, external trigger, Pi 5 (2026-12-07)

Collected by a research agent from the Raspberry Pi libcamera fork (`main`), rpicam-apps, simple-cam and the official docs. Nothing run on hardware. *Unconfirmed* = not verified in source/docs.

## Reference code
- **simple-cam**: https://gitlab.freedesktop.org/camera/simple-cam/-/blob/master/simple-cam.cpp — order: `CameraManager::start()` → `get(id)` → `acquire()` → `generateConfiguration({role})` → `validate()` → `configure()` → `FrameBufferAllocator::allocate(stream)` → `createRequest()` + `addBuffer()` → `requestCompleted.connect()` → `start()` → `queueRequest()`. Shutdown: `stop()`, `allocator->free()`, `release()`, `cm->stop()`. The callback only posts work; the worker does `request->reuse(Request::ReuseBuffers); camera->queueRequest(request);`.
- **cam app** (two cameras, one process, one CameraManager): https://github.com/raspberrypi/libcamera/blob/main/src/apps/cam/main.cpp, `camera_session.cpp`. Buffer mapping pattern: `src/apps/common/image.cpp` — mmap each distinct dmabuf fd once over `max(offset+length)`; plane address = base + `plane.offset`. (`MappedFrameBuffer` is internal, not public API.)
- **rpicam-apps**: https://github.com/raspberrypi/rpicam-apps/blob/main/core/rpicam_app.cpp — forces the sensor mode with `config->sensorConfig = SensorConfiguration(); ->outputSize = size; ->bitDepth = 10;`. `RequestCancelled` while running = hardware timeout. `DMA_BUF_IOCTL_SYNC` START|READ on completion, END|READ before requeue. Reads `controls::SensorTimestamp`.

## Two cameras in one process
- One `CameraManager`; one acquire/configure/allocator per camera.
- Both `requestCompleted` signals run on libcamera's internal thread: only push to a locked queue there. Never call `stop()` from the callback; requeue from our own thread.
- Pi 5: two rp1-cfe front ends, one shared PiSP back end; per camera max 1 raw + 2 ISP outputs.
- "rpicam apps need separate processes" is an rpicam-apps limit, not libcamera's.

## Raw format on Pi 5 (verified in `pisp.cpp` `platformValidate`)
- Default Raw role = `R10_CSI2P`, which PiSP rewrites to **compressed** `PISP1` (MONO_PISP_COMP1). **Do not use it.**
- **Set `cfg.pixelFormat = formats::R16`** (uncompressed). Validate returns `Adjusted`; check the final format is R16.
- No CSI-2 unpacking ever needed on Pi 5.
- R16 = 2 bytes/pixel, zero padding at the **least significant end** → `value10 = px >> 6`.
- Always use `cfg.stride`, not `width*2`.
- Set `sensorConfig{bitDepth=10, outputSize=1456x1088}`; a mismatch makes the config `Invalid`.

## Controls, trigger, timeout
- Prefer `ExposureTimeMode=Manual`, `AnalogueGainMode=Manual`, `AnalogueGain=g` (or `AeEnable=false`), passed in the `ControlList` to `camera->start(&ctrls)` so they apply from the first frame (these controls are delayed mid-stream).
- `SensorTimestamp`: int64 ns, CLOCK_BOOTTIME, front-end frame start.
- **Trigger mode (official):** `echo 1 > /sys/module/imx296/parameters/trigger_mode` before streaming. Exposure = low pulse + 14.26 µs; `ExposureTime` ignored. Official docs: https://www.raspberrypi.com/documentation/accessories/global-shutter-camera.html
- **Timeout:** copy `/usr/share/libcamera/pipeline/rpi/pisp/example.yaml`, set `"camera_timeout_value_ms": 60000`, `setenv("LIBCAMERA_RPI_CONFIG_FILE", ...)` before `CameraManager::start()`. On timeout the camera enters Error, requests come back `RequestCancelled`, and it needs `stop()`/`start()`.
- **Known bug:** nonzero `camera_timeout_value_ms` crashed the pipeline handler; fix posted May 2026 (https://patchwork.libcamera.org/api/patches/26809/comments/). Check the Trixie package version on the Pi (*unconfirmed*).
- A trigger with no buffer queued drops that frame silently → use 6–8 buffers, requeue fast. Check `buffer->metadata().status == FrameSuccess` and `sequence` gaps.

## Pairing practice
- Picamera2 issue #1116 (https://github.com/raspberrypi/picamera2/issues/1116): two externally triggered GS cameras on Pi 5; pair by `SensorTimestamp`, release the older request until |Δ| < half a frame period; measured skew about 16–22 µs. Fixed gain on both.
- Camera id strings contain `i2c@88000` / `i2c@80000` to tell CSI ports apart (map to cam0/cam1 during bring-up).

## Skeleton
```
setenv("LIBCAMERA_RPI_CONFIG_FILE", ...); CameraManager cm; cm.start();
CameraRig (per camera):
  open():  acquire; generateConfiguration({Raw}); sensorConfig{10, 1456x1088};
           pixelFormat=R16; size=1456x1088; bufferCount=8; validate != Invalid; check R16; configure;
           allocate; mmap (image.cpp pattern); createRequest+addBuffer each; connect requestCompleted
  start(): ControlList{ExposureTimeMode/AnalogueGainMode=Manual, AnalogueGain}; start(&c); queue all
  onComplete [libcamera thread]: Cancelled -> timeout flag; else push {req, ts, seq}; notify
  requeue(req): reuse(ReuseBuffers); queueRequest
StereoPairer (own thread): heads |ts0-ts1| < tol -> pair; else drop+requeue older
shutdown: stop; disconnect; free; release; cm.stop()
```
