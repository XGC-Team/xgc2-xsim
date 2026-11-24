# Native sensing boundary

An Experiment slot selects `simulationSensors.simpleLidar.scanFrame` independently
of `mode`. Native config and status use `scan_frame`. The default `body_attached`
rotates the scan axes with the vehicle and sensor mount. `world_aligned` fixes
those axes at the moving sensor origin. A translated mount follows the vehicle
in both cases. The `heading_cone_crop` and `heading_halfspace_crop` presets
require `body_attached`.

Both frames support CPU and GPU points for `raycast` and `penetrating`.
Publishing beams requires CPU. Auto selects CPU whenever beams are requested;
explicit GPU with `publishBeams: true` is rejected during authoring and preparation.
The default CPU minimum range is zero. A native XSim GPU point scan defaults to
0.1 m. Saved XYZ sensors keep a zero minimum unless configured otherwise.
The GPU raster uses a different angular grid and near/far clipping, so its internal
ranges are used only for rendering and body composition.

| ROS topic beneath the robot namespace | Measurement |
|---|---|
| `simple_lidar/points` | Returned XYZ points in world coordinates |
| `simple_lidar/beams` | Ordered CPU raycast/depth grid, including clear misses and rejected returns |
| `simple_lidar/penetrating_beams` | One hit per returned surface sample in cloud order, including occluded surfaces |

A clear grid miss has `hit=0` and maximum range. A sub-minimum hit or rejected
noisy measurement has `hit=0, range=0` and contributes no free space.
Penetrating records describe endpoints only. Each record packs float32 world
origin, direction, range and hit, followed by int32 vehicle ID (36 bytes).
Directions computed in float64 can have errors around 1.7e-16. Float32 wire
encoding can produce errors around 2.4e-8. These are representative magnitudes.
The point and beam clouds from one scan share a timestamp.

A saved XYZ asset supplies point-only observations and penetrating records through
the Scene adapter. Complete grid beams use XSim's compiled obstacle geometry.
With a saved cloud, grid beams require raycastable parts or an explicitly empty
geometry source. Core forwards its format in `sceneAsset.obstacleInputFormat`.

The CPU engine is the shared Math scene library. `libxgc2-sensing-gpu` owns the
MARSIM renderer and GPU point filtering, and `libxgc2-sensing-dev` owns the C ABI
and loader headers. Neither package requires an XSim process. The scene adapter
and common scene library consume this ABI instead of embedding another renderer.
The GPU module serves ABI 1 point clients and ABI 2 clients requesting native raster ranges.

One GPU owner thread creates, scans and destroys its contexts. Geometry is
uploaded once per sampling policy, shared across robots; the owner reuses the
spatial index, candidate storage, projection buffers and readback storage.
Opaque projection keeps source order for depth ties. Penetrating point sets
skip distance and source-index sorting. Offscreen scans do not swap an X11
window. Context/framebuffer switches do not change the original projection math.
CPU workers remain bounded, and unchanged noiseless observations reuse payloads
with the current publication timestamp.

The ABI returns world-frame native float32 XYZ/intensity records. The scene
adapter converts them into its existing XYZ wire contract. It does not relabel
simulated imagery as physical replay. GPU static-scene sensing is distinct from
CPU depth and noise; Auto retains CPU execution
for capabilities not implemented by the GPU consumer.

Acceptance compares occlusion semantics, not identical point sets between
simulators. Gazebo's native CPU/GPU ray plugins and XSim's geometry have different
sampling precision. MARSIM's own reference comparison does require matching
projection results. Hardware probes are `sensing_modes_test`,
`xsim_sensing_backend_test`, and the scene adapter's `gpu_integration_test`.
They are separate from hardware-independent CTest gates.
