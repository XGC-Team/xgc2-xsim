# Native sensing boundary

An Experiment robot selects `simulationSensors.simpleLidar.scanFrame` independently
of `mode`, presets, and compute selection. Native sensor configuration and XSim
status use `scan_frame`. The default `body_attached` rotates the scan axes with
the body and sensor mount. `world_aligned` uses world axes at the sensor origin.
In both frames a nonzero body-mounted translation follows the body. The ROS
header and all point, origin, and direction coordinates stay in world axes.
 `raycast` observes the nearest
surface; `penetrating` retains scene samples hidden behind other surfaces. A
sensor's `cpu`, `gpu`, or `auto` backend does not select its observation model.
Auto attempts the native GPU implementation and keeps the requested CPU sensor
configuration when that implementation is unavailable. Explicit GPU errors are
reported rather than represented as CPU execution.

A saved `sceneAsset.pointCloud` supplies the Scene adapter's reference cloud
and point-only sensors. A raycast/depth sensor with `publishBeams: true`
uses XSim's compiled obstacle geometry even when a saved cloud is present.
A penetrating sensor publishes one hit per returned surface sample, in point-cloud
order, including returns behind nearer surfaces. With a saved cloud, the scene
adapter retains both penetrating outputs. A penetrating beam does not describe
free space along its length. For a raycast sensor, both CPU and GPU include misses.
The two world-frame outputs share the simulation scan stamp. The points topic
contains the hit endpoints. Beams include every requested ray, with float32
origin `x y z`, unit direction `dx dy dz`, `range`, `hit`, and int32
`vehicle_id` at byte 32 (36 bytes per record). Misses carry the maximum
range and `hit=0`. Static geometry and misses carry `vehicle_id=-1`.
Saved XYZ alone provides no raycast geometry. With a saved cloud attached,
beam requests require a compiled scene with raycastable parts or an explicitly
declared empty geometry source. Core forwards the asset's obstacle input
format in `sceneAsset.obstacleInputFormat`. Earlier frozen sessions without
that field work when the compiled scene contains parts.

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
