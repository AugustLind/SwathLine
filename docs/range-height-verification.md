# PX4 downward range height aiding (#47)

## Integration and ownership

Supported setup: the repository Docker SITL image (PX4 v1.17.0,
revision `d6f12ad1c4f70ad3230afd7d86e971421e02fef4`), Gazebo Harmonic
8.11.0, `x500_depth_range`, default world, DRI rendering.

The Gazebo lidar publishes a one-beam `gz.msgs.LaserScan` on
`/world/default/model/x500_depth_range_0/link/lidar_sensor_link/sensor/lidar/scan`.
Do not give the sensor an explicit `<topic>lidar</topic>`: that publishes
on `/lidar` instead. Before this fix PX4 subscribed to the scoped topic
but `listener distance_sensor` reported `never published`.

PX4's existing `src/modules/simulation/gz_bridge/GZBridge.cpp`
(`subscribeDistanceSensor`, `laserScantoLidarSensorCallback`) subscribes
directly to that scoped topic. It publishes uORB `distance_sensor` with
orientation 25 (downward), range limits, and measured distance. EKF2 consumes
the downward distance sensor through its existing range aid source.
The independent ROS bridge exposes the same scan as `/range/down`;
ROS is not part of the estimator input path.

`config/sim/sim.env` explicitly selects the existing PX4 defaults:
`EKF2_RNG_CTRL=1` (conditional range height aiding) and
`EKF2_HGT_REF=1` (GNSS preferred height reference).
Barometer and GNSS height fusion remain enabled. Conditional aiding is for
low, slow flight: this PX4 has `EKF2_RNG_A_HMAX=5 m` and
`EKF2_RNG_A_VMAX=1 m/s`, with stricter start hysteresis (70%).
A valid sensor sample alone does not establish height fusion; range may
only aid terrain at higher speeds/heights. Conditional aiding can temporarily
select range as the active height reference. It does not make the mission's
height a raw range measurement.

The mission still subscribes to `/fmu/out/vehicle_local_position_v1`
and assigns `msg->z` to its altitude in
`src/ros/swathline_mission/src/fsm.cpp`. There is no ROS-side estimator,
height blending, or range-to-altitude substitution.

## Reproduce the focused check

Stop other simulator/mission processes first. No ROS mission launch or build
is needed for this estimator check.

```bash
./swathline up
SIM_NOISE_SEED=47 ./swathline sim
```

In another host terminal, define these helpers (all commands execute in SITL):

```bash
px4() {
  docker exec --user developer swathline_sim \
    /opt/PX4-Autopilot/build/px4_sitl_default/bin/px4-"$@"
}
snapshot() {
  for t in distance_sensor estimator_aid_src_rng_hgt \
           estimator_aid_src_baro_hgt estimator_aid_src_gnss_hgt \
           estimator_status_flags vehicle_local_position; do
    px4 listener "$t" -n 1
  done
}
rate() {
  docker exec --user developer swathline_sim gz service \
    -s /world/default/model/x500_depth_range_0/link/lidar_sensor_link/sensor/lidar/scan/set_rate \
    --reqtype gz.msgs.Double --reptype gz.msgs.Empty \
    --timeout 2000 --req "data: $1"
}
px4 param show EKF2_RNG_CTRL
px4 param show EKF2_HGT_REF
px4 listener distance_sensor -n 1
# Wait for "Ready for takeoff!" in the simulator terminal.
px4 param set NAV_DLL_ACT 0
px4 commander takeoff
# Wait for a steady ~2.5 m hover and cs_in_air=True, cs_rng_hgt=True.
snapshot > /tmp/range-valid.txt
rate 0.2
sleep 4
snapshot > /tmp/range-gap.txt
rate 50
# Allow at least one 5-second sensor interval plus EKF health checks.
sleep 10
snapshot > /tmp/range-returned.txt
# Normal descent gives the recovered sensor a changing range.
px4 commander land
sleep 1
snapshot > /tmp/range-recovered.txt
```

`NAV_DLL_ACT=0` is only for this unattended SITL takeoff, without QGC.
Restore its previous value (normally 2) with `px4 param set NAV_DLL_ACT 2`
after landing/disarming. Stop SITL with Ctrl-C.

This is a temporary sensor-rate check, not the reusable outage simulator
tracked in #49. Rate 0.2 Hz makes a roughly five-second gap while IMU,
barometer, GNSS, Gazebo physics, and PX4 keep running. Always restore 50 Hz,
even if an intermediate command fails. Do not use zero (it means unthrottled)
or an extremely small rate: Gazebo may retain the next scheduled sample
deadline even after restoring 50 Hz.

Wall-clock sleeps depend on simulation speed. Inspect PX4 timestamps and
sample age: capture the gap after `cs_rng_hgt=False`, while
`distance_sensor.timestamp` is stale, before the next five-second sample.
Repeat with a longer bounded interval if the host is too slow to capture it.
After rate restoration allow the next scheduled sample and EKF health
hysteresis; repeated snapshots should show fresh range timestamps.

### Recovery health check

In this PX4 revision, an outage can also trigger the native stuck sensor
check. After more than ten seconds without a valid accepted sample (including
health-check settling after transport returns), near-constant hover readings
are withheld until range varies by more than 0.1 m. The checks live in
`EKF/aid_sources/range_finder/sensor_range_finder.cpp`
(`updateValidity`, `updateDtDataLpf`, `updateStuckCheck`).
This is consistent with fresh received measurements with no fusion in the
returned snapshot; the internal stuck-check state was not directly logged.
The descent above supplies that variation; fusion resumes in air,
without restarting PX4, changing estimator parameters, or disabling checks.
Automatic recovery during a perfectly stationary hover is **not established**
by this check. Do not interpret fresh transport data as usable EKF data.

## Evidence and fields

The checked-in [uORB telemetry](measurements/range-height/telemetry.txt)
was captured on 2026-12-09 using the helpers above, seed 47. It records a
second takeoff in the same session after an exploratory longer interruption.
Each section contains the full six-topic snapshot, including the intermediate
returned-but-not-yet-fused readings. Timestamps below are PX4 microseconds.

| Acceptance condition | Evidence |
| --- | --- |
| Valid downward range is fused into height | Valid hover: downward orientation 25, range 2.506 m; `cs_in_air=True`, `cs_rng_hgt=True`; range aid `fused=True`, `innovation_rejected=False`, `time_last_fuse=139600000`, fresh message timestamp 139752000. |
| Height continues with existing sources during range loss | Gap: last range timestamp 140468000 is 4.9 s old; `cs_rng_hgt=False`. Barometer and GNSS aid messages are fresh, both `fused=True`, with last-fuse times 145196000 and 145260000. `cs_baro_hgt=True`, `cs_gps_hgt=True`; local position advances to timestamp 145468000, `z=-2.79704`, `z_valid=True`, `v_z_valid=True`, `dead_reckoning=False`. |
| Range aiding resumes after usable data returns | During descent, still `cs_in_air=True`: range timestamp 168348000 is fresh; `cs_rng_hgt=True`, aid `fused=True`, `innovation_rejected=False`, `time_last_fuse=168220000`. Local position timestamp 168440000, `z=-2.34576`, `z_valid=True`. No PX4 restart between these sections. |
| Reproduction and observable fields documented | Commands above capture reception, actual height fusion, continuing other fusion, and recovery separately. |

Use `estimator_aid_src_rng_hgt.time_last_fuse` advancing with fresh
`timestamp`/`timestamp_sample`, together with `fused=True` and
`estimator_status_flags.cs_rng_hgt=True`, to establish height fusion.
`cs_rng_terrain=True` alone establishes only terrain aiding.
During a gap the last published range aid message can still have
`fused=True`: its stale timestamp and frozen `time_last_fuse` mean it is
not evidence of ongoing fusion. The fresh status flags establish that range
height aiding stopped. Fresh barometer/GNSS aid timestamps and last-fuse
times establish actual continued fusion, beyond mere source enable flags.
Fresh `vehicle_local_position.z` and validity flags establish continuing
PX4 height output, independently of `dist_bottom_valid`, which can go false.

The same topic/field names can be inspected in PX4 ULog (instance 0 in this
run); `px4 logger status` identifies the active log while armed. The acceptance
proof here is the saved estimator telemetry, not an inferred result from
ROS `/range/down`. This verifies the unavailable-data case; a separate
NaN/out-of-range injection was not run.
