# Indoor tabletop replay

Run locally in the scratch copy. This is a JSON sidecar generator for short, closed
recordings. It opens no sensor, subscribes to no topic and publishes no messages.
It has no tracker integration. The source recording stays authoritative.

```sh
node replay.cjs --self-test
node replay.cjs --demo
node replay.cjs radar.json
node replay.cjs radar.json camera.json
```

Use an existing Node runtime supporting BigInt and node:fs. The demo uses only the
two members of tabletop.json. The file paths above are example inputs. Output is
JSON on stdout. Keep the report separate from the input files. Missing radar IDs
or timestamps are input errors. An absent camera argument yields no_camera on
every radar observation, including repeated track IDs. An empty list of tracks
yields no observations. Never infer coverage or perfect performance from zero rows.

## Data contract

Use tabletop.json as an example. Each stream has a recording ID, kind
(synthetic or recorded), clock ID and stamp_source. Keep all times in integer
nanoseconds as decimal **strings**. Do not pass large JSON numbers. Use one
continuous, bounded clock segment per replay. Split at restarts or clock jumps.

* radar.json is the radar member. Keep one tracks entry per recorded track
  message, in original order, including duplicates. Preserve the original bag,
  observation index, header stamp_ns, track_id as a string, frame_id and xyz_m
  in metres. Use host receipt when that is the source of the header. Record
  recorder time separately for auditing. It cannot substitute for acquisition.
* camera.json is the camera member. Bind radar_recording to the paired radar
  recording and use an independent camera recording ID. Include every frame's
  unique id, original stamp_ns and boxes. Use an empty array for an inspected
  frame with no detection. Missing or invalid boxes abstain. Annotate by eye
  without consulting radar. Box id is local to its frame. Label is a broad
  category, independent of both track and tag IDs. xyxy is half-open, in
  rectified pixels from the top left. No pixels or videos enter this tool.
* geometry must describe the exact rectified view and mount. Record measured
  provenance, camera/lens identity, resolution, rectification and calibration
  date, and independent verification marks. Use size [width,height], K
  [fx,fy,cx,cy], and a proper row-major 3x3 rotation R and translation t_m
  such that camera_xyz = R * radar_xyz + t_m (right, down, forward).
  The demo uses fictional axes. Never use them as hardware calibration.
  Verify the radar frame independently. Specify a conservative per-axis error_px
  covering calibration residual, radar scatter, box placement and motion over
  the time window. Explain the derivation in error_basis. If unknown, leave
  the geometry unverified. Synthetic geometry cannot confirm recorded rows.
* sync identifies both clocks and the method. Camera time plus signed
  camera_to_radar_ns maps to radar time. State absolute bounds radar_error_ns,
  camera_error_ns and alignment_error_ns including receipt lag, frame timestamp
  uncertainty, drift, jitter and offset residual, without double counting.
  valid_from_ns and valid_to_ns bound the validated interval in radar time.
  Never give an unmeasured term a zero value. An unbounded term means unknown.
  Sharing a laptop does not establish acquisition timing.

## Decisions and limits

Choose the nearest timestamp before inspecting boxes. The proposed 50 ms
ceiling is half a nominal 100 ms scan period, an ambiguity guard for this
bench protocol, not a measured synchronization tolerance. Add all three time
bounds to absolute separation. Abstain if this sum exceeds 50 ms or another
frame could be equally near within the bounds. Reject unpaired streams, stale
or missing frames, unverified calibration, points behind the camera and
uncertainty reaching outside the image. Only confirm if the entire projected
error square lies in a single box and no other eligible projection touches
that box. No nearest-box fallback, temporal propagation or identity reassignment.
This is a per-observation compatibility test. It cannot prove object identity,
recover a missing radar track, measure depth from a box or certify accuracy.

The demo uses eight independent observations, one 6 ms aligned offset and a
5 ms total bound, and hand-placed example boxes. Only the first observation
matches. The others cover overlapping boxes, no detection, outside the view,
a wrong box, two tracks sharing one box and stale data. Standard output holds
a separate annotation keyed by recording, row, track ID and stamp. Unknowns
never carry a class or detection ID. No benchmark rates are implied.

## Next supervised capture

1. After explicit go-ahead, fix the webcam relative to the radar, include the
   marked area, and verify the marks from the radar face. If the same tape
   remains, recheck 3 ft 3½ in, 6 ft 3½ in and 9 ft 3½ in. Use a tagged block or
   a consenting participant in a private indoor area. Keep everything local.
2. Record one short paired run with timestamp metadata for both streams.
   Include a distinct common motion at each end, a pause, a pass through the
   marks, and an exit from view. Keep one crossing or empty interval as a held-out
   negative. Check both streams and frame counts before moving the mount.
3. Derive timing bounds and rectified geometry separately from held-out data.
   Annotate the held-out boxes independently. Replay once without camera,
   once paired, and once with a deliberately wrong offset. Compare missing
   observations, wrong or duplicate matches and justified abstentions using
   independently labeled events. Check position only against separate measured
   references with known time intervals. If calibration or lag is unresolved,
   retain unknowns and the raw records. Do not claim real validation.
