/* Offline indoor bench annotation only. No sensor, ROS or network API. */
"use strict";

const WINDOW_NS = 50000000n;
const nonempty = x => typeof x === "string" && x.trim() !== "";
const finite = Number.isFinite;
const vector = (x, n) => Array.isArray(x) && x.length === n && x.every(finite);
const timestamp = s => typeof s === "string" && /^(0|[1-9]\d*)$/.test(s);
const signed = s => typeof s === "string" && /^(0|-?[1-9]\d*)$/.test(s);
const abs = n => n < 0n ? -n : n;
const dot = (a, b) => a[0]*b[0] + a[1]*b[1] + a[2]*b[2];

function validGeometry(g) {
  if (!g || !nonempty(g.provenance) || !nonempty(g.frame_id) ||
      g.model !== "rectified_pinhole" || !vector(g.size,2) ||
      !g.size.every(n => Number.isSafeInteger(n) && n > 0) ||
      !vector(g.K,4) || g.K[0] <= 0 || g.K[1] <= 0 ||
      !vector(g.t_m,3) || !finite(g.error_px) || g.error_px < 0 ||
      !nonempty(g.error_basis) || !Array.isArray(g.R) ||
      g.R.length !== 3 || !g.R.every(r => vector(r,3))) return false;
  const [a,b,c] = g.R;
  const cross = [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
  return g.R.every(r => Math.abs(dot(r,r)-1) < 1e-6) &&
         Math.abs(dot(a,b)) < 1e-6 && cross.every((v,i) => Math.abs(v-c[i]) < 1e-6);
}

function validBoxes(boxes, [width,height]) {
  if (!Array.isArray(boxes)) return false;
  const seen = new Set();
  return boxes.every(b => {
    if (!b || !nonempty(b.id) || seen.has(b.id) || !nonempty(b.label) ||
        !vector(b.xyxy,4)) return false;
    seen.add(b.id);
    const [x,y,X,Y] = b.xyxy;
    return 0 <= x && x < X && X <= width && 0 <= y && y < Y && Y <= height;
  });
}

// Select by time alone. A frame with no annotations is never skipped for a better box.
function align(clock, radar, camera) {
  if (!clock || !nonempty(clock.method) || !nonempty(radar.stamp_source) || !nonempty(camera.stamp_source) || !nonempty(radar.clock) || !nonempty(camera.clock) ||
      clock.radar_clock !== radar.clock || clock.camera_clock !== camera.clock ||
      !signed(clock.camera_to_radar_ns) ||
      ![clock.radar_error_ns, clock.camera_error_ns, clock.alignment_error_ns,
        clock.valid_from_ns, clock.valid_to_ns].every(timestamp) ||
      BigInt(clock.valid_from_ns) > BigInt(clock.valid_to_ns)) return null;
  const uncertainty = BigInt(clock.radar_error_ns) + BigInt(clock.camera_error_ns) +
                      BigInt(clock.alignment_error_ns);
  if (camera.frames.some(f => !timestamp(f?.stamp_ns) || !nonempty(f.id)) ||
      new Set(camera.frames.map(f => f.id)).size !== camera.frames.length) return null;
  const frames = camera.frames.map(f => ({...f, at:BigInt(f.stamp_ns) + BigInt(clock.camera_to_radar_ns)}))
    .sort((a,b) => a.at < b.at ? -1 : a.at > b.at ? 1 : 0);
  return {frames, uncertainty, from:BigInt(clock.valid_from_ns), to:BigInt(clock.valid_to_ns)};
}

function nearest(frames, time) {
  let lo = 0, hi = frames.length;
  while (lo < hi) {
    const mid = Math.floor((lo+hi)/2);
    if (frames[mid].at < time) lo = mid+1;
    else hi = mid;
  }
  // Two on each side include the runner-up and any tied nearest timestamp.
  return frames.slice(Math.max(0,lo-2),lo+2)
    .sort((a,b) => Number(abs(a.at-time) - abs(b.at-time)));
}

function replay(radar, camera=null) {
  if (!radar || !nonempty(radar.recording) || !Array.isArray(radar.tracks) ||
      !["synthetic","recorded"].includes(radar.kind)) throw Error("Invalid radar manifest");
  const rows = radar.tracks.map((r,i) => {
    if (!r || !nonempty(r.track_id) || !timestamp(r.stamp_ns))
      throw Error("Invalid track reference at row " + i);
    return {row:i, track_id:r.track_id, stamp_ns:r.stamp_ns, camera:"unknown",
            reason:"no_camera", detection_id:null, label:null};
  });
  const report = {recording:radar.recording, kind:radar.kind,
    camera_recording:camera?.recording ?? null, max_separation_ns:String(WINDOW_NS),
    radar_stamp_source:radar.stamp_source ?? null, camera_stamp_source:camera?.stamp_source ?? null,
    calibration_basis:camera?.geometry?.provenance ?? null, clock_basis:camera?.sync?.method ?? null,
    annotations:rows};
  function abstain(reason) { for (const row of rows) row.reason=reason; return report; }
  if (!camera) return report;
  if (!nonempty(camera.recording) || camera.radar_recording !== radar.recording ||
      radar.kind !== camera.kind) return abstain("unpaired_recording");
  if (!Array.isArray(camera.frames) || !camera.frames.length) return abstain("no_frame");
  const g = camera.geometry;
  if (!validGeometry(g) || g.kind !== (radar.kind === "synthetic" ? "synthetic" : "measured"))
    return abstain("unverified_geometry");
  const sync = align(camera.sync, radar, camera);
  if (!sync) return abstain("unverified_clock");
  const {frames,uncertainty,from,to} = sync;
  const [fx,fy,cx,cy] = g.K, [width,height] = g.size, e = g.error_px;
  const claims = new Map(), singles = [];
  for (const row of rows) {
    const r = radar.tracks[row.row], time = BigInt(r.stamp_ns);
    if (r.frame_id !== g.frame_id) { row.reason="frame_mismatch"; continue; }
    if (!vector(r.xyz_m,3)) { row.reason="invalid_position"; continue; }
    if (time < from || time > to) { row.reason="outside_sync_interval"; continue; }
    const [f,second] = nearest(frames,time), dt = abs(f.at-time);
    row.delta_ns = String(f.at-time);
    row.worst_separation_ns = String(dt+uncertainty);
    if (dt > WINDOW_NS) { row.reason="stale"; continue; }
    if (dt+uncertainty > WINDOW_NS) { row.reason="timing_uncertain"; continue; }
    // Include all plausible near ties, even duplicate timestamps and non-monotone IDs.
    if (second && abs(second.at-time) <= dt+2n*uncertainty) { row.reason="ambiguous_time"; continue; }
    if (f.at < from || f.at > to) { row.reason="outside_sync_interval"; continue; }
    row.frame_id = f.id;
    const [X,Y,Z] = g.R.map((axis,i) => dot(axis,r.xyz_m)+g.t_m[i]);
    if (![X,Y,Z].every(finite) || Z <= 0) { row.reason="behind_camera"; continue; }
    const u = fx*X/Z + cx, v = fy*Y/Z + cy;
    if (![u,v].every(finite) || u-e < 0 || v-e < 0 || u+e >= width || v+e >= height) {
      row.reason="out_of_view"; continue;
    }
    if (!validBoxes(f.boxes,g.size)) { row.reason="invalid_detections"; continue; }
    if (!f.boxes.length) { row.reason="no_detection"; continue; }
    const hits = f.boxes.filter(b => {
      const [x,y,X,Y] = b.xyxy;
      return u+e >= x && u-e < X && v+e >= y && v-e < Y;
    });
    for (const b of hits) claims.set(b,(claims.get(b) || 0)+1);
    if (!hits.length) { row.reason="spatial_mismatch"; continue; }
    if (hits.length > 1) { row.reason="ambiguous_boxes"; continue; }
    const [x,y,x2,y2] = hits[0].xyxy;
    if (!(x <= u-e && u+e < x2 && y <= v-e && v+e < y2)) {
      row.reason="edge_uncertain"; continue;
    }
    singles.push([row,hits[0]]);
  }
  for (const [row,b] of singles) {
    if (claims.get(b) !== 1) { row.reason="ambiguous_tracks"; continue; }
    Object.assign(row,{camera:"matched",reason:"unique",detection_id:b.id,label:b.label});
  }
  return report;
}

function testReplay(replay, fixture) {
  const clone = x => JSON.parse(JSON.stringify(x));
  const passed = [];
  function check(ok, why) { if (!ok) throw Error(why); }
  function freeze(x) {
    if (x && typeof x === "object") { Object.values(x).forEach(freeze); Object.freeze(x); }
    return x;
  }
  function trial(name, edit, expected) {
    const input = clone(fixture);
    edit(input);
    const {radar,camera} = freeze(input);
    const before = JSON.stringify(input);
    const result = replay(radar, camera);
    check(JSON.stringify(result) === JSON.stringify(replay(radar,camera)), name+" nondeterminism");
    check(JSON.stringify(input) === before, name+" mutation");
    check(result.annotations.length === radar.tracks.length, name+" lost observation");
    result.annotations.forEach((a,i) => {
      const r = radar.tracks[i];
      check(a.track_id === r.track_id && a.stamp_ns === r.stamp_ns && a.row === i, name+" bad key");
      if (a.camera === "unknown") check(a.label === null && a.detection_id === null, name+" leaked label");
      else check(a.camera === "matched" && a.reason === "unique" && a.label==="tagged block" &&
                 a.detection_id === "tag1",name+" bad confirmation");
    });
    const why = result.annotations.map(a => a.reason);
    if (typeof expected === "string") check(why[0] === expected,name+" got "+why[0]);
    else check(JSON.stringify(why) === JSON.stringify(expected),name+" got "+JSON.stringify(why));
    passed.push(name);
    return result;
  }
  const many = cause => fixture.radar.tracks.map(() => cause);
  const demo = ["unique","ambiguous_boxes","no_detection","out_of_view","spatial_mismatch",
                "ambiguous_tracks","ambiguous_tracks","stale"];
  const result = trial("tabletop clip",()=>{},demo);
  check(result.annotations[0].delta_ns === "6000000" && result.annotations[0].worst_separation_ns === "11000000",
        "Offset sign or uncertainty calculation failed");
  trial("no camera",i=>i.camera=null,many("no_camera"));
  trial("no frames",i=>i.camera.frames=[],many("no_frame"));
  trial("no tracks",i=>i.radar.tracks=[],[]);
  trial("known bad offset",i=>i.camera.sync.camera_to_radar_ns="1020000000",many("stale"));
  trial("unknown receipt delay",i=>delete i.camera.sync.radar_error_ns,many("unverified_clock"));
  trial("negative uncertainty",i=>i.camera.sync.camera_error_ns="-1",many("unverified_clock"));
  trial("clock mismatch",i=>i.camera.clock="clock-B",many("unverified_clock"));
  trial("missing sync",i=>delete i.camera.sync,many("unverified_clock"));
  trial("missing provenance",i=>delete i.camera.geometry.provenance,many("unverified_geometry"));
  trial("unrelated recording",i=>i.camera.radar_recording="different",many("unpaired_recording"));
  trial("no synthetic calibration for real records",i=>i.radar.kind=i.camera.kind="recorded",
        many("unverified_geometry"));
  trial("no fabricated evidence on radar bag",i=>i.radar.kind="recorded",many("unpaired_recording"));
  trial("frame mismatch",i=>i.radar.tracks[0].frame_id="other","frame_mismatch");
  trial("clock validity",i=>i.camera.sync.valid_from_ns=i.radar.tracks[1].stamp_ns,"outside_sync_interval");
  trial("at 50 ms",i=>i.camera.sync.camera_to_radar_ns="59000000","unique");
  trial("one ns beyond 50 ms",i=>i.camera.sync.camera_to_radar_ns="59000001","timing_uncertain");
  trial("duplicate times",i=>i.camera.frames[1].stamp_ns=i.camera.frames[0].stamp_ns,"ambiguous_time");
  trial("competing earlier frame",i=>i.camera.frames[1].stamp_ns="1799999999974000000","ambiguous_time");
  trial("never skip an empty nearest frame",i=>{
    i.camera.frames[1].stamp_ns="1800000000010000000";
    i.camera.frames[1].boxes=i.camera.frames[0].boxes;
    i.camera.frames[0].boxes=[];
  },"no_detection");
  trial("unordered frames",i=>i.camera.frames.reverse(),demo);
  trial("unordered boxes",i=>i.camera.frames[1].boxes.reverse(),demo);
  trial("reverse track order",i=>i.radar.tracks.reverse(),[...demo].reverse());
  trial("behind camera",i=>i.radar.tracks[0].xyz_m[0]=-1,"behind_camera");
  trial("zero depth",i=>i.radar.tracks[0].xyz_m[0]=0,"behind_camera");
  trial("bad coordinates",i=>i.radar.tracks[0].xyz_m[0]=null,"invalid_position");
  trial("non-rotation",i=>i.camera.geometry.R[2][0]=-1,many("unverified_geometry"));
  trial("translation changes projection",i=>i.camera.geometry.t_m[0]=0.4,"spatial_mismatch");
  trial("border uncertainty",i=>i.camera.frames[0].boxes[0].xyxy[0]=219,"edge_uncertain");
  trial("half-open right edge",i=>i.camera.frames[0].boxes[0].xyxy[2]=224,"edge_uncertain");
  trial("malformed box",i=>i.camera.frames[0].boxes[0].xyxy[2]=800,"invalid_detections");
  trial("error overlaps a second box",i=>i.camera.frames[0].boxes.push(
    {id:"other",label:"box",xyxy:[224,205,252,230]}),"ambiguous_boxes");
  trial("different camera ID never becomes track ID",i=>i.radar.tracks[0].track_id="independent","unique");
  return passed;
}
function runBench(args, readText, fixture) {
  if (args.length === 1 && args[0] === "--self-test") {
    const checks = testReplay(replay,fixture);
    return {synthetic_checks_passed:checks.length, checks};
  }
  if (args.length === 1 && args[0] === "--demo") return replay(fixture.radar,fixture.camera);
  if (args.length < 1 || args.length > 2 || args.some(path => !path.endsWith(".json"))) {
    throw Error("Usage: node replay.cjs --self-test | --demo | radar.json [camera.json]");
  }
  const radar = JSON.parse(readText(args[0]));
  const camera = args.length === 2 ? JSON.parse(readText(args[1])) : null;
  if (args.length === 2 && !camera) throw Error("Expected a camera JSON object");
  return replay(radar,camera);
}

if (require.main === module) {
  const fs = require("node:fs");
  function readText(path) {
    if (!fs.lstatSync(path).isFile()) throw Error("Expected a regular local JSON file");
    return fs.readFileSync(path,"utf8");
  }
  try {
    const result = runBench(process.argv.slice(2),readText,require("./tabletop.json"));
    console.log(JSON.stringify(result,null,2));
  } catch (e) {
    console.error(e.message);
    process.exitCode = 2;
  }
}
module.exports = {replay,runBench};
