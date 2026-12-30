# CTBR Real-Flight Runtime (`ctbr_runtime`)

Self-contained source and build scripts for the patched Crazyflie 2.1 CTBR runtime used by `our_ipc_cf2_support`:

- **Nokov-only `liblibmotioncapture.so`**: compiled from `/home/nan/crazyswarm/ros_ws/src/crazyswarm/externalDependencies/libmotioncapture` with only `LIBMOTIONCAPTURE_ENABLE_NOKOV=ON`. This eliminates the NatNet vs Nokov `ClientCore` strong symbol collision that caused `SIGSEGV (-11)` on `crazyswarm_server` exit.
- **`libctbr_entry_transport.so` (v27)**: background radio scheduler, ACK feedback (`/cf2/bodyrate_sent`), `MOCAP_QUARANTINE_RESYNC` (v25), and 65536-event exit-flushed entry trace buffer (v27).
- **Patched `crazyswarm_server` (v23–v27)**: late-packet failure tolerance (v23), 400 ms transport uncertainty grace (v24), relaxed 300 ms mocap freshness / 15 consecutive radio failures matching the firmware 500 ms watchdog (v26), and `pre_vendor_trace_flush`.
- **`ego_crazyswarm_bridge.py` (v27)**: CTBR bodyrate handoff, `takeover_wait_timeout`, guarded landing, shutdown race guard, and default `/our_ipc/bodyrate_safety` subscription.

## Build & Verify

```bash
bash $(rospack find our_ipc_cf2_support)/ctbr_runtime/build_ctbr_runtime.sh
```

The build outputs go to `ctbr_runtime/build/` (gitignored). The script automatically runs `readelf -d`, `ldd`, and binary marker checks verifying:
- zero NatNet dependency,
- zero legacy `src/IPC` paths,
- `$ORIGIN` in `RUNPATH`,
- all v23–v27 markers present.

`run_ctbr_server.sh` is invoked automatically by `launch/cf2_server.launch`. It prepends `ctbr_runtime/build` to `LD_LIBRARY_PATH`, sets a default `CTBR_ENTRY_TRACE_FILE` under `~/.ros/our_ipc_logs/entry_traces/` if unset, and invokes `scripts/cf_arm_mocap_wrapper.sh` only when `arm_on_start:=true`.
