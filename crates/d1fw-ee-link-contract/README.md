# d1fw-ee-link-contract

The `end_effector_link.shm/1` contract in Rust: the direct-link report a
provider publishes on `<base>/link` beside its `end_effector.shm/1`
services, when it reaches its device over a bus of the robot's computer
instead of through the daemon's flange relay. The normative text is
`spec/end_effector_link.shm/1.md`.

## What this crate is

- `wire` — the one `#[repr(C)]` message `Report` (`omakase_eelink_v1_Report`,
  344 bytes) and its bit `LINK_SIMULATED`.
- `model` — `LinkReport` (what a provider returns from
  `Provider::link_report`), `Sample` (the whole report), `Transport` (the
  manifest's link vocabulary without `flange`), the strict decode
  `Sample::from_wire`, the in-order checks `check_received` and the proof
  rule `is_proof`.
- `names` — `<base>/link`.
- `ports` — the topic's iceoryx2 settings, opened identically by both sides.
- `layout` — the machine-readable layout; it must equal the committed
  `spec/end_effector_link.shm/1.layout.json`, whose SHA-256 is
  `LINK_LAYOUT_SHA256`.

It depends on no other crate of this repository, so `d1-firmwared` can take
it at the release that introduced it while its `end_effector.shm/1` crates
stay pinned to an older one.
