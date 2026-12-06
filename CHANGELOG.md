# Changelog

All notable changes to `d1-ee-sdk` are recorded here, newest first. The
format follows [Keep a Changelog 1.1.0](https://keepachangelog.com/en/1.1.0/);
versions follow `0.x` SemVer (README, "Versions").

## [Unreleased]

### Added

- `end_effector_calibration.shm/1`, a sibling contract for calibration
  procedures: a provider declares the procedures it can run (id, label and
  steps in English and optionally Japanese, whether it moves the device,
  whether the device must be free, a bound on its duration) on the topic
  `<base>/calibration`, and d1-firmwared starts and aborts runs on the
  request-response service `<base>/calibration_request` and reads each run's
  progress, step, message and result from the topic. The calibration data
  stays with the provider. The text is
  `spec/end_effector_calibration.shm/1.md`, the layout is pinned in
  `spec/end_effector_calibration.shm/1.layout.json`, and the crate
  `d1fw-ee-calibration` holds the wire, the documents and the ports.
- `Provider::calibration_procedures`, `Provider::calibration_ready` and
  `Provider::calibrate` (with `CalibrationProgress`): `serve` publishes the
  declaration and the run, answers start and abort, refuses `set` and drops
  joint and lane targets while a run stands, and aborts the run on an
  abort, on every stop, on the daemon's absence and past its bound; an
  aborted procedure that moves the device is followed by `stop`.
- `d1fw-ee-harness`: `CalibrationDaemon` and `conformance::calibration`;
  `TestProvider` declares two procedures (`hold`, `sweep`) and
  `TestRecord::calibrate_ms`, `refuse_next_calibration` and
  `calibrations_done` steer and observe them.
- `tools/check-layout-sha.sh` checks the calibration layout's pin.
- `end_effector_lane.shm/1`, a sibling contract for a direct high-rate
  command lane: a writer granted a side's lane by d1-firmwared sends joint
  targets as 320-byte datagrams to the provider's AF_UNIX socket, and the
  provider judges each one against the daemon's `lane_control` topic
  (grant, generation, token, kill latch, stop generation), the descriptor's
  limits, the command's age and the writer's keep-alive. The text is
  `spec/end_effector_lane.shm/1.md`, the layouts are pinned in
  `spec/end_effector_lane.shm/1.layout.json`, and the crate
  `d1fw-ee-lane` holds the wire, the gate and a sender.
- `ServeOptions::lane` (`LaneOptions`): a provider offers the lane, takes
  accepted targets through `Provider::joints`, stops the device once when a
  writer lapses, refuses the daemon's `set` and drops its `joints` while a
  grant stands, and echoes every verdict on `lane_echo` for observers and
  recording.
- `d1fw-ee-harness`: `LaneDaemon` publishes a side's lane control in a
  provider's tests, and `conformance::lane` drives a provider through every
  rule of the lane contract.
- `deploy/`: the `d1-ee-lane` group (sysusers.d) and the
  `/run/d1-ee-lane` socket directory (tmpfiles.d); the provider unit may
  write there.
- `TestRecord::joints_ms` and `TestRecord::motions`: a test can slow the
  test provider's `joints` and read the order of its `joints` and `stop`
  calls.

### Fixed

- A stop now takes effect against every joint target not yet applied, the
  daemon's or the lane's: a target waiting to be taken is dropped, and a
  `joints` call in flight returns before `Provider::stop` runs, so the
  provider is never driven after a stop that came after the target. Before,
  a lane datagram taken in the same wake as a stop, or one waiting behind a
  call in flight, could drive the stopped device again.
- `Endpoint::drain` reads at most `MAX_DRAIN` (64) datagrams at once, so a
  writer that floods a lane socket cannot keep the provider's port thread
  from its stops, heartbeats and state.

## [0.3.1] - 2026-11-15

### Fixed

- `FlangeBus` no longer stays busy for good after the relay binds it afresh.
  A relay that opened its services again (their segments removed by
  systemd-logind's `RemoveIPC=yes`) or restarted counts `tx_seq_seen` from 0,
  while the provider kept counting its published frames from its start: once
  32 or more had been published, every `send` waited for a `tx_seq_seen`
  that only its own next frame could advance, and failed with "the flange
  relay is busy: the relay has not taken the frames already published"
  (seen on a D1 with d1-firmwared 0.19.0 and `d1-ee-dh-ag100100` 0.3.1: every
  `set` and state read refused after the first removal). The window now
  counts only frames published since the relay's current binding began: a
  status that binds the provider after none did, from another daemon
  instance, or with a `tx_seq_seen` that went back starts a new binding.
  The contract's rule 4 (`spec/flange_bus.shm/1.md`) says so; the wire and
  the layouts are unchanged.

## [0.3.0] - 2026-11-15

### Fixed

- A provider whose services' shared-memory segments were removed under it
  opens them again by itself. systemd-logind's default `RemoveIPC=yes`
  deletes every `/dev/shm` object of an account when its last login session
  ends, and d1-firmwared and its providers run under a login account: the
  topics already connected kept flowing, but a `command` request sent
  afterwards never reached the provider, and a restarted provider found the
  static configuration without its dynamic segment (`SystemInFlux`). The
  provider runtime (`serve`) and `FlangeBus` now check their services'
  dynamic segments every second (missing, or another file under the same
  name) and, when one is gone, give up their ports without dropping them and
  open the services again every second until d1-firmwared has opened its
  own afresh; the side is then announced again (descriptor, heartbeat) and
  the flange channel admitted again. The given-up ports stay registered, so
  leaving them cannot remove the new services' files by name. New
  dependency: `iceoryx2-cal` `=0.9.3`, the same release as `iceoryx2`.

### Changed

- The providers the hub distributes are named `<vendor>.<model>` and
  `d1-ee-<vendor>-<model>` with no hyphen inside either name, from 0.2.0:
  `d1-firmware.end-effector.dh.ag100100` (`d1-ee-dh-ag100100`),
  `….robotera.xhandlite` (`d1-ee-robotera-xhandlite`), `….leadshine.dh116`
  (`d1-ee-leadshine-dh116`), `….linkerbot.o30` (`d1-ee-linkerbot-o30`) and
  `….damiao.custom` (`d1-ee-damiao-custom`). The golden manifest and the
  published fixtures are their 0.2.0 manifests; the shared rule files name
  `d1-ee-dh-ag100100`; d1-3's fit fixture
  (`tests/fixtures/d1-3.robot-fit.json`) names `….damiao.custom`
  `>=0.2.0, <0.3.0`. The retired ids and package names are listed in
  `docs/third-party-providers.md`.
- A provider manifest's `id` is a dotted namespace of two to six lowercase
  segments (`ID_PATTERN`, at most `ID_MAX_LENGTH` = 64 characters), by
  convention `d1-firmware.end-effector.<vendor>.<model>`; it was exactly
  `<vendor>.<name>`. The template's id is
  `d1-firmware.end-effector.acme.g1`. The providers the hub distributes are
  republished under `d1-firmware.end-effector.dh.ag`, `….damiao.motor`,
  `….linkerbot.o30`, `….leadshine.dh116` and `….robotera.xhand-lite` (same
  versions); the `omakase.*` entries stay on the hub, retired
  (`docs/third-party-providers.md`). `ProviderManifest::vendor` is the
  segment before the last. The id's accept and refuse cases are a shared
  rules file (`tests/fixtures/rules/provider-id.txt`), held by
  d1-provisioning's reader as well.

### Added

- **The grip-force convention** (`spec/end_effector.shm/1.md` §9): one
  `force_percent` on the end-effector `set`, `0` (the gentlest force the end
  effector applies) … `100` (its strongest), mapped linearly onto each
  device's own range, and the `grip_force` report (`mode` `adjustable`,
  `fixed` or `not_taken`, the requested percent, the applied native value,
  its unit token, the native range and, where the vendor documents a basis,
  approximate newtons). It is a convention over the existing `extra` object
  and detail `data`: no layout, type name, code or `LAYOUT_SHA256` changes,
  and the contract stays version 1; §6 says such conventions need no new
  major. The contract crate names the keys and the range
  (`FORCE_PERCENT`, `GRIP_FORCE`, `FORCE_PERCENT_MIN`, `FORCE_PERCENT_MAX`).
- `d1fw-ee-provider`: `GripForce` (with `GripForceMode`, `ForceUnit`,
  `ForceRange::at_percent` and `GripForce::validate`), the parse
  `force_percent(&SetCommand)` and `check_force_percent`; `check_set`
  refuses a declared `force_percent` that is not a finite number in
  `[0, 100]` (`unprocessable`).
- `d1fw-ee-harness`: `SetRequest::force_percent`, applied by `Host` as the
  daemon does — refused outside `[0, 100]`, beside a grip or a torque, or
  inside a client `extra`; sent as `extra.force_percent` to a provider that
  declares the key, dropped before the wire for one that does not — and
  `Host::grip_force`, the side's report (the provider's, or `not_taken`).
- `d1fw-ee-hand`: every hand declares `force_percent`. `HandFacts::force`
  (`HandForce`: unit and native range) names a model's adjustable
  grip force and `HandLink::set_force_cap` applies it, before the
  closedness command of every `set`; the cap stays in effect for streamed
  joints until the next `set`, and a `set` without `force_percent` restores
  the device's default. A model without a range accepts the percent and
  reports `fixed`. `hand.state/1` gains the optional `grip_force` property
  (schema updated additively), present in every state a `HandProvider`
  publishes. A hand crate adds `force` to its `HandFacts`. The hand
  harness (feature `test-support`) re-exports `Host` and `SetRequest`, so a
  hand crate's tests send a `set` with `force_percent` through the host.

- The provider manifest `omakase-ee-provider/1`: its JSON Schema
  (`schema/omakase-ee-provider-1.schema.json`) and the crate
  `d1fw-ee-manifest` — the `ProviderManifest` type, the rules the schema
  cannot state (the SDK range holding the conformance harness, `{side}` as
  the only placeholder, the program under `/opt/<package>/bin/`, a registry
  package's key naming the release's `.deb`, one posture value per joint, a
  self-contained draft 2020-12 `config_schema`), the check against a
  provider's descriptor, and the command `d1fw-ee-manifest check <file>
  [--descriptor <json>]`. The manifest of d1-ee-ag 0.1.1 is its golden test.
- The manifest's rules are those of d1-provisioning's on-robot reader, case
  for case (`crates/d1fw-ee-manifest/tests/fixtures/rules/`, shared with
  d1-provisioning's tests): a provider that reads no configuration file
  names none of `launch.config_dir`, `launch.config_file` and
  `config_schema` (all three or none; `calibration.required` then false);
  `package.arch` takes `all`; `launch.command` is one character allow-list,
  `COMMAND_PATTERN`; `launch.config_dir` is a directory of its own under
  `/etc`, not the daemon's layer directory nor under `/etc/systemd*` or
  `/etc/apt*`; `launch.config_file` ends in `.toml`; a version range is a
  comparator list with plain `MAJOR.MINOR.PATCH` operands, a bare version
  exact (`version_range`, `RANGE_PATTERN`), no Cargo caret, tilde or
  wildcard. `d1fw-ee-manifest check` warns about valid JSON the reader
  refuses (`\u`, `\b`, `\f` escapes, empty or dotted keys, a key twice).
  The published documents (the five provider manifests and the fit of d1-3
  revision 2) are test fixtures.
- `template/`: a provider repository to copy — a crate implementing
  `Provider` over a fake transport, its conformance test against
  `d1fw-ee-harness`, Debian packaging, CI and release workflows, and its
  `manifest.json` — built and tested against this checkout by
  `tools/check-template.sh`, a step of CI.
- `docs/third-party-providers.md`: the developer path from a device to a
  robot without an Omakase service, what is trusted and what checks what,
  and the hub route of the providers the artifacts hub distributes.

- `d1-arm-loopbench` reports the daemon's own record of the command path
  after a stream, when the daemon offers it (`GET /v1/arm/command_path`):
  the time of each command per stage inside the daemon over the last second
  (p50 / p99 / max) and the controller's uptake of the writes (echo lag,
  consumption and feedback rates, targets in flight, saturation, pacing);
  `daemon_command_path` in the JSON report (`null` without it).

## [0.2.0] - 2026-10-16

### Added

- The arm contracts `arm_feedback.shm/1` (layout SHA-256
  `f9bbac48eff4d24449d66f0219ee32960ecf58cf39aebc4d49b522909758b65a`),
  `arm_status.shm/1` (`c7d6685594206be6d58ed7d7f28fe5701eaf3818dc7d40d45156143c621868fb`),
  `arm_events.shm/1` (`2377745c6660434a2b805afb5feb21b7299a38cbfa03928b3e53a1d87142d619`)
  and `arm_command.shm/1` (`987222e48bb079782e01a5d541b0bf19017a67fdf53dbacbc4172d278493c4be`),
  as d1-firmwared serves them, with their Rust crate `d1fw-arm-shm-contract`
  (iceoryx2 `=0.9.3`, the end-effector contracts' root and header).
- `d1-arm-loopbench`: a client of the arm contracts that streams
  `arm_command.shm/1` at a chosen rate and reports the written rate, the
  daemon-added and end-to-end latency, the controller's frame-miss counters
  and every refusal, with gates for a robot run.
- `tools/check-layout-sha.sh` checks the four arm layouts' pins too.

## [0.1.0]

### Added

- The contracts `end_effector.shm/1` (layout SHA-256
  `30414fd5c321b72ee171a14edb56fca3ac2fa19b25881454383fc9a160f5dfee`) and
  `flange_bus.shm/1` (layout SHA-256
  `43d74ebf4944cf21c40e368cf6816ef0bc71698a5b2fe34988d8dfe12bf766b7`), as
  d1-firmwared serves them, with their Rust crate `d1fw-ee-shm-contract`
  (iceoryx2 `=0.9.3`).
- `d1fw-ee-provider`: the provider SDK (`Provider`, `serve`, `FlangeBus`,
  `TestProvider`) and the unit and packaging conventions (`unit`:
  `PROVIDER_UNIT`, `PROVIDER_CONFIG_DIR`, `program_path`).
- `d1fw-canfd`: the CAN FD frame, frame kinds and bus seam.
- `d1fw-ee-hand`: the multi-finger hand framework and the `hand.state/1`
  detail with its JSON Schema (`schema/hand.state-1.json`).
- `d1fw-ee-harness`: `Host` (the daemon's side of both contracts, with the
  flange relay over a simulated device and the daemon's HTTP statuses),
  `Recorder`, golden-frame comparison, `ProviderProcess`,
  `conformance::lifecycle`, and the binary `d1-ee-test-provider`.
- The template unit `deploy/systemd/d1-firmwared-ee-provider@.service`.
- The provider author's guide `docs/end-effector-shm-interface.md`.
