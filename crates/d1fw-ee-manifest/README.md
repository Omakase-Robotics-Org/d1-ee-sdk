# d1fw-ee-manifest

The provider manifest `omakase-ee-provider/1`, which describes one release
of an end-effector provider to the robot that runs it, and the end-effector
profile `omakase.ee_profile.v1`, which describes one model it drives
(`profile`, below):

- `SCHEMA_JSON`: the JSON Schema (draft 2020-12) committed as
  `schema/omakase-ee-provider-1.schema.json`;
- `ProviderManifest`: the document as a Rust type. `parse` checks the
  schema, then the rules a schema cannot state: the `sdk.d1_ee_sdk` range
  holds `conformance.version`; `{side}` is the only placeholder of
  `launch.command` and `launch.config_file` and appears in both; the program
  is a file under `/opt/<package>/bin/`; a `registry` package's key names
  this release's `.deb`; each posture has one value per joint; models are
  distinct; `config_schema` is a self-contained draft 2020-12 schema. A
  provider that reads no configuration file names none of
  `launch.config_dir`, `launch.config_file` and `config_schema`;
- `version_range`: the range grammar of `sdk.d1_ee_sdk` and a fit's
  `provider.version` (comparators `>=`, `>`, `<=`, `<`, `=` or none for `=`,
  plain `MAJOR.MINOR.PATCH` operands, joined by commas; `RANGE_PATTERN`), and
  `COMMAND_PATTERN`, the expression of `launch.command`; d1-provisioning's
  reader uses both verbatim;
- `reader_warnings`: valid JSON that d1-provisioning's on-robot reader
  refuses (`\u`, `\b`, `\f` escapes; empty or dotted keys; a key twice);
- `ProviderManifest::check_descriptor`: the manifest against the descriptor
  a provider announced (`GET /v1/end_effectors/{side}`, or a bare
  descriptor): the model is listed, the driver and the joint count agree, the
  guard envelope id is listed, and each posture resolves to joint targets;
- the command `d1fw-ee-manifest`:

  ```sh
  d1fw-ee-manifest check manifest.json [--descriptor descriptor.json]
  d1fw-ee-manifest schema
  d1fw-ee-manifest profile check ee-profile.json [--descriptor descriptor.json] [--manifest manifest.json]
  d1fw-ee-manifest profile schema
  ```

  `check` exits 0 for a valid manifest (and an agreeing descriptor), 1 for
  an invalid one or a disagreeing descriptor, 2 for a file it cannot read;
  a reader warning is printed and leaves the status as it is.

`profile` (`src/profile.rs`): `PROFILE_SCHEMA_JSON`, the JSON Schema
committed as `schema/omakase.ee_profile.v1.schema.json`; `EeProfile`, the
document as a Rust type, whose `parse` checks the schema and then the rules
it cannot state (the model id grammar of `d1fw-ee-model-id` with no alias,
distinct joint names, a `range` retarget with one row per joint in joint
order and no channel twice in a row, a description mapping joints of the
profile onto distinct URDF joints); `EeProfile::check_descriptor`, the
profile against the descriptor the provider announces with its built-in
configuration (the model, an alias resolved; the joints by name and order;
the tool when the descriptor declares one; each retarget output inside the
joint's limits); `EeProfile::check_manifest`, the profile against the
provider's manifest (a listed model, its joint count, each `closes_toward`
against the `open` and `closed` postures); `install_path`, where a package
installs a model's profile under its prefix
(`share/omakase/ee-profiles/<maker>/<model>.json`).
`tests/fixtures/profile/accepted/` and `refused/` are the shared cases: a
`refused/schema-*` document fails the JSON Schema alone, a `refused/rule-*`
document only the rules.

The crate needs no network and does not link the shared-memory transport:
it runs on a developer's machine, in a release job and on a robot alike.
`tests/fixtures/d1-ee-dh-ag100100.manifest.json` is the manifest of
d1-ee-dh-ag100100 0.2.0 and `tests/fixtures/d1-3.robot-fit.json` the fit of
d1-3 in the hub's JSON form; `tests/fixtures/published/` holds the other
documents the hub serves (d1-firmware.end-effector.damiao.custom 0.2.0,
d1-firmware.end-effector.robotera.xhandlite 0.2.0), the descriptors they are
held to, and the manifests of d1-firmware.end-effector.leadshine.dh116 0.2.0
and d1-firmware.end-effector.linkerbot.o30 0.2.0, which read no
configuration file;
`tests/fixtures/rules/` the accept and refuse cases d1-provisioning's tests
share.
The developer path is `docs/third-party-providers.md`.
