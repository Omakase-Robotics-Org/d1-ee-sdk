# Third-party end-effector providers

This guide is the path from an end effector on the bench to that end
effector working on a D1, for a developer outside Omakase Robotics, for a
partner, and for in-house development alike. Every step runs on the
developer's machine and on the robot: no Omakase service, account or
approval is involved.

`d1-firmwared` names no end effector. A side is served by a **provider**, a
process of its own speaking `end_effector.shm/1` through this SDK
(`docs/end-effector-shm-interface.md`). What the robot needs to run one is
described by two documents:

- the **provider manifest** `omakase-ee-provider/1`
  (`schema/omakase-ee-provider-1.schema.json`): one release of a provider —
  its package, the contract and SDK range it was built for, the command a
  side's unit runs, the JSON Schema of its configuration file, the models it
  drives with their joints and named postures, its guard envelope ids,
  whether it needs a calibration, and its conformance run;
- the robot's **fit** `omakase-robot-fit/1` (defined by d1-provisioning):
  which provider, by `{id, version}`, is on which side, with the side's
  configuration and, when the manifest requires one, its calibration.

d1-provisioning applies the two: it writes the side's
`/etc/d1-firmwared/ee-provider/<side>.env` from `launch.command`, the side's
configuration file at `launch.config_dir`/`launch.config_file` when the
manifest names one (the fit's calibration appended when
`calibration.required` is true; a provider that reads no file gets none), and enables
`d1-firmwared-ee-provider@<side>`. A teleoperation client reads the model's
`postures` (`open`, `closed`, `pinch`, …) instead of carrying code for the
hand. Neither d1-provisioning nor the teleoperation stack changes for a new
provider.

## 1. Write the provider

Start from `template/` (its README has the copy-and-rename commands): a
crate implementing `d1fw_ee_provider::Provider` over a fake device
transport, with its conformance test, its Debian packaging, its CI and
release workflows, and its `manifest.json`. Replace the fake transport with
the device's bus and declare what the device is in the descriptor: joints
(name, unit `rad` or `fraction`, min, max), capabilities, command ceiling,
tool, guard envelope id. The rules a provider must follow are
`spec/end_effector.shm/1.md` (and `spec/flange_bus.shm/1.md` for a device on
the arm's flange CAN channel). A provider that takes the client's grip force
(`force_percent`) declares the `set_extra` key `force_percent` and publishes
the `grip_force` report, the convention of that spec's §9; one that does not
is served unchanged, and the daemon reports its side `not_taken`.

## 2. Pass conformance locally

```sh
cargo test --workspace --all-features
d1fw-ee-manifest check manifest.json --descriptor target/conformance/descriptor-a.json
```

The template's conformance test runs `d1fw_ee_harness::conformance::lifecycle`
against the provider binary — the declaration accepted, every declared verb
answered, the stop, SIGKILL and restart with the same declaration, SIGTERM
ending it cleanly — on any Linux machine, with no robot, and writes the
descriptor the harness accepted. `d1fw-ee-manifest check` then validates the
manifest (exit 0 valid, 1 invalid, 2 unreadable) and holds it to that
descriptor: the model is listed, its driver and joint count agree, its
guard envelope id is listed, and every posture resolves to joint targets
(printed in the joints' own units).

Install the command from this repository:

```sh
cargo install --locked --git https://github.com/Omakase-Robotics-Org/d1-ee-sdk --tag <tag> d1fw-ee-manifest
```

## 3. Package it

`cargo deb -p <crate>` builds `<package>_<version>_<arch>.deb`, which
installs the program as `/opt/<package>/bin/<program>` and its references
under `/opt/<package>/share/`, writes no configuration and enables nothing.
The robots are arm64 with glibc 2.35: build the robot's package on arm64
inside `ubuntu:22.04` (the template's `release.yml` does, on a `v*` tag).

## 4. Write the manifest

`manifest.json` beside the code, one per release. Its `version` is the
package's version; the template's packaging test holds it equal to the
workspace version.

| Field | Rule |
| --- | --- |
| `schema` | `omakase-ee-provider/1` |
| `id` | `d1-firmware.end-effector.<vendor>.<model>` (below): the name a fit references |
| `version` | `MAJOR.MINOR.PATCH`, equal to the package's version (no pre-release suffix, which Debian orders differently) |
| `package` | `{name, arch, plane}`; `arch` `arm64`, `amd64`, or `all` for an architecture-independent package; `plane` `apt` for a package installed with dpkg or from an apt source of your own |
| `sdk` | `contract` `end_effector.shm/1`; `d1_ee_sdk` a version range (below) such as `">=0.2.0, <0.3.0"` |
| `launch.command` | the `.env` command: `/opt/<package>/bin/<program>` and its arguments, matching `^/[A-Za-z0-9_./{}=:,@+-]+( [A-Za-z0-9_./{}=:,@+-]+)*$` (ASCII words separated by single spaces, so no quoting, expansion, redirection, glob, comment or systemd `%` specifier: the unit word-splits it), `{side}` the only placeholder and required, the program word holding none |
| `launch.config_dir`, `launch.config_file` | the side's configuration file, for a provider that reads one: a directory of its own under `/etc` (each segment starting with a letter or digit; not `/etc/d1-firmwared/config.d` or below, the daemon's layers, nor under `/etc/systemd*` or `/etc/apt*`), and a `.toml` file name with `{side}` (e.g. `/etc/d1-ee-acme` and `{side}.toml`) |
| `config_schema` | JSON Schema draft 2020-12 of the configuration file, its TOML read as JSON; self-contained (no `$ref` outside it). `launch.config_dir`, `launch.config_file` and `config_schema` are given together or not at all: a provider that reads no configuration file (it takes everything from its command line and its descriptor) names none of the three |
| `models[]` | `model` and `driver` as the descriptor announces them; `links` from `flange`, `can`, `canfd`, `usb-serial`, `ethernet`; `joints` the descriptor's joint count; `postures` named vectors (names matching `^[a-z][a-z0-9_]{0,31}$`), one value per joint in descriptor order, each a fraction of that joint's range (`0` its `min`, `1` its `max`), `open` and `closed` required when the model has joints |
| `guard_models` | every `guard_model` a descriptor of the release declares |
| `calibration.required` | `true` when the fit must supply a calibration file, appended to the side's configuration file; always `false` for a provider that reads no configuration file |
| `conformance` | `harness` `d1fw-ee-harness`; `version` the harness release the run used, inside `sdk.d1_ee_sdk`; `run_url` optional: an https URL of a CI run, an absolute path of a local run log, or a hex digest (the commit, or the log's SHA-256) |

Nothing in a manifest needs a network to be read or checked.

An **id** is a dotted namespace: two to six segments of lowercase
`[a-z0-9-]`, each starting with a letter or digit, at most 64 characters:

```text
^[a-z0-9][a-z0-9-]*(\.[a-z0-9][a-z0-9-]*){1,5}$
```

The convention is `d1-firmware.end-effector.<vendor>.<model>`: the slot the
provider fills (an end effector of d1-firmware), the maker, and the model
or model family the release drives, e.g. `d1-firmware.end-effector.dh.ag100100`
for a DH-Robotics AG gripper. One id covers every model its manifest's
`models[]` lists: `d1-firmware.end-effector.damiao.custom` drives both
`damiao-v1.1` and `damiao-v1.2`. Neither the vendor nor the model segment
contains a hyphen. The provider's Debian package, repository and install
prefix are `d1-ee-<vendor>-<model>` with the same two names
(`d1-ee-dh-ag100100` for `d1-firmware.end-effector.dh.ag100100`).

A **model id** (`models[].model`, the descriptor's `model`) names one
end-effector model, where a provider id names a release that may drive
several. It is `<maker>/<model>`: the maker's short name, then the model
number in lowercase with spaces written as `-`. Each segment is lowercase
`[a-z0-9-]` starting with a letter or digit, with no `_`, and the whole id
is at most 64 bytes (the descriptor's `model` field):

```text
^[a-z0-9][a-z0-9-]*/[a-z0-9][a-z0-9-]*$
```

For example `robotera/xhand1-lite`, `wuji/wujihand2`, `leadshine/dh116s`,
`ag/ag-100-100`. Other names of a model are derived from its id, not chosen
beside it: the module path of the model in a package that holds one module
per maker and model, such as manipulation-kit's `end_effectors`, is the two
segments joined by `.` with every `-` as `_` (`robotera.xhand1_lite`). The
provider id is not derived (the manifest's `models[]` maps a release to its
models), and neither is the robot type of a recording, which the recording
and dataset tooling decide from the model id.

Ids published before this grammar that fall outside it have aliases, each
mapped to the id that replaces it and accepted until the next major release
of the SDK:

| Alias | Id |
| --- | --- |
| `damiao-v1.1` | `damiao/v1-1` |
| `damiao-v1.2` | `damiao/v1-2` |
| `robotera/xhand1_lite` | `robotera/xhand1-lite` |

The crate `d1fw-ee-model-id` (`validate`, `parse`, which also resolves an
alias, and `module_name`) and the one-file Python module
`python/d1_ee_model_id.py` (the same three functions, standard library
only) hold these rules; both read the accept, refuse, alias and derivation
cases in `crates/d1fw-ee-model-id/tests/fixtures/`. `d1fw-ee-manifest check`
does not yet check `models[].model` against the grammar.

A **version range** (`sdk.d1_ee_sdk`, and the fit's `provider.version`) is a
list of comparators joined by commas, all of which a version must satisfy.
A comparator is an operator — `>=`, `>`, `<=`, `<`, `=`, or none, which means
`=` — and a plain `MAJOR.MINOR.PATCH` (no leading zero, no pre-release or
build suffix); spaces may surround the operator and the commas:

```text
^ *(>=|<=|>|<|=)? *V *(, *(>=|<=|>|<|=)? *V *)*$     V = (0|[1-9][0-9]*)\.(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)
```

No other range syntax is taken: no `^`, `~`, `*` or `x` wildcard, partial
version or `||`. A bare version is exact, where Cargo would read it as a
caret range: write `">=0.2.0, <0.3.0"`, not `"0.2.0"`, for "any 0.2 release".

`d1fw-ee-manifest check` also warns (exit status unchanged) about JSON that
d1-provisioning's on-robot reader refuses although it is valid JSON: a
`\u`, `\b` or `\f` string escape (write the character itself), an object
key that is empty or holds a `.` (the reader's keys are dotted paths, which
matters for `config_schema` property names), and a key given twice in one
object. A manifest with such a warning cannot be applied on a robot.

`crates/d1fw-ee-manifest/tests/fixtures/rules/` holds the accept and refuse
cases of the id, the command, the configuration directory and file name, the
posture names and the version ranges; d1-provisioning's tests hold its
reader to the same files.

## 4a. Write the profile

Each model a provider drives has a profile, `omakase.ee_profile.v1`
(`schema/omakase.ee_profile.v1.schema.json`): the facts of the model that
its descriptor does not carry and that other software needs without asking
the provider. The provider package ships it; d1-firmwared serves it; the
teleoperation software, the setup software and the dataset tools read it
from there instead of keeping a table of models.

```json
{
  "schema": "omakase.ee_profile.v1",
  "model": "acme/g1",
  "display_name": { "en": "ACME G1", "ja": "ACME G1" },
  "purpose": { "en": "Gripper" },
  "tool": { "mass_kg": 0.5, "com_mm": [0, 0, 40], "tcp_xyz_mm": [0, 0, 120],
            "unmeasured": ["com_mm", "tcp_xyz_mm"] },
  "tip_connector": "can-fd",
  "joints": [ { "name": "jaw", "role": "jaw", "closes_toward": "min", "max_speed_per_s": 2.0 } ],
  "description": { "module": "acme/g1" }
}
```

| field | required | what it holds |
| --- | --- | --- |
| `schema` | yes | `omakase.ee_profile.v1` |
| `model` | yes | the model id `<maker>/<model>` (section 4), equal to the descriptor's `model` or the id its alias resolves to |
| `display_name` | yes | the model as a person knows it, by language tag (`en` required; `ja`, `zh` and others optional), at most 120 characters each |
| `purpose` | no | one line of what the model is for, by language tag |
| `tool` | yes | `mass_kg`, `com_mm`, `tcp_xyz_mm` (required in a tool), `tcp_rpy_deg` and `inertia` (absent: zeros), in the descriptor's field names and units; `unmeasured` lists the fields that are placeholders. Required because every model a profile describes is mounted on the arm, which carries its weight: a model whose tool has not been measured writes placeholders and names them in `unmeasured` |
| `tip_connector` | no | `can-fd`: the mode the arm's tip connector must be in when the model is fitted on the flange bus. Absent: the model asks no mode |
| `joints` | yes | one entry per descriptor joint, same names, same order: `role` (`jaw`, `<finger>.<motion>` with finger `thumb`, `index`, `middle`, `ring` or `pinky` and motion `flex`, `abduct` or `rotate`, or `other`; several joints may share a role), `closes_toward` (`min` or `max`: the limit of the joint's range the model's closed posture lies toward; absent for a joint closing does not move) and `max_speed_per_s` (the fastest the joint may be commanded, in its descriptor unit per second; absent: no limit stated) |
| `retarget` | no | how a glove pose drives the joints. `{"kind": "range", "joints": [...]}`: one row per joint in joint order, either `{"joint", "sources": [{"channel", "weight"}], "open", "closed"}` (the weighted mean of the glove's flexion channels, each 0 open to 1 closed, clamped to 0..1 and scaled from `open` to `closed` in the joint's unit, then clamped to its limits) or `{"joint", "hold"}`. `{"kind": "kit"}`: manipulation-kit holds code for the model, found by its id |
| `description` | no | what draws the model: `module`, a manipulation-kit description module id (`<maker>/<name>`); `joints`, descriptor joint → URDF joint taking its value unchanged (a joint left out is drawn by the module's own rules, such as a gripper's jaws). No mesh or URDF is ever in a profile |

A package installs a model's profile at
`/usr/share/omakase/ee-profiles/<maker>/<model>.json`, one file per model;
a package that drives two models installs two. With cargo-deb:

```toml
assets = [
    # ...
    ["../../ee-profile.json", "usr/share/omakase/ee-profiles/acme/g1.json", "644"],
]
```

d1-firmwared reads the file of the model a side's provider announced and
returns it as `profile` in `GET /v1/end_effectors/{side}` (`null` when no
provider has announced itself or no file is installed). The descriptor in
shared memory is unchanged.

Check the profile alone, against the descriptor your conformance run
accepted, and against your manifest:

```sh
d1fw-ee-manifest profile check ee-profile.json \
  --descriptor target/conformance/descriptor-a.json --manifest manifest.json
```

The check holds the profile to the schema and to the rules the schema cannot
state (the model is in the grammar and not an alias, joint names are
distinct, a `range` retarget has one row per joint in joint order and no
channel twice in a row, `description.joints` names joints of the profile and
distinct URDF joints); against the descriptor, to the same model, the same
joints in the same order, a tool equal to the descriptor's when it declares
one, and every retarget output inside the joint's limits; against the
manifest, to a listed model with the same joint count and closing directions
that agree with the `open` and `closed` postures. It exits 0, 1 (invalid or
disagreeing) or 2 (a file it cannot read). `d1fw-ee-manifest profile schema`
prints the schema.

In CI, call the SDK's action with the commit you build the checker from:

```yaml
- uses: Omakase-Robotics-Org/d1-ee-sdk/.github/actions/ee-profile-check@<commit>
  with:
    sdk-rev: <commit>
    descriptor: target/conformance/descriptor-a.json
    manifest: manifest.json
```

`crates/d1fw-ee-manifest/tests/fixtures/profile/` holds accepted and
refused profiles for readers in other languages: a `refused/schema-*` case
is refused by the JSON Schema alone, a `refused/rule-*` case only by the
rules above.

## 5. Install and apply on the robot

```sh
sudo dpkg -i d1-ee-acme_0.1.0_arm64.deb          # or apt from your own source
d1-provisioning apply --ledger fit.json \
  --provider-manifest d1-firmware.end-effector.acme.g1=manifest.json
```

`--ledger` is the robot's fit document, here a local file naming
`{"id": "d1-firmware.end-effector.acme.g1", "version": "0.1.0"}` on the
side; `--provider-manifest <id>=<file>` gives d1-provisioning the manifest
for that `id` from a local file. This is a supported path for development, partners and customers, not
an error state: the robot reports the side's provider as an **unregistered
provider** (applied from a local manifest rather than resolved from a
registry), and runs it like any other.

Check the side once it is applied:

```sh
curl -s http://<robot>/v1/end_effectors/a > descriptor.json
d1fw-ee-manifest check manifest.json --descriptor descriptor.json
```

`GET /v1/end_effectors/{side}` answers `available: true` and the accepted
descriptor once the provider has announced itself; the check accepts that
answer as it is.

A new release is the same loop: raise the version, pass conformance, build,
install, and apply the fit naming the new `{id, version}`.

## What is trusted, and what checks what

- **The provider is code the robot runs.** The unit runs it as the daemon's
  account, with access to the daemon's shared-memory root. On the local
  path, what vouches for the package and the manifest is the person who
  installed and applied them; the robot's "unregistered provider" fact keeps
  that visible.
- **Conformance** is evidence the developer produces: the harness's
  lifecycle on the released commit, referenced by `conformance`. The robot
  does not re-run it. What the daemon enforces at run time regardless is the
  contract itself: it accepts one valid declaration per provider instance,
  judges liveness by the heartbeat, validates and paces every command
  against the declaration, and raises the stop generation on a soft kill
  (`spec/end_effector.shm/1.md` §5).
- **The guard envelope** is not delivered by a provider. A descriptor's
  `guard_model` selects an envelope the daemon's arm guard already has; the
  guard knows `d1/parallel_gripper` only, checks every other id with that
  default envelope, and says so (`guard_model_applied`). An envelope for a
  new end effector is added to the daemon.

## Providers the artifacts hub distributes

Omakase Robotics distributes its own providers (d1-ee-damiao-custom, d1-ee-dh-ag100100, …)
through the artifacts hub (omakaseos-artifacts). That route is for those
providers only; nothing in sections 1 to 5 depends on it, and the manifest
is the same document either way.

- **The registry.** Each release's manifest is an entry selected by the hub
  registry node `d1/ee-providers`. A registry node is a path with a `match`
  list of rules `{type, name}` or `{type, namePrefix}`; a `public` node is
  projected to the signed document `_registry/<path>/index.json` with its
  detached signature at `_registry/sig/<sha256 of the bytes>.asc`
  (omakaseos-artifacts `PUBLISHING.md`, "The registry plane"). A robot's fit
  can then name `{id, version}` without a local manifest; robots' fits are
  themselves registry documents (`omakase-robot-fit/1`, node `d1/fits`).
- **The package's plane.** `package.plane` is `apt` for a package that is a
  member of the hub's signed apt suites (installed by apt, promoted between
  suites by the hub), or `registry` for a `.deb` published as a
  content-addressed artifact on the hub's manifest plane next to the
  manifest. A `registry` package carries its entry's `key` (relative to the
  hub's `baseUrl`, file name `<name>_<version>_<arch>.deb`), `sha256` and
  `sizeBytes`; a consumer downloads `baseUrl + "/" + key`, checks the digest
  and the size, and installs it with dpkg. `apt` carries none of the three.
- **Publishing** goes through the artifacts control plane's release ingest
  with GitHub OIDC (the `publish-release` action of omakase-artifacts-service,
  planes `apt` and `manifest`), admitted per repository by a publisher rule
  that declares the planes and names it may publish.
- **Trust on this route** is split three ways: the hub's signature and the
  node's `namePrefix` rule say who published the manifest under which
  vendor namespace (and the signed manifest's `sha256` and `sizeBytes` pin a
  `registry` package's bytes); `conformance` says the release passed the
  harness; the guard envelope stays the daemon's, as above.

The providers the hub distributes, by id:

| id | package | first published version |
| --- | --- | --- |
| `d1-firmware.end-effector.dh.ag100100` | d1-ee-dh-ag100100 (DH-Robotics AG-100-100) | 0.2.0 |
| `d1-firmware.end-effector.damiao.custom` | d1-ee-damiao-custom (damiao-v1.1, damiao-v1.2) | 0.2.0 |
| `d1-firmware.end-effector.linkerbot.o30` | d1-ee-linkerbot-o30 (Linkerbot O30) | 0.2.0 |
| `d1-firmware.end-effector.leadshine.dh116` | d1-ee-leadshine-dh116 (Leadshine DH116S) | 0.2.0 |
| `d1-firmware.end-effector.robotera.xhandlite` | d1-ee-robotera-xhandlite (ROBOTERA XHAND1 Lite) | 0.2.0 |

**Retired ids and package names.** Releases before 0.2.0 were published
under ids and packages that no longer name a provider: the ids `omakase.ag`,
`omakase.damiao`, `omakase.linkerbot`, `omakase.leadshine`, `omakase.xhand`,
`d1-firmware.end-effector.dh.ag`, `d1-firmware.end-effector.damiao.motor`
and `d1-firmware.end-effector.robotera.xhand-lite`, and the packages
`d1-ee-ag`, `d1-ee-damiao`, `d1-ee-linkerbot`, `d1-ee-leadshine` and
`d1-ee-xhand`. Their registry entries are withdrawn and purged from the
hubs, and the leadshine and linkerbot entries before 0.2.0 likewise; a fit
names an id of the table above. Each renamed package declares `Replaces`,
`Breaks (<< 0.2.0)` and `Provides` on its previous name, so installing it
removes the old one. A reader still accepts a retired id, which matches the
id pattern, but the hub no longer serves one.
