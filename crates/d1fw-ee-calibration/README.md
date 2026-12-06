# d1fw-ee-calibration

The calibration contract of the D1's end effectors,
`end_effector_calibration.shm/1`, in Rust: how a provider declares the
calibration procedures it can run, and how `d1-firmwared` starts and aborts
them on an operator's behalf and reads their progress and result.

- `wire` — the three `#[repr(C)]` messages: `Report` (the provider's
  declaration and its current run, on the topic `<base>/calibration`),
  `Request` and `Response` (start and abort, on the request-response service
  `<base>/calibration_request`).
- `model` — the JSON documents inside them (`Procedure`, `Run`,
  `RunReport`) with their checks, and the conversions to and from the wire.
- `ports` — the iceoryx2 ports of each side (`ProviderPorts`,
  `DaemonPorts`) with the contract's service settings.
- `layout` — the layout document, equal to the committed
  `spec/end_effector_calibration.shm/1.layout.json`, whose SHA-256 is pinned
  in `CALIBRATION_LAYOUT_SHA256`.

The crate depends on no other crate of this SDK, so a consumer that takes the
end-effector contract at a released tag can take this one beside it. The
contract's text is `spec/end_effector_calibration.shm/1.md`; a provider built
on `d1fw-ee-provider` gets every rule of it through `serve`.
