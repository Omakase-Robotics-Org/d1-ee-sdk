//! The hand conformance run (`harness::conformance`) against the SDK's own
//! hand main, with a hand that puts one frame on the flange channel per
//! command: a motion frame per enable and per target, a stop frame per
//! disable. The run starts this test binary as the provider process: given
//! the provider's command line (it carries `--prefix`), it is that process.

use std::process::ExitCode;

use d1fw_canfd::{CanFdBus, CanFdFrame, FrameKind};
use d1fw_ee_hand::{
    HandFacts, HandLink, HandSample, Side,
    app::{self, HandDevice},
    harness::{self, Expected},
    link::{CommandsWaiting, ReadError},
    sim::SimBus,
};
use d1fw_ee_provider::{ErrorKind, ProviderError, Tool};

const NODE: u16 = 3;
const MASS_KG: f64 = 0.4;

struct FrameHand;

struct FrameLink(Box<dyn CanFdBus>);

impl FrameLink {
    fn send(&self, kind: FrameKind, byte: u8) -> Result<(), ProviderError> {
        self.0
            .send_as(&CanFdFrame::new(0x100 + NODE, vec![byte]), kind)
            .map_err(|error| ProviderError::new(ErrorKind::Device, error.to_string()))
    }
}

impl HandLink for FrameLink {
    fn probe(&mut self) -> bool {
        true
    }
    fn enable(&mut self) -> Result<(), ProviderError> {
        self.send(FrameKind::Motion, 1)
    }
    fn disable(&mut self) -> Result<(), ProviderError> {
        self.send(FrameKind::Stop, 0)
    }
    fn set_fractions(&mut self, _axes: &[f64]) -> Result<(), ProviderError> {
        self.send(FrameKind::Motion, 2)
    }
    fn set_closedness(&mut self, _closed: f64) -> Result<(), ProviderError> {
        self.send(FrameKind::Motion, 3)
    }
    fn sample(&mut self) -> Result<HandSample, ReadError> {
        Ok(HandSample {
            positions: vec![0.0, 0.0],
            positions_wire: vec![0, 0],
            enabled: vec![false, false],
            ..HandSample::default()
        })
    }
}

impl HandDevice for FrameHand {
    type Link = FrameLink;

    fn facts(&self) -> HandFacts {
        HandFacts {
            driver: "frame-hand",
            model: "test/frame-hand",
            axes: &["one", "two"],
            max_command_hz: None,
            features: &[],
            tool: Tool {
                mass_kg: MASS_KG,
                com_mm: [0.0; 3],
                inertia: [0.0; 6],
                tcp_xyz_mm: [0.0; 3],
                tcp_rpy_deg: [0.0; 3],
            },
            openness: d1fw_ee_hand::state::open_from_closed,
            force: None,
        }
    }

    fn probe_first(&self, _side: Side) -> u16 {
        NODE
    }

    fn open(&self, bus: Box<dyn CanFdBus>, _node: u16, _waiting: CommandsWaiting) -> Self::Link {
        FrameLink(bus)
    }

    fn simulated(&self, _node: u16) -> Box<dyn CanFdBus> {
        Box::new(SimBus::new(|_| Vec::new()))
    }
}

fn main() -> ExitCode {
    if std::env::args().any(|arg| arg == "--prefix") {
        return app::main(FrameHand);
    }
    let binary = std::env::current_exe().expect("this test's binary");
    tokio::runtime::Builder::new_multi_thread()
        .enable_all()
        .build()
        .expect("a runtime")
        .block_on(harness::conformance(
            &binary,
            SimBus::new(|_| Vec::new()),
            &Expected {
                driver: "frame-hand",
                model: "test/frame-hand",
                node: NODE,
                tool_mass_kg: MASS_KG,
            },
        ));
    println!("test the_hand_main_conforms ... ok");
    ExitCode::SUCCESS
}
