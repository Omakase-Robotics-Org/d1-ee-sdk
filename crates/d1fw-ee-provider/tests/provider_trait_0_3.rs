//! A provider written against the 0.2/0.3 `Provider` trait (the five
//! required methods, no `link_report`) compiles unchanged and is served.

use std::sync::Arc;

use async_trait::async_trait;
use d1fw_ee_provider::{
    Descriptor, Provider, ProviderError, ServeOptions, ServiceNames, SetCommand, ShmRoot, State,
    TestProvider, serve,
};

struct Before04;

#[async_trait]
impl Provider for Before04 {
    fn descriptor(&self) -> Descriptor {
        TestProvider::gripper_descriptor()
    }
    async fn set(&self, _command: SetCommand) -> Result<(), ProviderError> {
        Ok(())
    }
    async fn joints(&self, _targets: Vec<f64>, _timestamp_us: u64) -> Result<(), ProviderError> {
        Ok(())
    }
    async fn read(&self) -> Result<State, ProviderError> {
        Ok(State::default())
    }
    async fn stop(&self) -> Result<(), ProviderError> {
        Ok(())
    }
}

#[tokio::test(flavor = "multi_thread")]
async fn a_provider_without_link_report_compiles_and_serves() {
    let root = ShmRoot::scratch();
    let handle = serve(
        Arc::new(Before04),
        ServeOptions::new(root.clone(), ServiceNames::new("vendor/ee/before").unwrap()),
    )
    .await
    .expect("served");
    assert_ne!(handle.instance_id(), 0);
}
