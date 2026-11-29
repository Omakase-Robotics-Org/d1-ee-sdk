//! `ServeOptions` keeps the public layout of 0.2.0, 0.3.0 and 0.3.1: a
//! caller that builds it as a struct literal with exactly those six fields
//! and passes it to `serve(provider, options)` compiles unchanged.

use std::{sync::Arc, time::Duration};

use d1fw_ee_provider::{ServeOptions, ServiceNames, ShmRoot, TestProvider, serve};

#[test]
fn serve_options_literal() {
    let scratch = ShmRoot::scratch();
    let options = ServeOptions {
        root: scratch.clone(),
        names: ServiceNames::new("vendor/ee/literal").unwrap(),
        node_name: "literal".to_owned(),
        state_period: Duration::from_millis(20),
        heartbeat_period: Duration::from_millis(50),
        daemon_stale_after: Duration::from_millis(500),
    };
    // Constructed, not awaited: the point is that this call compiles.
    let future = serve(Arc::new(TestProvider::default()), options);
    drop(future);
}
