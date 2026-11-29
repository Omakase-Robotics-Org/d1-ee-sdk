//! The service name of a side's link report.
//!
//! The report is a sibling of the side's `end_effector.shm/1` services,
//! under the same base (`omakase/ee/a` by default). The base is checked by
//! whoever binds the side (`d1fw_ee_shm_contract::names::ServiceNames`);
//! iceoryx2 refuses a name it cannot carry when the service is opened.

/// Suffix of the provider's link-report topic.
pub const LINK: &str = "link";

/// The link-report service under `base`: `<base>/link`.
#[must_use]
pub fn service_name(base: &str) -> String {
    format!("{base}/{LINK}")
}

#[cfg(test)]
mod tests {
    use super::service_name;

    #[test]
    fn the_report_is_a_sibling_under_the_side_base() {
        assert_eq!(service_name("omakase/ee/a"), "omakase/ee/a/link");
    }
}
