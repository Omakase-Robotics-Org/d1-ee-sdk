//! The service names of a side's calibration, siblings of the side's
//! `end_effector.shm/1` services under the same base (`omakase/ee/a` by
//! default).

/// Suffix of the provider's report.
pub const REPORT: &str = "calibration";
/// Suffix of the daemon's requests.
pub const REQUEST: &str = "calibration_request";

/// The service `suffix` under `base`.
#[must_use]
pub fn service_name(base: &str, suffix: &str) -> String {
    format!("{base}/{suffix}")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_calibration_services_are_siblings_under_the_side_base() {
        assert_eq!(
            service_name("omakase/ee/a", REPORT),
            "omakase/ee/a/calibration"
        );
        assert_eq!(
            service_name("omakase/ee/b", REQUEST),
            "omakase/ee/b/calibration_request"
        );
    }
}
