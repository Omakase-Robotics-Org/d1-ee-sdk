//! The service names of a side's lane, siblings of the side's
//! `end_effector.shm/1` services under the same base (`omakase/ee/a` by
//! default).

/// Suffix of the provider's offer.
pub const OFFER: &str = "lane_offer";
/// Suffix of the daemon's control.
pub const CONTROL: &str = "lane_control";
/// Suffix of the provider's echo.
pub const ECHO: &str = "lane_echo";

/// The service `suffix` under `base`.
#[must_use]
pub fn service_name(base: &str, suffix: &str) -> String {
    format!("{base}/{suffix}")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_lane_services_are_siblings_under_the_side_base() {
        assert_eq!(
            service_name("omakase/ee/a", OFFER),
            "omakase/ee/a/lane_offer"
        );
        assert_eq!(
            service_name("omakase/ee/b", CONTROL),
            "omakase/ee/b/lane_control"
        );
        assert_eq!(service_name("omakase/ee/b", ECHO), "omakase/ee/b/lane_echo");
    }
}
