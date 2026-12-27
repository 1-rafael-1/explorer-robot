//! Host-side tests for the pure floor-drop event response policy.

use rangefinder::floor_drop_response;

#[test]
fn a_detected_edge_always_brakes() {
    for live in [false, true] {
        let response = floor_drop_response(true, live);
        assert!(response.brake, "edge=true live={live}");
    }
}

#[test]
fn a_clear_edge_brakes_only_while_the_live_flag_is_set() {
    assert!(!floor_drop_response(false, false).brake);
    assert!(floor_drop_response(false, true).brake);
}

#[test]
fn the_indicator_tracks_the_live_flag() {
    assert!(floor_drop_response(true, true).indicator);
    assert!(!floor_drop_response(true, false).indicator);
    assert!(floor_drop_response(false, true).indicator);
    assert!(!floor_drop_response(false, false).indicator);
}

#[test]
fn the_complete_truth_table_matches_the_policy() {
    for edge in [false, true] {
        for live in [false, true] {
            let response = floor_drop_response(edge, live);
            assert_eq!(response.brake, edge || live, "edge={edge} live={live}");
            assert_eq!(response.indicator, live, "edge={edge} live={live}");
        }
    }
}
