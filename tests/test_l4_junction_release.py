from aic.l4_follow_survey import L4_SETTLEMENT_RESEARCH, _junction_for_mode


def test_full_settlement_uses_a_crossing_controller_at_the_junction():
    junction = _junction_for_mode(L4_SETTLEMENT_RESEARCH)
    assert junction.front_stop_buffer_m == 1.0
    assert hasattr(junction, "receive_camera")
