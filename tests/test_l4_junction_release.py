from aic.l4_follow_survey import L4_SETTLEMENT_RESEARCH, _junction_for_mode
from aic.signal18_release import SignalRelease18Task, StraightCrossingWitness


def test_full_settlement_uses_a_crossing_controller_at_the_junction():
    junction = _junction_for_mode(L4_SETTLEMENT_RESEARCH)
    assert junction.front_stop_buffer_m == 1.0
    assert hasattr(junction, "receive_camera")


def test_scene18_reuses_uniform_lamp_registration_in_the_same_assembly():
    assert SignalRelease18Task.witness_type is StraightCrossingWitness
    assert StraightCrossingWitness()._lamp_centers((24, 30, 36)) == ((24, 30, 36), (25, 31, 37), (23, 29, 35))
