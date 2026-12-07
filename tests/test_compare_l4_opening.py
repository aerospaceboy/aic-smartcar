from tools.compare_l4_opening import comfort, longest_plateau, time_at_station


def test_plateau_uses_sample_times_and_excludes_returns_after_first_20():
    frames = [{"sim_t": t, "sdk_speed_mps": v}
              for t, v in [(0., 4.70), (.1, 4.78), (.15, 4.9), (.4, 4.78), (.7, 4.8),
                           (.77, 5.57), (.80, 4.78), (2., 4.78)]]
    assert longest_plateau(frames) == {"duration_s": .3, "start_s": .4, "end_s": .7, "frames": 2}
    assert longest_plateau(frames[:1])["frames"] == 0


def test_comfort_counts_both_signs_and_station_crossing_interpolates():
    samples = [{"raw_acceleration_mps2": a} for a in [5., -5., 5.01, -5.01]]
    assert comfort(samples)["over_5"] == 2
    assert time_at_station([{"s": 24., "sim_t": 7.}, {"s": 26., "sim_t": 7.4}], 25.) == 7.2
