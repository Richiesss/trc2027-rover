from trc_localization import fake_vehicle as fv


def run(veh, v, w, seconds, dt=0.02):
    out = (0.0, 0.0)
    for _ in range(int(seconds / dt)):
        out = veh.step(v, w, dt)
    return out


def test_ideal_follows_command():
    veh = fv.Vehicle(fv.VehicleParams(model='ideal'))
    assert veh.step(0.4, 0.2, 0.02) == (0.4, 0.2)


def test_skid_lags_saturates_and_turns_less():
    p = fv.VehicleParams()
    veh = fv.Vehicle(p)
    v, _ = run(veh, 0.5, 0.0, 0.2)
    assert 0.0 < v < 0.3                          # すぐには速くならない
    v, w = run(veh, 0.5, 0.0, 3.0)
    assert abs(v - 0.5) < 0.01 and abs(w) < 1e-6
    # その場で回る：指令の 1 / turn_ratio しか回らない
    v, w = run(fv.Vehicle(p), 0.0, 1.0, 3.0)
    assert abs(v) < 1e-6 and abs(w - 1.0 / p.turn_ratio) < 0.02
    # 速く走りながら急に曲がる：外側の車輪が頭打ち → 両方縮める（前進も遅くなる）
    v, w = run(fv.Vehicle(p), 0.6, 1.5, 3.0)
    assert v < 0.6 and max(abs(v - w * p.turn_ratio * p.track / 2), abs(v + w * p.turn_ratio * p.track / 2)) \
        <= p.max_wheel_speed + 1e-6
