import numpy as np

from trc_localization import fake_gnss as fg


def test_fixed_noise_matches_real_receiver():
    noise = fg.FixedNoise(seed=1)
    x = np.array([noise.step(0.2) for _ in range(5 * 3600)])     # 5 Hz で 1 時間
    sd = x.std(axis=0)
    assert 0.010 < sd[0] < 0.016 and 0.010 < sd[1] < 0.016       # 水平 約 1.3 cm（実物 0.7〜1.6 cm）
    assert 0.018 < sd[2] < 0.028                                 # 上下 約 2.3 cm
    e = x[:, 0] - x[:, 0].mean()
    ac = [np.corrcoef(e[:-k], e[k:])[0, 1] for k in (5, 75, 300)]   # 1 秒・15 秒・60 秒あと
    assert ac[0] > 0.85                                          # 1 秒ではほとんど同じ（ゆっくりさまよう）
    assert 0.2 < ac[1] < 0.55                                    # 15 秒で 1/e 前後
    assert ac[2] < 0.2                                           # 1 分でほぼ入れ替わる
    d = np.diff(x[:, 0]).std() / np.sqrt(2)
    assert d < 0.006                                             # 1 回ごとの揺れは小さい（実物 0.2〜0.3 cm）


def test_reported_covariance():
    cov = fg.FixedNoise(seed=2).covariance()
    assert abs(cov[0] ** 0.5 - 0.025) < 1e-9 and abs(cov[8] ** 0.5 - 0.046) < 1e-9
