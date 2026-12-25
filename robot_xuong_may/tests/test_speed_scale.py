"""main.py --speed: giảm tốc độ tự hành, giữ tốc độ tối thiểu."""
import importlib
import types

import pytest


def _cfg():
    from robot import config
    c = types.SimpleNamespace(**{k: getattr(config, k) for k in dir(config) if k.isupper()})
    return c


def test_speed_scale_half():
    main = importlib.import_module("main")
    c = _cfg()
    v0, w0, wslow, vmin = c.V_APPROACH_MAX, c.W_SEARCH, c.W_SEARCH_SLOW, c.V_APPROACH_MIN
    changed = main.apply_speed_scale(c, 0.5)
    assert c.V_APPROACH_MAX == pytest.approx(max(v0 * 0.5, vmin + 0.02), abs=1e-3)
    assert c.W_SEARCH == pytest.approx(max(w0 * 0.5, wslow), abs=1e-3)
    assert c.W_SEARCH_SLOW == wslow and c.V_APPROACH_MIN == vmin      # tốc độ tối thiểu giữ nguyên
    assert c.W_MAX >= c.W_SEARCH and c.V_APPROACH_MAX > c.V_APPROACH_MIN
    assert "V_APPROACH_MAX" in changed


def test_speed_scale_range():
    main = importlib.import_module("main")
    with pytest.raises(SystemExit):
        main.apply_speed_scale(_cfg(), 0.1)
    assert main.apply_speed_scale(_cfg(), 1.0) == {}
