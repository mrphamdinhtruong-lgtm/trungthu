# -*- coding: utf-8 -*-
"""Chế độ LÀN THẲNG: trụ thẳng hàng lệch 1 bên, robot đi thẳng (không quay đầu), dừng cạnh từng trụ."""
import math

import pytest

from robot.kinematics import MecanumKinematics
from robot.mission import Mission, St
from robot.simworld import SimLink, SimWorld

from conftest import make_cfg


def lane_cfg(**kw):
    base = dict(LANE_MODE=True, LANE_SIDE=1, LANE_OFFSET_M=0.40, LANE_STOP_X_M=-0.12,
                ROUTE=(1, 2, 3), ROUTE_LOOP=True)
    base.update(kw)
    return make_cfg(**base)


def run_lane(cfg, seconds=150.0, y0=0.0, spacing=1.2, station_range=1.8, pose=True, compass=True,
             dt=0.1, floor=True, seed=4, odom_gain=1.0):
    """odom_gain: encoder báo quãng đường = thật × odom_gain (bánh trượt/lún khi chở tải -> > 1)."""
    kin = MecanumKinematics.from_config(cfg)
    link = SimLink(cfg)
    y = -cfg.LANE_SIDE * cfg.LANE_OFFSET_M
    stations = {sid: (spacing * (i + 1), y) for i, sid in enumerate(cfg.ROUTE)}
    world = SimWorld(cfg, kin, stations=stations, seed=seed, station_range=station_range)
    world.y = y0
    m = Mission(cfg)
    t = 0.0
    m.update(t, [])
    m.start()
    arrivals, max_th, states = [], 0.0, []
    while t < seconds and m.state != St.DONE:
        out = m.update(t, world.detections(), world.yaw_deg if compass else None, {},
                       free=world.free_space() if floor else None,
                       pose=(world.x * odom_gain, world.y * odom_gain, world.th) if pose else None)
        if out.beep == "arrive":
            arrivals.append((out.station, world.x, world.y))
        states.append(out.state)
        if out.drive:
            link.send_wheels(kin.inverse(out.vx, out.vy, out.wz))
        else:
            link.stop()
        for _ in range(5):
            link.step(dt / 5)
            world.step(dt / 5, link.telemetry.rpm)
        max_th = max(max_th, abs(math.degrees(world.th)))
        t += dt
    return arrivals, m, world, max_th, states, stations


def check_arrivals(arrivals, stations, cfg, tol_x=0.10, tol_y=0.08):
    assert [a[0] for a in arrivals] == list(cfg.ROUTE)
    for sid, x, y in arrivals:
        px, py = stations[sid]
        # dừng khi trụ ở sau camera LANE_STOP_X_M -> camera (tâm robot trong mô phỏng) vượt trụ 0,12 m
        assert abs(x - (px - cfg.LANE_STOP_X_M)) < tol_x, (sid, x, px)
        # trụ cách đường giữa robot LANE_OFFSET_M về bên phải
        assert abs((y - py) - cfg.LANE_OFFSET_M * cfg.LANE_SIDE) < tol_y, (sid, y, py)


def test_lane_stops_beside_each_pillar_without_turning():
    cfg = lane_cfg()
    arrivals, m, world, max_th, states, stations = run_lane(cfg)
    check_arrivals(arrivals, stations, cfg)
    assert m.state == St.DONE                    # làn thẳng: hết trạm cuối thì dừng, không quay vòng
    assert max_th < 5.0                          # không quay đầu
    assert St.OBSTACLE not in states             # trụ đi ngang qua không bị coi là vật cản


def test_lane_corrects_lateral_offset():
    cfg = lane_cfg()
    arrivals, m, world, max_th, states, stations = run_lane(cfg, y0=0.15)   # đặt robot lệch 15 cm
    check_arrivals(arrivals, stations, cfg)


def test_lane_left_side_without_compass_or_odometry():
    """Trụ bên TRÁI, không la bàn, không odometry (quãng đường tính theo lệnh) – vẫn dừng đúng."""
    cfg = lane_cfg(LANE_SIDE=-1)
    arrivals, m, world, max_th, states, stations = run_lane(cfg, pose=False, compass=False)
    check_arrivals(arrivals, stations, cfg, tol_x=0.15)


def test_lane_waits_at_each_station():
    cfg = lane_cfg()
    arrivals, m, world, max_th, states, stations = run_lane(cfg)
    waits = sum(1 for s in states if s == St.WAIT)
    assert waits * 0.1 >= 3 * cfg.STATIONS[1]["wait_s"] - 1.0


def test_lane_search_creeps_then_holds():
    """Không thấy trụ: bò thẳng tối đa LANE_SEARCH_MAX_M rồi đứng yên, hết giờ -> KHÔNG TÌM THẤY."""
    cfg = lane_cfg(LANE_SEARCH_MAX_M=0.5, SEARCH_TIMEOUT_S=20.0)
    m = Mission(cfg)
    m.update(0.0, [])
    m.start()
    assert m.state == St.SEARCH
    x, t, dt = 0.0, 0.0, 0.1
    vx_seen = []
    while t < 25.0 and m.state == St.SEARCH:
        t += dt
        out = m.update(t, [], None, {}, pose=(x, 0.0, 0.0))
        vx_seen.append(out.vx)
        x += out.vx * dt
        assert out.wz == 0.0 and out.vy == 0.0
    assert 0.5 <= x < 0.6
    assert vx_seen[-1] == 0.0
    assert m.state == St.LOST


def test_lane_route_end_is_done_even_with_loop():
    cfg = lane_cfg(ROUTE=(1,))
    arrivals, m, *_ = run_lane(cfg, seconds=60.0)
    assert [a[0] for a in arrivals] == [1]
    assert m.state == St.DONE


def test_apply_lane_cli():
    import main
    cfg = make_cfg()
    msg = main.apply_lane(cfg, "trai", 0.35)
    assert cfg.LANE_MODE is True and cfg.LANE_SIDE == -1 and cfg.LANE_OFFSET_M == 0.35
    assert "TRÁI" in msg
    with pytest.raises(SystemExit):
        main.apply_lane(make_cfg(), None, 1.5)
    c = make_cfg()
    assert "sau camera 20 cm" in main.apply_lane(c, None, None, 0.20) and c.LANE_STOP_X_M == pytest.approx(-0.20)
    with pytest.raises(SystemExit):
        main.apply_lane(make_cfg(), None, None, 0.9)


def test_speed_scale_slows_lane_search():
    import main
    cfg = make_cfg()
    main.apply_speed_scale(cfg, 0.6)
    assert cfg.LANE_SEARCH_V == pytest.approx(max(0.08 * 0.6, cfg.V_APPROACH_MIN))


def test_lane_ignores_far_misdetection_of_same_class():
    """Trụ sau bị nhận nhầm thành trạm đích (khung nhỏ hơn, tin cậy cao hơn) -> vẫn bám trụ gần."""
    from robot.common import Detection
    cfg = lane_cfg()
    m = Mission(cfg)
    m.update(0.0, [])
    m.start()
    near = Detection("tram_1", 0.40, 0.70, 0.45, 0.74, 0.55)
    far = Detection("tram_1", 0.90, 0.60, 0.48, 0.62, 0.52)
    for k in range(5):
        m.update(0.1 * (k + 1), [near, far], None, {}, pose=(0.0, 0.0, 0.0))
    assert m.state == St.APPROACH
    assert m._target_det([near, far]) is near
    expect = m.distance_from_det(near) - cfg.LANE_STOP_X_M
    assert m._lane_remaining == pytest.approx(expect, abs=0.01)
    # khung lạc (trụ xa 3 m) sau khi đã ước lượng -> bị loại, không kéo điểm dừng ra xa
    m.update(1.0, [Detection("tram_1", 0.9, 0.60, 0.49, 0.605, 0.51)], None, {}, pose=(0.0, 0.0, 0.0))
    assert m._lane_remaining == pytest.approx(expect, abs=0.01)


def test_frame_blocked_detects_covered_camera():
    import numpy as np
    from robot.floor import frame_blocked
    rng = np.random.default_rng(0)
    dark = np.full((480, 640, 3), 6, np.uint8)                      # tay che ống kính
    flat = np.full((480, 640, 3), 180, np.uint8)                    # tường trắng áp sát
    scene = rng.integers(0, 255, (480, 640, 3), dtype=np.uint8)     # cảnh bình thường
    assert frame_blocked(dark, 12.0, 15.0)[0]
    assert frame_blocked(flat, 12.0, 15.0)[0]
    assert not frame_blocked(scene, 12.0, 15.0)[0]
    assert not frame_blocked(None, 12.0, 15.0)[0]


def test_lane_stops_while_camera_blocked_then_resumes():
    cfg = lane_cfg()
    m = Mission(cfg)
    m.update(0.0, [])
    m.start()
    t, x = 0.0, 0.0
    for _ in range(5):                                   # đang bò thẳng tìm trụ
        t += 0.25
        out = m.update(t, [], None, {}, pose=(x, 0.0, 0.0))
    assert m.state == St.SEARCH and out.vx > 0
    for _ in range(3):                                   # che camera
        t += 0.25
        out = m.update(t, [], None, {}, pose=(x, 0.0, 0.0), cam_blocked=True)
    assert m.state == St.OBSTACLE and out.vx == 0.0 and not out.drive
    assert "Camera bị che" in out.subtitle
    t_free = t
    while t - t_free < cfg.OBST_CLEAR_S + 0.6:          # bỏ tay ra -> chạy tiếp sau OBST_CLEAR_S
        t += 0.25
        out = m.update(t, [], None, {}, pose=(x, 0.0, 0.0))
    assert m.state == St.SEARCH and out.vx > 0
