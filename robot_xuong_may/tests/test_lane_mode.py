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
             dt=0.1, floor=True, seed=4, odom_gain=1.0, relabel=None, flicker=None, conf=None, first=None,
             mission_cfg=None, h_noise=0.0):
    """odom_gain: encoder báo quãng đường = thật × odom_gain (bánh trượt/lún khi chở tải -> > 1).
    relabel: mô hình đọc nhầm mọi số thành lớp này; flicker: tỉ lệ khung không nhận ra; conf: độ tin cậy cố định;
    first: vị trí trụ đầu (mặc định = spacing). mission_cfg: cấu hình robot dùng (vd cỡ biển hiệu chỉnh SAI) khác
    thế giới thật; h_noise: khung nhận diện rung ngẫu nhiên ±h_noise (tỉ lệ)."""
    import random
    rnd = random.Random(seed)
    from robot.common import Detection
    kin = MecanumKinematics.from_config(cfg)
    link = SimLink(cfg)
    y = -cfg.LANE_SIDE * cfg.LANE_OFFSET_M
    x1 = spacing if first is None else first
    stations = {sid: (x1 + spacing * i, y) for i, sid in enumerate(cfg.ROUTE)}
    world = SimWorld(cfg, kin, stations=stations, seed=seed, station_range=station_range)
    world.y = y0
    if flicker is not None:
        world.flicker = flicker

    def seen():
        ds = world.detections()
        if relabel is not None or conf is not None:
            ds = [Detection(relabel or d.cls, d.conf if conf is None else conf, d.x1, d.y1, d.x2, d.y2) for d in ds]
        if h_noise:
            out = []
            for d in ds:
                k = 1.0 + rnd.uniform(-h_noise, h_noise)
                cy, hh = (d.y1 + d.y2) / 2, (d.y2 - d.y1) * k / 2
                out.append(Detection(d.cls, d.conf, d.x1, max(0.0, cy - hh), d.x2, min(1.0, cy + hh)))
            ds = out
        return ds
    m = Mission(mission_cfg or cfg)
    t = 0.0
    m.update(t, [])
    m.start()
    arrivals, max_th, states = [], 0.0, []
    while t < seconds and m.state != St.DONE:
        out = m.update(t, seen(), world.yaw_deg if compass else None, {},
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
    cfg = lane_cfg(LANE_STRAFE=True)                 # tùy chọn: căn ngang theo camera (mặc định tắt trên robot thật)
    arrivals, m, world, max_th, states, stations = run_lane(cfg, y0=0.15, first=1.8)   # đặt robot lệch 15 cm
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


def test_lane_stops_even_when_model_reads_wrong_digit():
    """Camera robot đọc nhầm mọi số thành 3, tin cậy chỉ 0,25 -> vẫn dừng đúng từng trụ theo thứ tự."""
    cfg = lane_cfg()
    arrivals, m, *_, stations = run_lane(cfg, relabel="tram_3", conf=0.25)
    check_arrivals(arrivals, stations, cfg)


def test_lane_confirms_with_flickering_detection():
    """Nhận diện chập chờn (mất 1/2 số khung) -> vẫn xác nhận được trụ, không chạy quá."""
    cfg = lane_cfg()
    arrivals, m, *_, stations = run_lane(cfg, flicker=0.5, seed=7)
    check_arrivals(arrivals, stations, cfg, tol_x=0.12)


def test_lane_plan_stops_at_each_station_with_blind_camera():
    """Có khoảng cách đo bằng thước, camera KHÔNG nhận ra trụ nào -> vẫn dừng đúng 3 trụ (encoder)."""
    cfg = lane_cfg(LANE_PLAN_M=(1.5, 1.2, 1.2))
    arrivals, m, *_, stations = run_lane(cfg, station_range=0.0, first=1.5)
    check_arrivals(arrivals, stations, cfg)
    assert m.state == St.DONE


def test_lane_plan_corrected_by_camera_within_limit():
    """Đặt robot sai vạch xuất phát 25 cm (số đo thước 1,25 m, thật 1,5 m): camera sửa bớt sai số."""
    cfg = lane_cfg(LANE_PLAN_M=(1.25, 1.2, 1.2))
    arrivals, m, *_, stations = run_lane(cfg, first=1.5)
    assert [a[0] for a in arrivals] == [1, 2, 3]
    err1 = arrivals[0][1] - (stations[1][0] - cfg.LANE_STOP_X_M)
    assert -0.25 + cfg.LANE_VISION_CORR_M - 0.04 < err1 < 0.0      # sửa được ~15 cm trong 25 cm
    for sid, x, _ in arrivals[1:]:                                   # trụ sau: camera kéo về đúng
        assert abs(x - (stations[sid][0] - cfg.LANE_STOP_X_M)) < 0.12


def test_lane_plan_ignores_next_pillar_and_false_boxes():
    """Đang tới trụ 1 (đo 1,5 m): khung của trụ 2 (xa 2,7 m) hay vật lạ không được kéo điểm dừng."""
    from robot.common import Detection
    cfg = lane_cfg(LANE_PLAN_M=(1.5, 1.2, 1.2))
    m = Mission(cfg)
    m.update(0.0, [])
    m.start()
    f = m.f_norm * cfg.STATIONS[2]["marker_h_m"]
    far = Detection("tram_2", 0.9, 0.60, 0.5 - f / 2.7 / 2, 0.62, 0.5 + f / 2.7 / 2)    # trụ 2 ở 2,7 m
    assert m._lane_target([far]) is None
    near = Detection("tram_3", 0.3, 0.70, 0.5 - f / 1.5 / 2, 0.75, 0.5 + f / 1.5 / 2)   # trụ 1 đọc nhầm số 3
    assert m._lane_target([far, near]) is near


def test_parse_plan_accepts_common_typing():
    import main
    assert main.parse_plan("1.5,1.4,1.4", 3) == (1.5, 1.4, 1.4)
    assert main.parse_plan("1,5 1,4 1,4", 3) == (1.5, 1.4, 1.4)
    assert main.parse_plan("150;140;135", 3) == (1.5, 1.4, 1.35)
    for bad in ("1.5,1.4", "a,b,c", "0.1,1,1"):
        with pytest.raises(SystemExit):
            main.parse_plan(bad, 3)
    c = make_cfg(ROUTE=(1, 2, 3))
    msg = main.apply_lane(c, None, None, None, "1.5,1.4,1.4")
    assert c.LANE_PLAN_M == (1.5, 1.4, 1.4) and "camera→trụ 1 1.50 m" in msg


def test_lane_map_reports_robot_and_pillar_positions():
    """Bản đồ đường đi cho màn hình: trụ theo số đo thước, trụ đã qua / đang tới / đang dừng, quãng đã đi."""
    cfg = lane_cfg(LANE_PLAN_M=(1.5, 1.2, 1.2))
    m = Mission(cfg)
    out = m.update(0.0, [])
    assert [p["pos"] for p in out.lane_map["pillars"]] == pytest.approx([1.5, 2.7, 3.9])   # trước khi chạy
    arrivals, m, world, *_ = run_lane(cfg, first=1.5)
    lm = m.update(999.0, [], None, {}, pose=(world.x, world.y, world.th)).lane_map
    assert lm["done"] and [p["state"] for p in lm["pillars"]] == ["done"] * 3
    assert lm["s"] == pytest.approx(3.9 - cfg.LANE_STOP_X_M, abs=0.12)
    for p, real in zip(lm["pillars"], (1.5, 2.7, 3.9)):
        assert p["pos"] == pytest.approx(real, abs=0.12)


def test_display_draws_lane_map():
    import numpy as np
    from robot.display import Display
    from robot.mission import MissionOutput
    cfg = lane_cfg()
    d = Display(cfg, gui=False)
    lm = {"s": 2.1, "y": 0.02, "side": 1, "offset": 0.4, "stop_x": -0.12, "remaining": 0.9, "done": False,
          "pillars": [{"sid": 1, "pos": 1.5, "state": "done", "seen": False},
                      {"sid": 2, "pos": 2.9, "state": "target", "seen": True},
                      {"sid": 3, "pos": None, "state": "todo", "seen": False}]}
    out = MissionOutput(state=St.APPROACH, station=2, title="ĐANG DI CHUYỂN ĐẾN TRẠM 2", route=[1, 2, 3],
                        route_idx=1, lane_map=lm)
    img = d.compose(np.zeros((360, 640, 3), np.uint8), [], out, {})
    panel = img[:, int(img.shape[1] * 0.6):]
    robot_yellow = (np.abs(panel.astype(int) - np.array([79, 213, 255])).sum(axis=2) < 30).sum()
    assert robot_yellow > 50                                   # có vẽ robot (vàng) trên bản đồ
    out.lane_map = {"bad": 1}                                  # dữ liệu hỏng -> không làm dừng giao diện
    d.compose(np.zeros((360, 640, 3), np.uint8), [], out, {})



@pytest.mark.parametrize("scale", [4.0, 0.25, 1.8])
def test_lane_stops_right_even_with_wrong_marker_calibration(scale):
    """LỖI GẶP THẬT: hieu_chinh.json ghi cỡ biển sai (4,5 -> 18,1 cm) -> robot tưởng trụ xa, chạy vượt trụ.
    Đo khoảng cách bằng chuyển động (khung to dần theo quãng encoder) không phụ thuộc cỡ biển -> dừng đúng."""
    world_cfg = lane_cfg()
    robot_cfg = lane_cfg()
    for st in robot_cfg.STATIONS.values():
        st["marker_h_m"] *= scale
    arrivals, m, *_, stations = run_lane(world_cfg, first=1.8, spacing=1.4, mission_cfg=robot_cfg, h_noise=0.05,
                                         station_range=2.6)
    check_arrivals(arrivals, stations, world_cfg, tol_x=0.15, tol_y=0.12)



def test_lane_default_drives_straight_without_sideways_or_turning(monkeypatch):
    """Robot thật lắc trái/phải: mặc định làn thẳng CHỈ ĐI THẲNG – không đi ngang, không xoay theo encoder."""
    import robot.mission as M
    cmds = []
    orig = M.Mission.update

    def spy(self, *a, **k):
        out = orig(self, *a, **k)
        cmds.append((out.state, out.vx, out.vy, out.wz))
        return out
    monkeypatch.setattr(M.Mission, "update", spy)
    cfg = lane_cfg()
    assert cfg.LANE_STRAFE is False and cfg.LANE_HOLD_ODOM is False
    arrivals, m, *_, stations = run_lane(cfg, first=1.8, spacing=1.4, compass=False, floor=False)
    assert [a[0] for a in arrivals] == [1, 2, 3]
    moving = [c for c in cmds if c[0] in (M.St.SEARCH, M.St.APPROACH)]
    assert moving and max(abs(c[2]) for c in moving) == 0.0 and max(abs(c[3]) for c in moving) == 0.0


def test_lane_stops_for_obstacle_in_path_then_resumes():
    """Robot thật leo lên vật cản (đã tắt dò sàn). Mặc định tự chạy BẬT dò sàn: vật lạ (mô hình chưa học) nằm
    giữa làn -> DỪNG trước vật, dọn đi -> chạy tiếp đến trạm. Trụ trạm bên cạnh làn không bị coi là vật cản."""
    import random
    cfg = lane_cfg()
    kin = MecanumKinematics.from_config(cfg)
    link = SimLink(cfg)
    stations = {sid: (1.8 + 1.4 * i, -0.4) for i, sid in enumerate(cfg.ROUTE)}
    world = SimWorld(cfg, kin, stations=stations, seed=3, station_range=2.6)
    world.add_box(1.0, 0.0, r=0.12, h=0.15, cls="hop_giay")      # hộp giấy giữa đường (YOLO không biết)
    m = Mission(cfg)
    m.update(0.0, [])
    m.start()
    t, dt, rnd = 0.0, 0.25, random.Random(1)
    stop_x, removed_at, arrivals, min_gap = None, None, [], float("inf")
    while t < 120 and m.state != St.DONE and len(arrivals) < 1:
        dets = [d for d in world.detections() if d.cls != "hop_giay"]
        out = m.update(t, dets, None, {}, free=world.free_space(), pose=(world.x, world.y, world.th))
        if world.obstacles:
            min_gap = min(min_gap, 1.0 - 0.12 - world.x)
        if m.state == St.OBSTACLE and stop_x is None:
            stop_x = world.x
        if stop_x is not None and removed_at is None and t > 15:
            world.obstacles.clear()                              # người dọn vật cản
            removed_at = t
        if out.beep == "arrive":
            arrivals.append((out.station, world.x))
        if out.drive:
            link.send_wheels(kin.inverse(out.vx, out.vy, out.wz))
        else:
            link.stop()
        for _ in range(5):
            link.step(dt / 5)
            world.step(dt / 5, link.telemetry.rpm)
        t += dt + 0.0 * rnd.random()
    assert stop_x is not None, "không dừng trước vật cản"
    assert min_gap > 0.2, f"robot tới quá sát vật cản ({min_gap:.2f} m)"
    assert removed_at is not None and arrivals and arrivals[0][0] == 1, arrivals
    assert abs(arrivals[0][1] - (1.8 + 0.12)) < 0.2
