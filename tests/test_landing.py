from types import SimpleNamespace as NS

from flight_console.landing import LandingMonitor


def flow_msg(rate=0.0, q=150, dt=0.016):
    return NS(quality=q, integration_time_us=int(dt * 1e6), integrated_x=rate * dt, integrated_y=0.0,
              integrated_xgyro=0.0, integrated_ygyro=0.0)


def run(mon, t0, t1, agl, rate=0.0, q=150, armed=True, landed="IN_AIR"):
    """Feed 10 Hz range + flow from t0 to t1; agl(t) gives the gear height; evaluate at 5 Hz."""
    t, res = t0, None
    mon.state(armed, landed)
    while t < t1:
        h = agl(t)
        mon.range(h, t)
        mon.flow(flow_msg(rate, q), h + 0.23, t)
        if round(t * 10) % 2 == 0:
            res = mon.evaluate(max(0.0, h), round(100 * q / 255), t)
        t = round(t + 0.1, 3)
    return res


def test_indoor_is_the_default_and_the_lidar_can_switch_it():
    env = {"v": None}
    m = LandingMonitor("auto", environment=lambda: env["v"])
    run(m, 0, 1, lambda t: 1.2)
    assert m.profile() == "indoor"
    env["v"] = "outdoor"; run(m, 1, 2, lambda t: 1.2)
    assert m.profile() == "outdoor"
    assert LandingMonitor("outdoor").profile() == "outdoor"


def test_gentle_landing_is_ok_and_summarised():
    m = LandingMonitor("indoor")
    r = run(m, 0, 9, lambda t: max(0.0, 1.4 - 0.2 * t))         # 0.2 m/s to the ground, no drift
    assert m.out == [] and r["state"] in ("OK", None)
    m.state(True, "ON_GROUND"); m.touchdown()
    assert len(m.out) == 1 and "landing summary (indoor)" in m.out[0][0] and "surface even" in m.out[0][0]


def test_fast_descent_near_the_ground_is_a_caution_logged_once():
    m = LandingMonitor("indoor")
    r = run(m, 0, 2.8, lambda t: 1.4 - 0.45 * t)                  # 0.45 m/s: fine above 0.5 m, not below
    assert r["state"] == "CAUTION" and "descending" in r["reasons"][0]
    assert [x for x in m.out if "descending" in x[0]] and len(m.out) == 1


def test_drift_low_down():
    m = LandingMonitor("indoor")
    r = run(m, 0, 2, lambda t: 0.4, rate=0.5)                     # 0.5 rad/s x 0.63 m = 0.31 m/s
    assert r["state"] == "CAUTION" and any("drifting" in x for x in r["reasons"]) and abs(r["speed"] - 0.32) < 0.02


def test_poor_texture_indoors_at_any_height_but_not_outdoors_up_high():
    m = LandingMonitor("indoor")
    r = run(m, 0, 2.5, lambda t: 2.5, q=40)                       # 16 %, above the 1.5 m landing zone
    assert r["active"] is False and any("poor texture" in x for x in r["reasons"])
    o = LandingMonitor("outdoor")
    r = run(o, 0, 2.5, lambda t: 3.5, q=40)
    assert r["reasons"] == []


def test_something_below_and_quiet_when_disarmed():
    m = LandingMonitor("indoor")
    r = run(m, 0, 2, lambda t: 0.8 if int(t * 10) % 5 else 0.6)    # 20 cm jumps
    assert any("uneven surface" in x for x in r["reasons"])
    q = LandingMonitor("indoor")
    r = run(q, 0, 2, lambda t: 0.3 - 0.5 * t, armed=False)
    assert r["state"] is None and q.out == []
