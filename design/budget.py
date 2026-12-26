"""Calculates the numbers the design depends on. Exits with an error when one of them does not hold.

Run: python design/budget.py
"""
import sys
from math import atan, cos, degrees, pi, radians, sin, sqrt, tan
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from sky_route_sim.config import AIR, G, limits, vehicle  # noqa: E402

v, lim = vehicle(), limits()
weight = v.mass_kg * G


def braking(tilt_deg):
    return G * tan(radians(tilt_deg))


def stop_distance(speed, tilt_deg, margin):
    return speed * lim.reaction_s + speed ** 2 / (2 * braking(tilt_deg)) + margin


def safe_speed(sensor_range):
    a, t = braking(lim.tilt_deg), lim.reaction_s
    room = max(0.0, sensor_range - lim.clearance_m)
    return a * (-t + sqrt(t * t + 2 * room / a))


def drag(airspeed):
    return 0.5 * AIR * v.drag_area_m2 * airspeed ** 2


def tilt_for(airspeed):
    return degrees(atan(drag(airspeed) / weight))


def used_by_slack(usable):
    """Metres of the clearance that disappear when the drone is as much too fast as the tests allow."""
    v0 = min(safe_speed(usable), lim.cruise_ms)
    return stop_distance(v0 * lim.speed_slack, lim.tilt_deg, 0) - stop_distance(v0, lim.tilt_deg, 0)


gap = 2 * v.arm_m * sin(pi / v.motors) - 2 * v.rotor_radius_m
stop = stop_distance(lim.cruise_ms, lim.tilt_deg, lim.clearance_m)
stop_surge = stop_distance(lim.cruise_ms + lim.wind_surge_ms, lim.tilt_deg, lim.clearance_m)
stop_emergency = stop_distance(lim.cruise_ms, lim.emergency_tilt_deg, 0)
headwind_tilt = tilt_for(lim.cruise_ms + lim.wind_limit_ms)
disc = v.motors * pi * v.rotor_radius_m ** 2
hover_w = weight ** 1.5 / sqrt(2 * AIR * disc) / v.propulsion_efficiency
flight_min = v.battery_wh * (1 - lim.battery_rtl) / hover_w * 60
longest = 2 * 2 * lim.waypoint_m * sqrt(2) / lim.cruise_ms / 60
chute_area = 2 * weight / (AIR * v.parachute_descent_ms ** 2)
fall_s = v.parachute_delay_s + v.parachute_inflate_s
chute_loss = 0.5 * G * fall_s ** 2 + 2 * v.parachute_descent_ms
fall_time, fall_speed = sqrt(2 * lim.altitude_m / G), sqrt(2 * lim.altitude_m * G)

print("CALCULATED from config/octocopter.json and config/limits.json")
print(f"  weight                                   {weight:6.1f} N")
print(f"  gap between two neighbouring rotors      {gap * 1000:6.0f} mm")
print(f"  stop from {lim.cruise_ms:.0f} m/s, with {lim.clearance_m:.0f} m to spare      {stop:6.1f} m")
print(f"  same, pushed by a {lim.wind_surge_ms:.0f} m/s gust            {stop_surge:6.1f} m")
print(f"  emergency stop at {lim.emergency_tilt_deg:.0f} degrees, nothing spare {stop_emergency:4.1f} m")
for r in (40, 20, 12, 8):
    print(f"  safe speed when the sensor sees {r:2d} m      {min(safe_speed(r), lim.cruise_ms):6.1f} m/s")
print(f"  tilt to cruise into a {lim.wind_limit_ms:.0f} m/s wind         {headwind_tilt:6.1f} degrees")
print(f"  tilt to hover in a 13 m/s gust           {tilt_for(13):6.1f} degrees")
print(f"  hover power                              {hover_w:6.0f} W")
print(f"  flight time before the battery reserve   {flight_min:6.1f} min")
print(f"  longest there-and-back flight            {longest:6.1f} min")
print(f"  parachute area times drag                {chute_area:6.2f} m2")
print(f"  height lost while the parachute opens    {chute_loss:6.1f} m")
print(f"  fall from {lim.altitude_m:.0f} m without a parachute: {fall_time:.1f} s, {fall_speed:.0f} m/s")

print(f"  clearance used up by {lim.speed_slack - 1:.0%} too much speed      {used_by_slack(12):6.1f} m in fog, {used_by_slack(40):.1f} m in clear air")

checks = {
    "flying as much too fast as the tests allow still leaves a metre": lim.clearance_m - max(used_by_slack(12), used_by_slack(40)) >= 1,
    "rotors do not touch (20 mm or more)": gap >= 0.02,
    "the sensor sees further than the drone needs to stop, gust included": lim.sensor_range_m > stop_surge,
    "the tilt limit is enough for the strongest allowed headwind": headwind_tilt < lim.tilt_deg,
    "an emergency tilt still carries the weight": v.thrust_to_weight * cos(radians(lim.emergency_tilt_deg)) > 1.2,
    "battery lasts twice the longest flight": flight_min > 2 * longest,
    "the parachute opens well above the ground": lim.altitude_m > 2 * chute_loss,
    "waypoints stay further from the fence than the drone needs to stop": lim.fence_m - lim.waypoint_m > stop,
    "routes keep more distance than position and path errors together": lim.route_clearance_m > lim.position_error_m + lim.path_error_m + v.arm_m + v.rotor_radius_m,
    "missing heartbeats are noticed before the fence margin is used up": lim.heartbeat_timeout_s * lim.cruise_ms < lim.fence_m - lim.waypoint_m,
}
if __name__ == "__main__":
    print()
    for name, ok in checks.items():
        print("OK  " if ok else "FAIL", name)
    raise SystemExit(not all(checks.values()))
