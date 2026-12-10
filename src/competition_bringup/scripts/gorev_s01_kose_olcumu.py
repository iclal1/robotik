#!/usr/bin/env python3
"""gorev_s01_kose_olcumu: gorev_s00_geri_once_kurtarma + two narrow fixes from the 5 Dec trial.

Trial result (gorev_s00_geri_once_kurtarma): GREEN delivered and RGB-verified in 36 s, then
    Mission stopped: red V10 fresh RGB position unavailable:
    No repeatable RGB location at standoff
At the red corner standoff the cube is ~0.5 m ahead and fills/clips the
camera image, so the three-frame stationary RGB fix fails and the whole
mission ended with 1/3 (red never pushed, blue never attempted).

Fix 1 (only RED/BLUE, only segment 1, i.e. a cube that has not been touched):
    if the stationary RGB fix fails, take one second view after a short
    guarded reverse (existing V3 back_off, live guards unchanged); if that also
    fails, use the cube's stored map position (it has not moved since the
    start) instead of stopping. The V10 pre-push alignment check and every
    live LiDAR/RGB/map guard still apply unchanged.
Fix 2: a MissionStop on one cube no longer ends the run; the cube is skipped
    and the next one is attempted. Emergency stop, clock/480 s limit and
    startup/sensor failures still stop everything.

Nothing in gorev_s00_geri_once_kurtarma.py or the V3..V16 chain is modified.
"""
import rclpy

from kup_itici_t03_temel_gorev import ContactLost, MissionStop, ROUTES
from gorev_s00_geri_once_kurtarma import CubePusher as ICPusher

FATAL = ('Emergency stop', 'Simulation clock', 'arena limit', 'timed task expired', 'clock reset',
         'Startup timed out', 'Missing or stale')


class CubePusher(ICPusher):
    def __init__(self):
        super().__init__()
        self.skipped = []
        self.announce('gorev_s01_kose_olcumu: untouched RED/BLUE use stored position if close-range RGB is '
                      'clipped; a failed cube is skipped instead of ending the mission')

    # ---- Fix 1 -------------------------------------------------------
    def _v10_stationary_rgb(self, expected):
        try:
            return super()._v10_stationary_rgb(expected)
        except MissionStop as exc:
            untouched = (self.color in ('red', 'blue')
                         and getattr(self, 'seg_index', 0) == 1
                         and self.color not in self.delivered)
            if not untouched:
                raise
            self.announce(f'IC1 {self.color}: close-range RGB failed ({exc}); '
                          'second view after a short guarded reverse')
        try:
            self.back_off(.09)
            self.phase = 'RGB verification'
            self.band_enabled = True
            try:
                return self.measure_cube(expected, window=2.0)
            finally:
                self.band_enabled = False
                self.band = None
        except (ContactLost, MissionStop) as exc:
            if any(k in str(exc) for k in FATAL):
                raise
            self.announce(f'IC1 {self.color}: still no repeatable RGB ({exc}); cube untouched '
                          f'since start, using stored position {tuple(round(v, 3) for v in expected)}')
            return tuple(expected), 0.03

    # ---- Fix 2 -------------------------------------------------------
    def run(self):
        try:
            self.wait_ready()
            self.mission_start = self.sim
            for self.color, (_, _, route) in ROUTES.items():
                try:
                    for index, args in enumerate(route, 1):
                        self.segment_label = f'{self.color}/{index}'
                        self.phase = 'staging'
                        self.sample_timing()
                        self.segment(index, *args, last=index == len(route))
                        self.sample_timing()
                        self.report(self.segment_label + ' complete, mission total', self.total())
                except MissionStop as exc:
                    if any(k in str(exc) for k in FATAL):
                        raise
                    self.stop()
                    self.moving_cube = False
                    self.band_enabled = False
                    self.band = None
                    self.skipped.append(self.color)
                    self.announce(f'IC1 {self.color} skipped: {exc}; continuing with next cube')
            self.announce(f'{len(self.delivered)}/3 RGB delivery checks passed in '
                          f'{self.sim-self.mission_start:.1f} simulated seconds; '
                          f'skipped: {self.skipped or "none"}')
        finally:
            self.stop()
            self.sample_timing()
            for (segment, phase), stats in self.timing.items():
                self.report(f'{segment} {phase}', stats)
            self.report(f'mission total, {len(self.delivered)}/3 verified', self.total())


def main():
    rclpy.init()
    node = CubePusher()
    try:
        node.run()
    except MissionStop as exc:
        node.stop()
        node.announce('Mission stopped: '+str(exc))
        return 1
    except KeyboardInterrupt:
        return 130
    finally:
        node.nav_active = False
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
