#!/usr/bin/env python3
"""gorev_s11_ilerlemesiz_itme: gorev_s07_teslim_edilen_kup_filtresi + two fixes from the 6 Dec repeat trials of gorev_s04_hizli_nav2.

gorev_s04_hizli_nav2 (main, 191.3 s / 215.0 s on 5 Dec) was repeated on 6 Dec:
- 14:40 run, 2/3: BLUE segment 2 push stopped after 0.57 s ('V16 chassis left
  original continuous push corridor'). The cube had not moved
  (recent=-0.023 m, remaining=2.149 m). V13 treats "no measured progress" as
  final and raises 'endpoint unconfirmed' on the FIRST attempt, so blue was
  skipped although three in-segment attempts were still available.
- 14:55 run, 2/3: RED corner pre-push check measured side=-0.043 m against the
  0.038 m limit -> red skipped untouched; the red cube then stayed in the
  start corner and cost blue ~45 s of Nav2 recovery.

What this version uses / changes (speeds identical to gorev_s04_hizli_nav2):
1. gorev_s06_kose_yeniden_deneme/7 (already in the chain, 3/3 in 204.4 s on 5 Dec): corner
   pre-push tolerance 5.0 cm + one restaging around the MEASURED cube centre,
   delivered cubes ignored by the camera guard, persistent hold -> one retry.
   This covers the 14:55 red failure.
2. NEW: after a stopped push (ContactLost) in which the cube did not move, the
   segment rejoins from the measured cube position instead of being skipped:
   up to ONE no-progress rejoin per segment, only while the cube is still
   inside the original route corridor (cross and heading limits unchanged).
   This covers the 14:40 blue failure.
3. iclalversion10's fix, carried over: while staging/turning for segment >= 2,
   an unresolved (clipped) camera outline of the CURRENT cube is ignored when
   the robot is >= 0.30 m from its stored centre (seen at blue seg 3 in the
   v7, v8 and v9 logs). The cube stays guarded through its stored centre,
   LiDAR and the map.

Every live LiDAR / RGB / map guard and the 480 s limit are unchanged.
"""
import math

import rclpy

import kup_itici_t13_olculen_kupe_devam as v13
from kup_itici_t03_temel_gorev import ContactLost, MissionStop
from gorev_s07_teslim_edilen_kup_filtresi import CubePusher as IC7Pusher

OWN_CLIPPED_MIN_DIST_M = 0.30
NO_PROGRESS_REJOINS = 1
_ORIG_MIN_PROGRESS = v13.MIN_MEASURED_PROGRESS_M


class CubePusher(IC7Pusher):
    def __init__(self):
        super().__init__()
        self._ic11_partial_no_progress = 0
        self._ic11_last_partial = False
        self.announce('gorev_s11_ilerlemesiz_itme: gorev_s07_teslim_edilen_kup_filtresi + one no-progress rejoin per segment after a '
                      'stopped push + own-cube clipped outline ignored while staging (seg >= 2)')

    # ---- Fix 2: one rejoin when a stopped push left the cube where it was ----
    def segment(self, index, P, Q, dapp, waypoints, mode, last):
        self._ic11_partial_no_progress = 0
        self._ic11_last_partial = False
        try:
            return super().segment(index, P, Q, dapp, waypoints, mode, last)
        finally:
            v13.MIN_MEASURED_PROGRESS_M = _ORIG_MIN_PROGRESS

    def align_push(self, center, goal, lead, via=()):
        # V13 calls align_push once per in-segment attempt. Before each attempt
        # the progress rule is the original one again.
        v13.MIN_MEASURED_PROGRESS_M = _ORIG_MIN_PROGRESS
        self._ic11_last_partial = False
        try:
            return super().align_push(center, goal, lead, via)
        except ContactLost:
            if (self.color in ('red', 'blue') and getattr(self, '_v13_segment_active', False)
                    and self._ic11_partial_no_progress < NO_PROGRESS_REJOINS):
                # V13 now backs off, re-measures the cube and tests progress.
                # For this one stopped push, "no progress" alone is not final;
                # the corridor (cross / heading) checks still are.
                self._ic11_partial_no_progress += 1
                self._ic11_last_partial = True
                v13.MIN_MEASURED_PROGRESS_M = -math.inf
                self.announce(f'IC11 {self.color}/{getattr(self, "seg_index", "?")}: stopped push; '
                              'if the cube did not move, one rejoin from its measured position '
                              'instead of skipping')
            raise

    # ---- Fix 3: iclalversion10's own-cube clipped outline rule ----
    def blocking_obstacle(self, pose, v, w, contact):
        result = super().blocking_obstacle(pose, v, w, contact)
        if not (result and result.startswith(f'unresolved {self.color} RGB')):
            return result
        center = self.centers.get(self.color)
        if (self.color == 'green' or contact or center is None
                or getattr(self, 'seg_index', 0) < 2
                or getattr(self, 'phase', '') not in ('staging', 'turn')
                or math.dist(pose[:2], center[:2]) < OWN_CLIPPED_MIN_DIST_M):
            return result
        saved = self.camera
        self.camera = dict(saved)
        self.camera['detections'] = [d for d in saved.get('detections', [])
                                     if not (d.get('color') == self.color and not d.get('valid'))]
        try:
            return super().blocking_obstacle(pose, v, w, contact)
        finally:
            self.camera = saved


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
