"""Class-aware box tracking using OpenCV Kalman and SciPy global assignment.

Coordinates belong to the caller's stable image/angle plane. Time is original
measurement time in seconds, never callback count. Prediction preserves identity
only: callers must separately qualify any physical range/motion measurement.
"""
from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache
from collections import Counter
import math
import re

import numpy as np


@lru_cache(maxsize=1)
def prepare_tracking():
    """Load native providers before the service advertises command readiness."""
    import cv2
    from scipy.optimize import linear_sum_assignment
    return cv2, linear_sum_assignment


@dataclass(frozen=True, slots=True)
class ObjectObservation:
    label: str
    confidence: float
    # xmin, ymin, xmax, ymax in a stable coordinate plane (not necessarily pixels).
    box: tuple[float, float, float, float]
    clothing_color: str | None = None

    def __post_init__(self):
        if not isinstance(self.label, str) or not 0 < len(self.label) <= 64:
            raise ValueError("invalid object label")
        if not math.isfinite(self.confidence) or not 0 <= self.confidence <= 1:
            raise ValueError("invalid object confidence")
        if (len(self.box) != 4 or any(not math.isfinite(x) for x in self.box)
                or self.box[0] >= self.box[2] or self.box[1] >= self.box[3]):
            raise ValueError("invalid object box")


@dataclass(frozen=True, slots=True)
class ObjectTrack:
    object_id: str
    observation: ObjectObservation
    measurement_ns: int
    identity_until_ns: int
    observation_index: int


def _center(box):
    x0, y0, x1, y1 = box
    return np.array([(x0+x1)/2, (y0+y1)/2, x1-x0, y1-y0], dtype=np.float64)


def _box(state):
    x, y, w, h = state[:4, 0]
    w, h = max(w, 1e-6), max(h, 1e-6)
    return (x-w/2, y-h/2, x+w/2, y+h/2)


def box_iou(a, b):
    intersection = max(0., min(a[2], b[2])-max(a[0], b[0])) * max(
        0., min(a[3], b[3])-max(a[1], b[1]))
    union = (a[2]-a[0])*(a[3]-a[1])+(b[2]-b[0])*(b[3]-b[1])-intersection
    return intersection/union if union > 0 else 0.


class ObjectTracker:
    """One bounded identity owner, independent of LiDAR and behavior lifecycle."""
    def __init__(self, *, generation, retention_ns, max_objects=16,
                 high_confidence=.45, low_confidence=.2, recovery_age_ns=350_000_000):
        # Imports stay on this non-critical owner, never the Motion Core path.
        self._cv2, self._assign = prepare_tracking()
        if (type(retention_ns) is not int or retention_ns <= 0
                or type(max_objects) is not int or not 1 <= max_objects <= 16
                or not 0 <= low_confidence <= high_confidence <= 1
                or type(recovery_age_ns) is not int or not 0 < recovery_age_ns <= retention_ns):
            raise ValueError("invalid object tracking bounds")
        self.generation, self.retention_ns = generation, retention_ns
        self.max_objects = max_objects
        self.high_confidence, self.low_confidence = high_confidence, low_confidence
        self.recovery_age_ns = recovery_age_ns
        self.stats = Counter()
        self._states = {}
        self._next_id = 1
        self._last_ns = None

    def _new_filter(self, observation):
        k = self._cv2.KalmanFilter(8, 4, 0, self._cv2.CV_64F)
        k.measurementMatrix = np.eye(4, 8, dtype=np.float64)
        k.measurementNoiseCov = np.eye(4, dtype=np.float64)*.0025
        k.errorCovPost = np.diag([.01]*4+[1.]*4)
        k.statePost = np.r_[_center(observation.box), np.zeros(4)].reshape(8, 1)
        return k

    def update(self, observations, *, measurement_ns):
        if (type(measurement_ns) is not int or measurement_ns < 0
                or self._last_ns is not None and measurement_ns <= self._last_ns):
            raise ValueError("object measurement time must increase")
        if len(observations) > self.max_objects or any(
                not isinstance(o, ObjectObservation) for o in observations):
            raise ValueError("object observations exceed bound")
        self._states = {key:value for key,value in self._states.items()
            if measurement_ns <= value[0].identity_until_ns}
        dt = 0. if self._last_ns is None else (measurement_ns-self._last_ns)/1e9
        self._last_ns = measurement_ns
        states = list(self._states.values())
        predicted = []
        for track, k in states:
            k.transitionMatrix = np.eye(8, dtype=np.float64)
            k.transitionMatrix[:4, 4:] = np.eye(4)*dt
            # Continuous white acceleration model, actual measurement interval.
            q = np.block([[np.eye(4)*dt**3/3, np.eye(4)*dt**2/2],
                          [np.eye(4)*dt**2/2, np.eye(4)*dt]])*.1
            k.processNoiseCov = q
            predicted.append(_box(k.predict()))
        # Indistinguishable duplicate/crossing boxes do not choose an identity
        # by detector order. They are observation gaps, not new objects.
        high = {j for j,o in enumerate(observations) if o.confidence >= self.high_confidence}
        low = {j for j,o in enumerate(observations)
            if self.low_confidence <= o.confidence < self.high_confidence}
        ambiguous = {i for i,a in enumerate(observations) for j,b in enumerate(observations)
            if i != j and a.label == b.label and (i in high) == (j in high)
            and box_iou(a.box,b.box) > .8}
        low = {j for j in low if not any(observations[j].label == observations[h].label
            and box_iou(observations[j].box, observations[h].box) > .8 for h in high)}
        cost = np.full((len(states), len(observations)), 1e6)
        for i, ((track, _), box) in enumerate(zip(states,predicted)):
            for j, observed in enumerate(observations):
                if j in high and j not in ambiguous and track.observation.label == observed.label:
                    overlap = box_iou(box, observed.box)
                    if overlap >= .1:
                        cost[i,j] = 1-overlap
        matched, updated = set(), []
        matched_tracks = {i for i,((track,_),box) in enumerate(zip(states,predicted))
            if any(observations[j].label == track.observation.label
                and box_iou(box, observations[j].box) >= .1 for j in ambiguous & high)}
        self._match(cost, ambiguous, states, observations, measurement_ns,
            matched, matched_tracks, updated, "high_confidence_matches")
        # BYTE second association: only unmatched, recently observed tracks
        # may consume weak detections, with stricter overlap. Weak proposals
        # never start an identity or resurrect a long-lost track. High-score
        # ambiguity also cannot be resolved by a weak box.
        low_cost = np.full(cost.shape, 1e6)
        for i, ((track, _), box) in enumerate(zip(states,predicted)):
            if (i in matched_tracks or np.any(cost[i,:] < 1e6)
                    or measurement_ns-track.measurement_ns > self.recovery_age_ns):
                continue
            for j in low-ambiguous:
                observed = observations[j]
                if track.observation.label == observed.label:
                    overlap = box_iou(box, observed.box)
                    if overlap >= .5:
                        low_cost[i,j] = 1-overlap
        self._match(low_cost, ambiguous, states, observations, measurement_ns,
            matched, matched_tracks, updated, "low_confidence_matches")
        self.stats["unmatched_low_confidence"] += len(low-matched)
        for j, observed in enumerate(observations):
            if j not in high or j in matched or j in ambiguous or len(self._states) >= self.max_objects:
                continue
            # Model vocabulary is human text (e.g. "dining table"); the
            # physical track's wire identity must still be a bounded token.
            token = re.sub(r"[^A-Za-z0-9_.-]+", "-", observed.label).strip("-.") or "object"
            identifier = f"{token}-{self._next_id}:{self.generation}"
            self._next_id += 1
            track = ObjectTrack(identifier, observed, measurement_ns,
                measurement_ns+self.retention_ns, j)
            self._states[identifier] = (track,self._new_filter(observed))
            self.stats["created"] += 1
            updated.append(track)
        return tuple(updated)

    def _match(self, cost, ambiguous, states, observations, measurement_ns,
               matched, matched_tracks, updated, counter):
        # Exact ties are not evidence of which subject was seen.
        blocked_rows = set()
        for j in range(len(observations)):
            ranked = sorted(cost[:,j])
            if len(ranked)>1 and ranked[0] < 1e6 and ranked[1]-ranked[0] < .05:
                blocked_rows.update(i for i in range(len(states)) if cost[i,j] < 1e6)
                ambiguous.add(j)
                cost[:,j] = 1e6
        for i in range(len(states)):
            ranked = sorted(cost[i,:])
            if len(ranked)>1 and ranked[0] < 1e6 and ranked[1]-ranked[0] < .05:
                blocked_rows.add(i)
                ambiguous.update(j for j in range(len(observations))
                    if cost[i,j]-ranked[0] < .05)
        for j in ambiguous:
            cost[:,j] = 1e6
        # Keep ambiguous rows ineligible for weak recovery in this update.
        for i in blocked_rows:
            matched_tracks.add(i)
        if states and observations:
            rows, columns = self._assign(cost)
            for i,j in zip(rows, columns):
                if cost[i,j] >= 1e6:
                    continue
                previous, k = states[i]
                observed = observations[j]
                k.correct(_center(observed.box).reshape(4,1))
                track = ObjectTrack(previous.object_id, observed, measurement_ns,
                    measurement_ns+self.retention_ns, int(j))
                self._states[track.object_id] = (track,k)
                matched.add(j)
                matched_tracks.add(int(i))
                self.stats[counter] += 1
                updated.append(track)

    def tracks(self, now_ns):
        # Reading a snapshot neither advances the Kalman filter nor renews IDs.
        return tuple(value[0] for _,value in sorted(self._states.items())
            if now_ns <= value[0].identity_until_ns)
