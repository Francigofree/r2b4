"""Person compatibility imports; the shared object owner lives in perception."""
from .object_localization import (
    ObjectLocalizer as PersonTracker, ObjectImageObservation as PersonImageObservation, TrackingPose,
    TrackingPoseHistory, TrackingScan, image_observation_from_vision,
    validate_tracker_config,
)
