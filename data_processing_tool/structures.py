# In your core library (e.g., in a new file called structures.py)
from dataclasses import dataclass
from typing import List
import numpy as np

@dataclass
class GroundTruthObject:
    """A platform-agnostic representation of an object in the world."""
    object_id: int
    class_name: str  # e.g., 'Car', 'Pedestrian'
    
    # Pose and size in the WORLD coordinate frame
    position_world: np.ndarray  # (x, y, z)
    rotation_world: np.ndarray  # A quaternion (x, y, z, w) or rotation matrix
    dimensions: np.ndarray     # (length, width, height) in meters