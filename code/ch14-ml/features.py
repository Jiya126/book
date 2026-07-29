"""Feature extraction for the terrain classifier — companion code for Chapter 14.

Reduces a window of vertical-acceleration samples to a compact feature vector
(mean, standard deviation, dominant vibration frequency), exactly the summary
used throughout the chapter. A small helper stacks many windows into the feature
matrix expected by scikit-learn.

Run:  imported by collect_data.py, train_terrain.py, terrain_classifier_node.py
Deps: numpy  (see ../requirements.txt)
"""

from typing import Iterable, List

import numpy as np


def extract_features(accel_window: np.ndarray, dt: float) -> np.ndarray:
    """Summarize a window of vertical-acceleration samples into features.

    accel_window: 1-D array of vertical acceleration (m/s^2).
    dt: sampling interval in seconds.
    """
    mean = accel_window.mean()
    std = accel_window.std()
    # Dominant frequency via the magnitude spectrum of the FFT.
    spectrum = np.abs(np.fft.rfft(accel_window - mean))
    freqs = np.fft.rfftfreq(len(accel_window), d=dt)
    dominant_freq = freqs[np.argmax(spectrum)]
    return np.array([mean, std, dominant_freq])


def build_feature_matrix(windows: Iterable[np.ndarray], dt: float) -> np.ndarray:
    """Stack a sequence of acceleration windows into an (n_windows, 3) matrix."""
    rows: List[np.ndarray] = [extract_features(np.asarray(w), dt) for w in windows]
    return np.vstack(rows)


# Human-readable names for the integer labels used everywhere in this chapter.
TERRAIN_NAMES = ["smooth", "rough", "slippery"]
