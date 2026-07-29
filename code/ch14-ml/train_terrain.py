"""Train the terrain classifier with an honest split — Chapter 14.

Loads a CSV of features and labels produced by collect_data.py, splits it into
training and test sets *before* fitting anything, trains a random forest, and
reports accuracy and a confusion matrix on the held-out test set only. If no CSV
is present, a small synthetic 3-class dataset is generated so the script runs
standalone for demonstration. The fitted model is saved with joblib for the
deployment node.

Run:  python3 train_terrain.py [--csv terrain_data.csv] [--model terrain_rf.joblib]
Deps: numpy, scikit-learn, joblib  (see ../requirements.txt)
"""

import argparse
import os

import numpy as np
import joblib
from sklearn.ensemble import RandomForestClassifier
from sklearn.model_selection import train_test_split
from sklearn.metrics import accuracy_score, confusion_matrix

from features import TERRAIN_NAMES


def load_csv(csv_path: str):
    """Load a features+label CSV (skipping the header) into X, y arrays."""
    data = np.loadtxt(csv_path, delimiter=",", skiprows=1)
    X = data[:, :-1]
    y = data[:, -1].astype(int)
    return X, y


def make_synthetic_dataset(n_per_class: int = 200, seed: int = 0):
    """Generate a separable 3-class feature set standing in for real collection.

    Each terrain gets a distinct signature in (mean, std, dominant_freq) space:
    smooth is quiet and low-frequency, rough is loud and high-frequency, and
    slippery sits in between with a broad mid-band vibration. This is only a
    demonstration stand-in for driving the robot over real surfaces.
    """
    rng = np.random.default_rng(seed)
    centres = np.array([
        [0.2, 0.15, 3.0],    # smooth
        [0.5, 0.90, 22.0],   # rough
        [0.3, 0.45, 11.0],   # slippery
    ])
    spreads = np.array([
        [0.10, 0.05, 1.5],
        [0.15, 0.20, 4.0],
        [0.12, 0.12, 3.0],
    ])
    X_parts, y_parts = [], []
    for label, (centre, spread) in enumerate(zip(centres, spreads)):
        X_parts.append(rng.normal(centre, spread, size=(n_per_class, 3)))
        y_parts.append(np.full(n_per_class, label))
    return np.vstack(X_parts), np.concatenate(y_parts)


def main() -> None:
    parser = argparse.ArgumentParser(description="Train the terrain classifier.")
    parser.add_argument("--csv", default="terrain_data.csv")
    parser.add_argument("--model", default="terrain_rf.joblib")
    args = parser.parse_args()

    if os.path.exists(args.csv):
        X, y = load_csv(args.csv)
        print(f"Loaded {len(y)} windows from {args.csv}")
    else:
        X, y = make_synthetic_dataset()
        print(f"No {args.csv} found; using {len(y)} synthetic windows for demo")

    # Split before fitting so the test set stays untouched during training.
    X_train, X_test, y_train, y_test = train_test_split(
        X, y, test_size=0.25, random_state=0, stratify=y
    )

    clf = RandomForestClassifier(n_estimators=100, random_state=0)
    clf.fit(X_train, y_train)

    # The test set is touched exactly once, here, and never used to tune the model.
    y_pred = clf.predict(X_test)
    print("Test accuracy:", accuracy_score(y_test, y_pred))
    print("Confusion matrix (rows=true, cols=pred):")
    labels = sorted(np.unique(y))
    print("   labels:", [TERRAIN_NAMES[i] for i in labels])
    print(confusion_matrix(y_test, y_pred, labels=labels))

    joblib.dump(clf, args.model)
    print(f"\nsaved model to {args.model}")


if __name__ == "__main__":
    main()
