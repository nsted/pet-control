"""Fresh-episode evaluation of the saved best contour policy (v2 inputs, corrected start): 2 x 36 episodes, seeds not used in the search. Mirrors the end of contour_rnn2.py (used when the search is stopped early)."""
import json
import sys
from multiprocessing import get_context
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import contour_rnn2 as C  # noqa: E402

if __name__ == "__main__":
    w = np.array(json.loads(Path("data/selfmodel/contour_rnn2_fixed.json").read_text())["best"])
    with get_context("spawn").Pool(8) as pool:
        f1, f2 = C.score(w, pool, 900_000, 36), C.score(w, pool, 800_000, 36)
    print(f"RNNFOLLOW_EVAL FRESH 36 episodes: circumnavigated {f1[1]:.2f} contact {f1[2]:.2f} mean |swept| {f1[3]:.0f} deg | second set {f2[1]:.2f} / {f2[2]:.2f} / {f2[3]:.0f}", flush=True)
