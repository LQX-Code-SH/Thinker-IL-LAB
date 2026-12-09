import os
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parents[4]
DATASET_ROOT = WORKSPACE / "ubt_IL" / "dataset"

os.environ.setdefault("LABVIEW_DATA_DIR", str(DATASET_ROOT))
os.environ.setdefault("LABVIEW_RME_REQUEST_TIMEOUT", "0.2")
