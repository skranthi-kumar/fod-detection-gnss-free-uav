"""Shared helper: map an original upload id (as stored in scale.json) to the photo in data/field_photos."""
import csv, os
HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.join(HERE, "..", "data")
_MAP = {}
with open(os.path.join(DATA, "photo_index.csv")) as fh:
    for row in csv.DictReader(fh):
        _MAP[row["original_upload"].split("-image")[0]] = os.path.join(DATA, row["file"])

def photo(upload_id: str) -> str:
    """Return the path of the field photo with this upload id (e.g. '1b7244da')."""
    return _MAP[upload_id]
