"""Hungarian speech names for the detector's COCO classes; no identity inference."""

import hashlib
from pathlib import Path

LIFE_SOURCE_HASH = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()

_NAMES = dict(zip(
    ("person|bicycle|car|motorcycle|airplane|bus|train|truck|boat|traffic light|fire hydrant|"
     "stop sign|parking meter|bench|bird|cat|dog|horse|sheep|cow|elephant|bear|zebra|giraffe|"
     "backpack|umbrella|handbag|tie|suitcase|frisbee|skis|snowboard|sports ball|kite|baseball bat|"
     "baseball glove|skateboard|surfboard|tennis racket|bottle|wine glass|cup|fork|knife|spoon|bowl|"
     "banana|apple|sandwich|orange|broccoli|carrot|hot dog|pizza|donut|cake|chair|couch|potted plant|"
     "bed|dining table|toilet|tv|laptop|mouse|remote|keyboard|cell phone|microwave|oven|toaster|sink|"
     "refrigerator|book|clock|vase|scissors|teddy bear|hair drier|toothbrush").split("|"),
    ("ember|kerékpár|autó|motorkerékpár|repülőgép|busz|vonat|teherautó|hajó|jelzőlámpa|tűzcsap|"
     "stoptábla|parkolóóra|pad|madár|macska|kutya|ló|juh|tehén|elefánt|medve|zebra|zsiráf|"
     "hátizsák|esernyő|kézitáska|nyakkendő|bőrönd|frizbi|síléc|hódeszka|labda|papírsárkány|baseballütő|"
     "baseballkesztyű|gördeszka|szörfdeszka|teniszütő|palack|borospohár|csésze|villa|kés|kanál|tál|"
     "banán|alma|szendvics|narancs|brokkoli|sárgarépa|hot dog|pizza|fánk|torta|szék|kanapé|cserepes növény|"
     "ágy|asztal|vécé|tévé|laptop|egér|távirányító|billentyűzet|mobiltelefon|mikrohullámú sütő|sütő|pirító|mosogató|"
     "hűtőszekrény|könyv|óra|váza|olló|játékmackó|hajszárító|fogkefe").split("|")))
_NAMES.update(sofa="kanapé", table="asztal")


def object_name(label):
    if not isinstance(label, str) or not label.strip():
        return "tárgy"
    return _NAMES.get(label.strip().lower(), label.strip()[:64])
