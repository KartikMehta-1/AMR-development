"""Create visual-inspection crops from fresh Konnect PNG exports only."""
from pathlib import Path
from PIL import Image
import hashlib
import json

BASE = Path(__file__).resolve().parent
REGIONS = {
    'root': ((594, 420), {'converter-row': (10, 135, 575, 215)}),
    'regulators': ((420, 297), {'usb-protection': (145, 65, 280, 180), 'orin-shunt': (125, 230, 275, 275), 'integration-notes': (295, 108, 399, 179)}),
    'orin': ((420, 297), {'module-enable': (142, 78, 235, 149), 'input-caps': (12, 83, 180, 149), 'notes': (28, 158, 390, 205)}),
    'usb': ((420, 297), {'module-setting': (2.54, 43, 233, 127), 'feedback': (230, 125, 335, 200), 'notes': (28, 130, 225, 211)}),
}
result = {}
crop_count = 0
for stem, ((width_mm, height_mm), regions) in REGIONS.items():
    source = BASE / f'{stem}-final.png'
    with Image.open(source) as im:
        scale = im.width / width_mm
        assert abs(im.height - height_mm * scale) <= 1, (stem, im.size, width_mm, height_mm)
        observed_regions = {}
        for region, box in regions.items():
            x1, y1, x2, y2 = box
            assert 0 <= x1 < x2 <= width_mm and 0 <= y1 < y2 <= height_mm, (stem, region, box)
            target = BASE / f'{stem}-{region}-close.png'
            pixel_box = tuple(round(v * scale) for v in box)
            im.crop(pixel_box).save(target)
            observed_regions[region] = {'box_mm': box, 'pixel_box': pixel_box,
                                        'png_sha256': hashlib.sha256(target.read_bytes()).hexdigest()}
            crop_count += 1
    result[stem] = {'source_png_sha256': hashlib.sha256(source.read_bytes()).hexdigest(),
                    'sheet_size_mm': [width_mm, height_mm], 'regions': observed_regions}
assert crop_count == 10
result['close_png_count'] = crop_count
print(json.dumps(result, indent=2))
