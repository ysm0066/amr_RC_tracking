from collections import Counter
from hashlib import sha256
from pathlib import Path
from zipfile import ZipFile

out = Path(__file__).resolve().parent
root = out.parent / 'new_dataset'
paths = [root / 'data.yaml']
seen = set()
for split, expected in [('train', 70), ('val', 20), ('test', 10)]:
    counts = Counter()
    for image in sorted((root / 'images' / split).glob('*.jpg')):
        digest = sha256(image.read_bytes()).digest()
        assert digest not in seen, image
        seen.add(digest)
        label = root / 'labels' / split / (image.stem + '.txt')
        cls, x, y, w, h = label.read_text().split()
        x, y, w, h = map(float, (x, y, w, h))
        assert w > 0 and h > 0 and 0 <= x-w/2 <= x+w/2 <= 1 and 0 <= y-h/2 <= y+h/2 <= 1, label
        counts[cls] += 1
        paths.extend([image, label])
    assert counts == {'0': expected, '1': expected}, counts
    print(split, counts)

with ZipFile(out / 'robot3_detect.zip', 'w') as archive:
    for path in paths:
        archive.write(path, path.relative_to(root))
