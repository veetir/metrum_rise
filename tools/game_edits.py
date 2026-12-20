"""Score fixed-camera stills. Frame zero precedes submission, the last follows a revisit."""
import json
from itertools import accumulate
from statistics import median

from PIL import Image, ImageChops, ImageDraw, ImageStat


def differences(image, reference):
    diff = ImageChops.difference(image, reference)
    return [sum(ImageStat.Stat(diff.crop((x, y, x+40, y+40))).mean)/3
            for y in range(0, 200, 40) for x in range(0, 320, 40)]


def score(folder, base=None):
    rows = json.loads((folder/'frames.json').read_text())
    times = list(accumulate(r['ms'] + r['read_ms'] for r in rows))
    count = len(rows)

    def load(i):
        with Image.open(folder/f'{i:04}.jpg') as frame:
            return frame.convert('RGB').resize((320, 200))

    ref = load(count+1)
    errors = [differences(load(i), ref) for i in range(count+1)]
    # Ignore small lighting and animation changes. None flags a held tail
    # still different from the post-visit reference.
    last = [max((i for i, value in enumerate(cell) if value > 4), default=-1)
            for cell in zip(*errors)]
    finish = [i+1 if i < count else None for i in last]
    worst = max(last)
    result = dict(name=folder.name, cells=finish, frame=None if worst == count else worst+1,
                  elapsed_ms=None if worst == count else times[worst] if worst >= 0 else 0,
                  median_ms=median(r['ms'] for r in rows), peak_ms=max(r['ms'] for r in rows),
                  median_tri=median(r['tri'] for r in rows), peak_tri=max(r['tri'] for r in rows))
    (folder/'score.json').write_text(json.dumps(result, indent=2))
    sheet = Image.new('RGB', (960, 4*222))
    draw = ImageDraw.Draw(sheet)
    for k, i in enumerate([0, 1, 2, 4, 8, 12, 20, 32, 48, 72, count, count+1]):
        i = min(i, count if k < 11 else count+1)
        x, y = k % 3 * 320, k // 3 * 222
        sheet.paste(load(i), (x, y))
        label = 'return' if i > count else f'{i}   {times[i-1] if i else 0:.0f} ms'
        draw.text((x+4, y+202), label, fill='white')
    sheet.save(folder/'sheet.jpg', quality=92)
    if base:
        with Image.open(base/'sheet.jpg') as before:
            pair = Image.new('RGB', (1920, sheet.height))
            pair.paste(before)
            pair.paste(sheet, (960, 0))
            pair.save(folder/'comparison.jpg', quality=92)
    return result


def report(root, base=None):
    return [score(p.parent, base/p.parent.relative_to(root) if base else None)
            for p in sorted(root.rglob('frames.json')) if p.parent.name.endswith('_edit')]
