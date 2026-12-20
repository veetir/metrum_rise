"""Score stills_capture zoom_steps flights. Requires Pillow like stills sheet."""
import json
from pathlib import Path
from statistics import median

from PIL import Image, ImageChops, ImageDraw, ImageStat


def patch_rgb(image, distance):
    # Central square spanning 0.3 projected frame heights at the 8 m stop.
    x, y = image.width // 2, image.height // 2
    r = max(1, round(1.2 * image.height / distance))
    return ImageStat.Stat(image.crop((x-r, y-r, x+r, y+r))).mean


def score(folder):
    rows = json.loads((folder / 'frames.json').read_text())
    sheet = Image.new('RGB', (7 * 192, ((len(rows)+6)//7) * 140))
    draw = ImageDraw.Draw(sheet)
    previous = None
    for i, row in enumerate(rows):
        with Image.open(folder / f'{i:04}.png') as source:
            image = source.convert('RGB')
        rgb = patch_rgb(image, row['range'])
        row['rgb'] = rgb
        row['Y'] = sum(a*b for a, b in zip(rgb, (.2126, .7152, .0722)))
        # Maximum mean absolute channel change in a screen tile, including motion.
        row['pop'] = 0
        if previous is not None:
            delta = ImageChops.difference(image, previous).convert('L')
            row['pop'] = delta.resize((20, 12), Image.BOX).getextrema()[1]
        previous = image
        x, y = i % 7 * 192, i // 7 * 140
        image = image.copy()
        image.thumbnail((192, 120))
        sheet.paste(image, (x, y))
        draw.text((x, y+120), f"{i} P{row['pop']} Y{row['Y']:.0f} {row['ms']:.1f}ms")
    sheet.save(folder / 'sheet.jpg', quality=90)
    (folder / 'scores.json').write_text(json.dumps(rows, indent=1))
    peak = max(range(len(rows)//2+1), key=lambda i: rows[i]['ms'])
    return [folder.parent.name, peak, rows[peak]['ms'], median(r['ms'] for r in rows),
            median(r['tri'] for r in rows), max(r['pop'] for r in rows),
            [list(map(round, r['rgb'])) for r in rows[::max(1, len(rows)//4)]]]


def report(root):
    return [score(path.parent) for path in sorted(root.rglob('frames.json'))]


if __name__ == '__main__':
    import sys
    for result in report(Path(sys.argv[1])):
        print(result)
