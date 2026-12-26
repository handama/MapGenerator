"""Independent reader for the cliff-height branch of Recalc_Attributes."""

from dataclasses import dataclass
from functools import cache
from pathlib import Path


# The game tests these in order. The first hit is the diagnostic witness.
PROBES = ((0, -1), (-1, 0), (2, 2), (1, 1), (-1, 1), (1, -1))
CONVERTED = (0, 1, 2, 3, 4, 9, 10, 13)


@dataclass(frozen=True)
class BackRules:
    enabled: bool = True
    own: frozenset = frozenset()
    mineral: frozenset = frozenset()

    def converts(self, terrain, overlay=255):
        return self.enabled and (overlay in self.own or
                                 (overlay not in self.mineral and terrain in CONVERTED))


@cache
def read_rules(path):
    path = Path(path)
    if not path.is_file():
        return BackRules()
    sections, names = {}, {}
    group = ''
    for line in path.read_text(encoding='latin-1').splitlines():
        text = line.partition(';')[0].strip().lower()
        if text.startswith('[') and text.endswith(']'):
            group = text[1:-1].strip()
        elif '=' in text:
            key, value = (part.strip() for part in text.split('=', 1))
            if group == 'overlaytypes' and value:
                names.setdefault(value, len(names))
            if key in ('land', 'nousetilelandtype', 'tiberium', 'cliffbackimpassability'):
                sections.setdefault(group, {})[key] = value
    mode = int(sections.get('general', {}).get('cliffbackimpassability', '0')) & 255
    own, mineral = set(), set()
    yes = ('yes', '1', 'true')
    for name, index in names.items():
        if index >= 255:
            continue
        attrs = sections.get(name, {})
        if (attrs.get('land') in ('wall', 'railroad') or
                attrs.get('nousetilelandtype', 'true') in yes):
            own.add(index)
        elif attrs.get('tiberium') in yes:
            mineral.add(index)
    return BackRules(mode == 2, frozenset(own), frozenset(mineral))


def covering_cliffs(cells, land, overlays=None):
    """Dry walking contacts lost to a mode-2 height hit on the full map."""
    rules = getattr(land, 'back_rules', BackRules())
    if not rules.enabled:
        return {}
    overlays = overlays or {}
    hidden = {}
    for (x, y), (tile, sub, height) in cells.items():
        terrain = land(tile, sub)
        if not (0 <= terrain <= 6 or 11 <= terrain <= 14):
            continue
        if not rules.converts(terrain, overlays.get((x, y), (255,))[0]):
            continue
        for dx, dy in PROBES:
            q = x+dx, y+dy
            high = cells.get(q)
            if high is not None and high[2] >= height + 4:
                hidden[x, y] = q
                break
    return hidden
