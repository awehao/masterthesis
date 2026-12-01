"""Regenerate the two scientific scene maps with Chinese display names.

Reads the existing registered scenes and original plotting code. No simulation.
Requires the surrounding thesis workspace in addition to the replacement bundle.
"""
from pathlib import Path
import hashlib
import json
import sys
import importlib

HERE = Path(__file__).resolve().parent
ROOT = next(p for p in HERE.parents if (p / 'evaluation/experiments').is_dir())
PLOTS = ROOT / '第八次進度報告素材/產生程式'
sys.path.insert(0, str(PLOTS))
restricted = importlib.import_module('build_m8_w1_restricted_map')
layouts = importlib.import_module('build_m8_e0_layout_maps')
from matplotlib.figure import Figure
from matplotlib.text import Text
import yaml

OUT = HERE / 'figsrc/ch04'
OUT.mkdir(parents=True, exist_ok=True)
_original_savefig = Figure.savefig

def save_chinese_labels(fig, *args, **kwargs):
    for artist in fig.findobj(Text):
        text = artist.get_text()
        for old, new in [('格局 A', '格局一'), ('格局 B', '格局二'),
                         ('依 E0 實際場景', '依住宅整合任務實際場景'),
                         ('依 E0 實驗場景', '依住宅實驗場景'),
                         ('受限空間配置（W1）', '受限空間配置'),
                         ('W1 比較條件', '操作策略比較條件')]:
            text = text.replace(old, new)
        artist.set_text(text)
    return _original_savefig(fig, *args, **kwargs)

Figure.savefig = save_chinese_labels
restricted.OUT = OUT
restricted.STEM = 'w1_constrained_layout'
restricted.main()
items = {}
for key, path in layouts.SCENES.items():
    scene = json.loads(path.read_text())
    obstacle_path = ROOT / scene['obstacles']['path']
    door_path = ROOT / scene['door']['asset']
    drawer_path = ROOT / scene['drawer']['asset']
    for p, expected in [(obstacle_path, scene['obstacles']['sha256']),
                        (door_path, scene['door']['sha256']),
                        (drawer_path, scene['drawer']['sha256'])]:
        assert hashlib.sha256(p.read_bytes()).hexdigest() == expected
    items[key] = (scene, json.loads(obstacle_path.read_text()),
                  yaml.safe_load(door_path.read_text()), yaml.safe_load(drawer_path.read_text()))
layouts.OUT = OUT
layouts.STEM = 'e0_layouts'
plt = layouts.M.setup_rendering()
layouts.save_maps(plt, items, ['A', 'B'])
print('Scene maps now use Chinese names; source scene geometry unchanged.')
