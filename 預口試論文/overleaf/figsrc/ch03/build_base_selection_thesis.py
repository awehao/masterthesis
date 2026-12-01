"""Thesis version of the top-view base selection diagram (Section 3.5.3).

Calls the progress-report builder unchanged and only restyles the output:
DFKai-SB text (math stays STIX), the "illustrative, not measured" footnote moves to
the LaTeX caption, tight bounding box. The slide version is not modified.
"""
from pathlib import Path
import importlib
import sys

HERE = Path(__file__).resolve().parent
ROOT = next(p for p in HERE.parents if (p / 'evaluation/experiments').is_dir())
sys.path.insert(0, str(ROOT / '第八次進度報告素材/產生程式'))
formal = importlib.import_module('build_m8_base_selection_formal')
from matplotlib import font_manager
from matplotlib.figure import Figure
from matplotlib.text import Text
from matplotlib.colors import to_rgb

KAIU = HERE.parents[1] / 'fonts/kaiu.ttf'
font_manager.fontManager.addfont(str(KAIU))
KAIU_NAME = font_manager.FontProperties(fname=str(KAIU)).get_name()
_original_savefig = Figure.savefig


def thesis_style(fig, *args, **kwargs):
    for artist in fig.findobj(Text):
        text = artist.get_text()
        if not text:
            continue
        if artist in fig.texts and text.startswith('操作目標導引之選位原理示意'):
            artist.set_visible(False)
            continue
        artist.set_fontfamily([KAIU_NAME, 'DejaVu Sans'])
        r_, g_, b_ = to_rgb(artist.get_color())
        if max(r_, g_, b_) - min(r_, g_, b_) < .08 and r_ > .15:   # 灰色說明文字（候選 A／B／D、家具、圖例）在印刷尺寸偏淡 ⇒ 深灰；藍色選定候選不動
            artist.set_color('#222222')
        if text.startswith('候選 C') and hasattr(artist, 'xyann') and not getattr(artist, '_thesis_shifted', False):
            x, y = artist.xyann                     # 標楷較寬：避免 b* 壓到接近路徑虛線（每張圖只挪一次）
            artist.xyann = (x - .32, y)
            artist._thesis_shifted = True
    kwargs.update(bbox_inches='tight', pad_inches=.08)
    return _original_savefig(fig, *args, **kwargs)


Figure.savefig = thesis_style
formal.OUT = HERE
formal.STEM = 'base_selection_topview'
formal.main(comparison=False)
