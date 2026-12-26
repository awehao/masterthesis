"""第九次進度報告的圖共用設定：中文字型、顏色（原方法灰、改善後藍、動態障礙物橘）、輸出位置"""
import os
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
WS = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
OUT = WS + '/第九次進度報告素材/圖表/'
TMP = os.environ.get('FONTDIR', '/tmp/claude-1000/s/088362368120/scratchpad/d9')


def _font():
    """matplotlib 3.6 讀 .ttc 只拿到日文字面 ⇒ 先取出繁中字面"""
    for w in ('Regular', 'Bold'):
        f = f'{TMP}/NotoTC-{w}.otf'
        if not os.path.exists(f):
            from fontTools.ttLib import TTCollection
            os.makedirs(TMP, exist_ok=True)
            for x in TTCollection(f'/usr/share/fonts/opentype/noto/NotoSansCJK-{w}.ttc').fonts:
                if x['name'].getDebugName(1).startswith('Noto Sans CJK TC'):
                    x.save(f)
        fm.fontManager.addfont(f)


_font()
OLD, NEW, PED, INK, MUTE = '#8C929B', '#1F6E96', '#D9772B', '#2B2B2B', '#6B7079'
plt.rcParams.update({'font.family': ['Noto Sans CJK TC', 'DejaVu Sans'], 'axes.unicode_minus': False, 'font.size': 15, 'axes.edgecolor': '#9AA0A6', 'axes.labelcolor': INK, 'text.color': INK,
                     'xtick.color': MUTE, 'ytick.color': MUTE, 'axes.spines.top': False, 'axes.spines.right': False, 'axes.linewidth': 1.0, 'savefig.dpi': 200, 'savefig.facecolor': 'white'})
