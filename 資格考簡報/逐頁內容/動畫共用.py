"""逐頁動畫共用：把一串畫面狀態畫成 PNG，再編成循環 GIF（PowerPoint 換圖用）與 MP4。

各頁的 產生動畫.py 提供 figure(state) → matplotlib Figure，以及狀態序列 seq。
慣例（與第 22、26 頁相同）：序列第一段是終點畫面（＝原圖，匯出 PDF／列印時顯示第一格），
接著回到起點、播放、循環。畫布整張輸出（不裁切），寬高比與原圖相同，換圖後位置大小不變。
"""
from pathlib import Path
import shutil
import subprocess
import tempfile

import matplotlib.pyplot as plt

FPS = 25


def frames(n_sec):
    return max(1, round(n_sec * FPS))


def ramp(n_sec, a=0.0, b=1.0, ease=True):
    """n_sec 秒內由 a 到 b 的進度值（含兩端），ease＝平滑起停。"""
    n = frames(n_sec)
    out = []
    for k in range(n):
        u = k / (n - 1) if n > 1 else 1.0
        if ease:
            u = u * u * (3 - 2 * u)
        out.append(a + (b - a) * u)
    return out


def build(out_dir, name, figure, seq, width_px=1500, colors=96, bbox=None):
    """figure(state) 須回傳 Figure；state 要可雜湊（相同狀態只畫一次）。"""
    out_dir = Path(out_dir)
    tmp = Path(tempfile.mkdtemp(prefix="anim_"))
    cache = {}
    for i, st in enumerate(seq):
        dst = tmp / f"f{i:04d}.png"
        if st in cache:
            shutil.copyfile(cache[st], dst)
            continue
        fig = figure(st)
        kw = dict(dpi=width_px / (bbox.width if bbox is not None else fig.get_size_inches()[0]), facecolor="white")
        if bbox is not None:
            kw["bbox_inches"] = bbox
        fig.savefig(dst, **kw)
        plt.close(fig)
        cache[st] = dst
    return encode(tmp, out_dir, name, colors, len(seq), len(cache))


def encode(tmp, out_dir, name, colors=96, n_frames=None, n_unique=None):
    """tmp 內 f0000.png… 編成 GIF／MP4，複製第一格，刪掉 tmp。"""
    tmp, out_dir = Path(tmp), Path(out_dir)
    gif, mp4 = out_dir / f"{name}.gif", out_dir / f"{name}.mp4"
    src = ["-framerate", str(FPS), "-i", str(tmp / "f%04d.png")]
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", *src, "-vf",
                    f"split[a][b];[a]palettegen=max_colors={colors}:stats_mode=full[p];[b][p]paletteuse=dither=none",
                    "-loop", "0", str(gif)], check=True)
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", *src, "-vf", "pad=ceil(iw/2)*2:ceil(ih/2)*2:color=white",
                    "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "16", "-movflags", "+faststart", str(mp4)],
                   check=True)
    shutil.copyfile(tmp / "f0000.png", out_dir / f"{name}_第一格.png")
    shutil.rmtree(tmp)
    print(gif, f"{gif.stat().st_size / 1e6:.2f} MB", f"{(n_frames or 0) / FPS:.2f} s",
          f"{n_unique} 張不同畫面" if n_unique is not None else "")
    return gif, mp4
