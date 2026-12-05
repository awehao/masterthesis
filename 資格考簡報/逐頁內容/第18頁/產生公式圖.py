import sys, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
plt.rcParams["mathtext.fontset"] = "stix"
plt.rcParams["font.family"] = "STIXGeneral"
def render(tex, out, fs=34):
    fig = plt.figure(figsize=(0.01, 0.01), dpi=300)
    fig.text(0, 0, f"${tex}$", fontsize=fs, color="black")
    fig.savefig(out, dpi=300, transparent=True, bbox_inches="tight", pad_inches=0.04)
    plt.close(fig)
if __name__ == "__main__":
    import json
    for tex, out in json.load(open(sys.argv[1], encoding="utf-8")):
        render(tex, out)
