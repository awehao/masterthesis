"""Offline inference on six held-out test frames with the experiment model (wrist + base views).

Never runs Isaac or trains weights. Wrist frames come from the wrist dataset, base-camera
frames from the base dataset; both restricted to the held-out test runs of the checkpoint.
"""
from pathlib import Path
import sys, json, hashlib
import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(REPO / 'evaluation'))
sys.path.insert(0, str(HERE / 'ch03'))
from method_diagrams import FONT, plt
import house_seg as seg
import torch

def main():
    torch.set_num_threads(2)
    dev = 'cuda' if torch.cuda.is_available() else 'cpu'
    ckpt = REPO / 'evaluation/house_seg_ckpt/run3/best.pth'
    meta = json.loads((ckpt.parent/'meta.json').read_text())
    sources = {'wrist': REPO / 'evaluation/house_seg_data/v2', 'base': REPO / 'evaluation/house_seg_data/v3b'}
    rows_by_view = {}
    for view, d in sources.items():
        rr = [json.loads(s) for s in (d/'index.jsonl').read_text().splitlines()]
        rows_by_view[view] = [dict(r, _dir=d) for r in rr if r['run'] in meta['test_runs']]
    model = seg.load_model(str(ckpt), dev)
    names = ['門把', '門扇', '圓柱', '抽屜把手', '筆狀代理物', '抽屜面板']
    views = ['wrist', 'base', 'base', 'wrist', 'wrist', 'base']      # 機身視角看不到筆
    view_name = {'wrist': '手腕視角', 'base': '機身視角'}
    colors = np.array([[230,80,70],[70,160,235],[250,180,45],
                       [120,90,215],[245,125,30],[225,100,180]], dtype=float)   # 筆本身為綠色，遮罩改用橙色
    # 機身視角的圓柱多位於茶几後方且常與手臂重疊；指定一張完整可見、手臂未入鏡的測試影格。
    prefer = {'cylinder': 'r85_0048jb'}
    fig, axes = plt.subplots(3, 4, figsize=(10, 6.7))
    evidence=[]
    for i,c in enumerate(seg.CLASSES[1:]):
        rows = rows_by_view[views[i]]
        eligible = sorted([r for r in rows if r['counts'].get(c,0)>=seg.MIN_AREA],
                          key=lambda r:(r['counts'][c],r['stem']))
        # Prefer complete objects in context rather than near-field clipped surfaces.
        # GT only selects the frame; overlay is exclusively model prediction.
        desired=[.006,.20,.018,.008,.006,.12][i]
        choices=[]
        for candidate in eligible:
            gt=np.asarray(Image.open(candidate['_dir']/(candidate['stem']+'_label.png')))==i+1
            yy,xx=np.where(gt)
            clipped=min(xx.min(),yy.min(),gt.shape[1]-1-xx.max(),gt.shape[0]-1-yy.max())<12
            cost=8*int(clipped)+abs(np.log(max(gt.mean(),1e-8)/desired))
            choices.append((cost,candidate['stem'],candidate))
        ranked=sorted(choices,key=lambda z:(z[0],z[1]))
        if c in prefer: ranked=[z for z in choices if z[1]==prefer[c]]+ranked
        for _,_,r in ranked[:30]:
            rgb=np.array(Image.open(r['_dir']/(r['stem']+'_rgb.png')).convert('RGB'),copy=True)
            lab=np.asarray(Image.open(r['_dir']/(r['stem']+'_label.png')))
            pred=seg.predict(model,rgb,dev)
            mask=np.zeros(lab.shape,dtype=bool)
            for ins in pred.get(c,[]): mask |= ins['mask']
            gt=lab==i+1
            example_iou=float((gt&mask).sum())/max(int((gt|mask).sum()),1)
            if mask.sum()>0 and example_iou>.30:break
        else:raise ValueError(('no legible prediction among candidate examples',c))
        overlay=rgb.copy();overlay[mask]=(.48*rgb[mask]+.52*colors[i]).astype('uint8')
        j=(i//2,2*(i%2))
        axes[j].imshow(rgb);axes[j].set_title(names[i]+'（'+view_name[views[i]]+'）',fontproperties=FONT,fontsize=11)
        axes[j[0],j[1]+1].imshow(overlay)
        axes[j[0],j[1]+1].contour(mask.astype(float),levels=[.5],colors=[colors[i]/255*.75],linewidths=.9)
        axes[j[0],j[1]+1].set_title('模型預測遮罩',fontproperties=FONT,fontsize=11)
        g=lab==(i+1);union=int((g|mask).sum())
        evidence.append(dict(class_name=c,view=views[i],frame=r['stem'],run=r['run'],
            predicted_pixels=int(mask.sum()),example_iou=float((g&mask).sum())/max(union,1),
            rgb_sha256=hashlib.sha256((r['_dir']/(r['stem']+'_rgb.png')).read_bytes()).hexdigest()))
        assert mask.sum()>0,(c,r['stem'])
        print(c,r['stem'],evidence[-1]['example_iou'],flush=True)
    for ax in axes.flat:ax.axis('off')
    fig.subplots_adjust(left=.005,right=.995,bottom=.015,top=.95,wspace=.025,hspace=.17)
    out=HERE/'ch02';out.mkdir(exist_ok=True)
    for ext in ('pdf','png'):fig.savefig(out/('mask_rcnn_class_examples.'+ext),dpi=220)
    plt.close(fig)
    (out/'mask_examples_evidence.json').write_text(json.dumps(dict(
        model=str(ckpt.relative_to(REPO)),weights_sha256=hashlib.sha256(ckpt.read_bytes()).hexdigest(),
        device=dev,score_threshold=seg.SCORE_T,mask_threshold=seg.BIN_T,
        split='test runs '+str(meta['test_runs'])+' (wrist: v2, base: v3b)',selection='GT area/boundary ranked (base-view cylinder frame fixed to r85_0048jb: fully visible, arm out of view); first nonempty prediction with example IoU > .30, for illustration only',
        purpose='qualitative examples; not a new test-set score',examples=evidence),ensure_ascii=False,indent=2)+'\n')

if __name__=='__main__':main()
