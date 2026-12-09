"""Scope visual tuning to real grayscale observations, with a separate holdout."""
import argparse
import csv
import hashlib
import itertools
import json
from pathlib import Path

from pixel_vision import VALIDATED, OBSTACLE_OUTLINES, camera, classify_masks, prepare, recognize
from catalog import CATALOG
from simulator import ROOT

NAIVE={'adaptive':False,'center':False,'clean':False,'limit':56,'separation':5}


def dataset(start):
    rows=[]
    classes=[(label,False) for label in CATALOG]
    classes += [(f'{outline}_{height}',True) for outline in OBSTACLE_OUTLINES for height in ('low','high')]
    classes += [('unknown',bool(i%2)) for i in range(35)]
    for i,(label,obstacle) in enumerate(classes):
        for offset,conditions in enumerate(('stress','occluded')):
            seed=start+i*293+offset*11
            rows.append((label,obstacle,conditions,seed,camera(label,seed,obstacle,conditions)))
    return rows


def measure(rows,settings,cache):
    cache_key=tuple(settings.get(key) for key in ('adaptive','center','clean','floor','fraction'))
    if cache_key not in cache:
        cache[cache_key]=[prepare(images,settings) for _,_,_,_,images in rows]
    evaluated=[]
    for (label,obstacle,condition,seed,_),masks in zip(rows,cache[cache_key]):
        obtained=classify_masks(masks,obstacle,settings)
        evaluated.append(dict(label=label,observed=obtained,obstacle=obstacle,condition=condition,seed=seed))
    score=counts(evaluated)
    return score,evaluated


def counts(evaluated):
    errors=sum(row['observed'] not in ('unknown',row['label']) for row in evaluated)
    correct=sum(row['label']==row['observed'] and row['label']!='unknown' for row in evaluated)
    rejected=sum(row['label']==row['observed']=='unknown' for row in evaluated)
    totals=sum(row['label']!='unknown' for row in evaluated)
    return dict(wrong_or_false_accept=errors,correct=correct,rejected_unknown=rejected,known=totals,rows=len(evaluated))


def significant(old,new):
    if new['wrong_or_false_accept']>old['wrong_or_false_accept']:
        return False
    return ((new['correct']>=old['correct']+5) or
            (new['wrong_or_false_accept']<old['wrong_or_false_accept'] and new['correct']>=old['correct']))


def write_json(out,name,data):
    (out/name).write_text(json.dumps(data,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')


def run(out):
    out.mkdir(parents=True,exist_ok=True)
    train=dataset(380147)
    test=dataset(1521207)
    prepared={}
    baseline,_=measure(train,NAIVE,prepared)
    best=baseline
    setting=NAIVE
    records=[]
    parameters=list(itertools.product((11,13,16,19,21),(26,34,42,50,56),(5,9,13,17)))
    for index,(floor,limit,separation) in enumerate(parameters,1):
        candidate=dict(adaptive=True,center=True,clean=True,floor=floor,limit=limit,separation=separation)
        result,_=measure(train,candidate,prepared)
        accepted=significant(best,result)
        records.append(dict(round=index,accepted=accepted,floor=floor,limit=limit,separation=separation,**result))
        if accepted:
            best,setting=result,candidate
    reference,old_predictions=measure(test,NAIVE,{})
    upgraded,predictions=measure(test,setting,{})
    assert len(records)==100
    assert upgraded['correct']>reference['correct']+100 and upgraded['wrong_or_false_accept']<=reference['wrong_or_false_accept']
    with (out/'iterations.csv').open('w',encoding='utf-8-sig',newline='') as handle:
        writer=csv.DictWriter(handle,fieldnames=records[0])
        writer.writeheader()
        writer.writerows(records)
    write_json(out,'selected_settings.json',setting)
    write_json(out,'holdout_predictions.json',dict(baseline=old_predictions,optimized=predictions))
    groups={name:counts([item for item in predictions if item['obstacle']==value])
            for name,value in (('targets',False),('obstacles',True))}
    write_json(out,'summary.json',dict(training=baseline,holdout_baseline=reference,holdout_optimized=upgraded,groups=groups,
                                      candidates=100,accepted=sum(row['accepted'] for row in records),
                                      target_classes=len(CATALOG),obstacle_classes=2*len(OBSTACLE_OUTLINES)))
    gallery_indices=list(range(0,len(test),22))
    gallery_indices.extend(i for i,prediction in enumerate(predictions)
                           if prediction['label']!='unknown' and prediction['observed']=='unknown')
    samples=[
        dict(expected=label,obstacle=obstacle,condition=condition,seed=seed,
             top_hex=images[0].hex(),side_hex=images[1].hex(),sha256=hashlib.sha256(b''.join(images)).hexdigest(),
             predicted=recognize(images,obstacle,setting))
        for index in dict.fromkeys(gallery_indices)
        for label,obstacle,condition,seed,images in (test[index],)
    ]
    write_json(out,'camera_samples.json',samples)
    markup='''<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>仿真视觉样本</title>
<style>
body{font:16px/1.5 "Microsoft YaHei",system-ui;background:#edf4f4;color:#193039;margin:22px}
main{max-width:1100px;margin:auto}section{display:grid;grid-template-columns:repeat(auto-fit,minmax(220px,1fr));gap:12px}
article{background:#fff;border:1px solid #cedddd;border-radius:10px;padding:12px}
canvas{width:80px;height:80px;image-rendering:pixelated;margin:0 5px 6px 0}small{color:#436268;display:block}p{margin:0}
</style><main><h1>仿真相机留出样本</h1>
<p>每卡左为俯视像素，右为侧视像素。包含低对比、噪声、遮挡和保守拒识。</p><section id="cards"></section></main>
<script type="application/json" id="samples">__SAMPLES__</script>
<script>
for(const sample of JSON.parse(document.getElementById('samples').textContent)){
 const card=document.createElement('article');
 for(const hex of [sample.top_hex,sample.side_hex]){
  const canvas=document.createElement('canvas');canvas.width=canvas.height=24;
  const ctx=canvas.getContext('2d');const frame=ctx.createImageData(24,24);
  for(let i=0;i<576;i++){const v=parseInt(hex.slice(2*i,2*i+2),16);frame.data.set([v,v,v,255],i*4);}
  ctx.putImageData(frame,0,0);card.append(canvas);
 }
 const label=document.createElement('p');label.textContent='参考：'+sample.expected;
 const predicted=document.createElement('small');predicted.textContent='输出：'+sample.predicted+' · '+sample.condition;
 card.append(label,predicted);document.getElementById('cards').append(card);
}
</script></html>'''
    (out/'camera_gallery.html').write_text(markup.replace('__SAMPLES__',json.dumps(samples,ensure_ascii=True)),
                                          encoding='utf-8')
    return setting,reference,upgraded


def run_extended(out):
    out.mkdir(parents=True,exist_ok=True)
    train=dataset(2427761)
    test=dataset(3682210)
    train_cache={}
    baseline,_=measure(train,VALIDATED,train_cache)
    best=baseline
    selected=VALIDATED
    rows=[]
    candidates=itertools.product((12,14,16,18,20),(40,48,56,64,72),(.34,.40,.46,.53,.59,.65))
    for index,(floor,limit,fraction) in enumerate(candidates,1):
        setting=dict(VALIDATED,floor=floor,limit=limit,fraction=fraction)
        score,_=measure(train,setting,train_cache)
        kept=significant(best,score)
        rows.append(dict(round=index,accepted_for_holdout=kept,floor=floor,limit=limit,fraction=fraction,**score))
        if kept:
            selected,best=setting,score
    original,_=measure(test,VALIDATED,{})
    candidate,_=measure(test,selected,{})
    ready=significant(original,candidate)
    with (out/'iterations150.csv').open('w',encoding='utf-8-sig',newline='') as handle:
        writer=csv.DictWriter(handle,fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    write_json(out,'summary150.json',dict(candidates=len(rows),training_kept=sum(row['accepted_for_holdout'] for row in rows),
                                          promotion=ready,baseline=original,candidate=candidate,settings=selected))
    return ready,original,candidate


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--out',type=Path,default=ROOT/'results'/'evaluation'/'pixel_vision')
    args=parser.parse_args()
    print(run(args.out))
    print(run_extended(args.out))


if __name__=='__main__':
    main()

