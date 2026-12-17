"""Score one saved online Panda trial offline. Match the block.cjs regression criteria."""
import csv
import datetime
import json
import math
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
GOAL = [550, 150, 4]  # mm; see vendor/skydive-in-robotics/web/src/simulation.js


def score(src):
    def rows(name):
        return [json.loads(line) for line in (src / name).read_text().splitlines()]
    meta = json.loads((src/'trial.json').read_text())
    if not meta['online'] or meta['planner'] or meta['extraContext']:
        raise ValueError('Expected a native online trial without extra context or planner')
    records = rows('states.jsonl')
    client = (src/'freefall.log').read_text(errors='replace')
    frames = rows('frames.jsonl')
    actions = [r for r in records if r.get('cmd')]
    clicks = [r for r in records if r['event']=='pointer']
    server = [r['report'] for r in rows('events.jsonl') if r['event']=='browser_sim' and r['report'].get('cmd')]
    assert {a['cmd']['id'] for a in server} == {a['cmd']['id'] for a in actions}
    assert len(server) == len(actions) and records[-1]['event']=='end'
    assert client.count('session.created:')==1 and '[RTC] connected' in client
    assert all(r.get('scene','block')=='block' for r in records)
    assert all(r['wall']>=meta['startedAt'] for r in clicks)
    start = meta['startedAt']
    origin, end = meta['initial'], records[-1]
    highest = max([origin, *actions],key=lambda r:r['blockBaseMm'][2])
    offset = [x-y for x,y in zip(end['blockBaseMm'],GOAL)]
    closes = [i for i,a in enumerate(actions) if a['cmd']['action']=='close']
    opens = [i for i,a in enumerate(actions) if a['cmd']['action']=='open']
    tests = {'grip_48_57_mm':any(48<actions[i]['gripperMm']<57 for i in closes),
             'lift_above_75_mm': highest['blockBaseMm'][2]>75,
             'xy_within_20_mm':math.hypot(*offset[:2])<20,
             'height_within_2_mm':abs(offset[2])<2,
             'released_over_75_mm':end['gripperMm']>75}
    report = dict(source=src.name,task=meta['task'],mode='Skydive via Freefall / Panda simulation',
        liveSessions=client.count('session.created:'), planner=meta['planner'],extraContext=meta['extraContext'],
        startLocal=datetime.datetime.fromtimestamp(start,datetime.timezone(datetime.timedelta(hours=8))).isoformat(),
        clientSeconds=meta['duration'], actionCount=len(actions), pointerClicks=len(clicks),
        lastButton=clicks[-1]['button'] if clicks else None,
        lastClickSeconds=round(clicks[-1]['wall']-start,3) if clicks else None,
        startBlockMm=origin['blockBaseMm'], peakBlockHeightMm=highest['blockBaseMm'][2],
        closeSteps=[i+1 for i in closes],openSteps=[i+1 for i in opens],
        finishBlockMm=end['blockBaseMm'],goalMm=GOAL,deltaMm=offset,
        xyErrorMm=math.hypot(*offset[:2]), checks=tests,success=all(tests.values()))
    dest = ROOT/'evidence'/src.name
    dest.mkdir(exist_ok=True)
    (dest/'summary.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    with (dest/'actions.csv').open('w',newline='',encoding='utf-8-sig') as out:
        writer=csv.writer(out)
        writer.writerow(['step','time_s','command','step_mm','tcp_x_mm','tcp_y_mm','tcp_z_mm','jaw_mm',
                         'block_x_mm','block_y_mm','block_base_z_mm','goal_xy_error_mm'])
        for i,row in enumerate(actions,1):
            values = [*row['tcp'],row['gripperMm'],*row['blockBaseMm'],math.dist(row['blockBaseMm'][:2], GOAL[:2])]
            writer.writerow([i,round(row['wall']-start,3),row['cmd']['action'],row['cmd']['step'],
                             *[round(n,3) for n in values]])
    for f in ['start.png','end.png']:
        shutil.copyfile(src/f,dest/f)
    best = max(frames,key=lambda r:r['blockBaseMm'][2])
    shutil.copyfile(src/best['frame'],dest/'lift.jpg')
    # Real frame captures, not a rerun. Use observed intervals and trim post-stop idle time.
    last = (clicks[-1]['wall'] if clicks else meta['endedAt']) + 2
    frames = [r for r in frames if r['wall']<last]
    clip=[]
    for i,r in enumerate(frames):
        frame=src/r['frame']
        assert frame.parent.resolve()==src and frame.is_file() and "'" not in str(frame)
        until = frames[i+1]['wall'] if i+1<len(frames) else last
        clip.extend([f"file '{frame}'",f"duration {max(.04,until-r['wall']):.4f}"])
    clip.append(clip[-2])
    with tempfile.NamedTemporaryFile(mode='w',dir=dest,suffix='.ffconcat') as manifest:
        manifest.write('\n'.join(clip)+'\n')
        manifest.flush()
        subprocess.run(['ffmpeg','-y','-loglevel','error','-f','concat','-safe','0','-i',manifest.name,
                        '-an','-vf','fps=10,format=yuv420p','-c:v','libx264','-crf','17','-threads','3',
                        '-movflags','+faststart',str(dest/'replay.mp4')],check=True)
    print(dest)
    print(json.dumps(report,ensure_ascii=False,indent=2))


if __name__=='__main__':
    src=Path(sys.argv[1]).resolve()
    if src.parent!=(ROOT/'logs').resolve() or not src.name.startswith('panda-online-'):
        raise ValueError('Select a recorded online simulation under logs/')
    score(src)
