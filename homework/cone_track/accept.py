from __future__ import annotations
import argparse
import importlib
import json
import time
from pathlib import Path
import numpy as np
from homework.cone_track import tracks as T
from homework.cone_track.sim import run
from homework.cone_track.video_template import export_replay, render_replay
SEED0 = 20261209

def draw(track: T.Track, results: list, out: Path):
    from PIL import Image, ImageDraw
    pts = [track.outer, track.inner, track.cones]
    if len(track.hit_cells):
        pts.append(track.hit_cells[:, :2])
    allp = np.vstack(pts)
    lo, S = (allp.min(0) - 0.5, 40)
    W, H = ((allp.max(0) - lo + 0.5) * S).astype(int)
    im = Image.new('RGB', (int(W), int(H)), 'white')
    d = ImageDraw.Draw(im)
    f = lambda arr: [((x - lo[0]) * S, H - (y - lo[1]) * S) for x, y in arr]
    for x, y, p in track.hit_cells:
        px, py = ((x - lo[0]) * S, H - (y - lo[1]) * S)
        g = int(245 - p * 180)
        d.rectangle([px - 2, py - 2, px + 2, py + 2], fill=(g, g, min(255, g + 18)))
    for poly in (track.outer, track.inner):
        d.line(f(np.vstack([poly, poly[:1]])), fill=(185, 185, 185), width=2)
    for a, b in track.tape if track.tape is not None else []:
        d.line(f([a, b]), fill=(235, 190, 0), width=3)
    for x, y in f(track.cones):
        d.ellipse([x - 4, y - 4, x + 4, y + 4], fill=(255, 120, 0))
    for r in results:
        if len(r['path']) > 1:
            d.line(f(r['path']), fill=(40, 90, 220) if r['ok'] else (220, 40, 40), width=1)
        if not r['ok'] and len(r['path']):
            x, y = f(r['path'][-1:])[0]
            d.ellipse([x - 7, y - 7, x + 7, y + 7], outline=(220, 40, 40), width=2)
    out.parent.mkdir(parents=True, exist_ok=True)
    im.save(out)

def _agg(res: list[dict]) -> dict:
    ok = [r for r in res if r['ok']]
    return dict(passed=len(ok), total=len(res), median_time=round(float(np.median([r['time'] for r in ok])), 2) if ok else None, median_score=round(float(np.median([r['score_time'] for r in ok])), 2) if ok else None, tape_penalized=sum((r['tape_penalty_s'] > 0 for r in ok)), fails={w: sum((r['result'] == w for r in res)) for w in sorted({r['result'] for r in res} - {'finished'})})

def _pick_representative(res: list[dict]) -> dict:
    ok = [r for r in res if r['ok']]
    if ok:
        return min(ok, key=lambda r: r['score_time'])
    return max(res, key=lambda r: r['progress_m'])

def main(argv=None):
    ap = argparse.ArgumentParser(description='任务 3 锥桶赛道分组验收')
    ap.add_argument('module', help='含 Controller 类的模块, 如 homework.cone_track.baseline')
    ap.add_argument('--seeds', type=int, default=10)
    ap.add_argument('--tracks', nargs='+', default=['AC', 'BD', 'real'], help='赛道名或分组名 (AC / BD / real / all / A / B / C / D / real_1121 / real_1206)')
    ap.add_argument('--png', default='', help='出俯视轨迹图的目录')
    ap.add_argument('--json', default='', help='逐局结果与分组汇总写到此文件')
    ap.add_argument('--replay', default='', help='导出每条赛道代表局回放模板 JSON 的目录')
    ap.add_argument('--video', default='', help='使用浅色模板直接渲染每条赛道代表局 MP4 视频的目录')
    a = ap.parse_args(argv)
    track_names = T.expand_tracks(a.tracks)
    mod = importlib.import_module(a.module)
    rows, by_track, by_group_rows = ([], {}, {})
    need_rec = bool(a.replay or a.video)
    for name in track_names:
        tr = T.load(name)
        res = []
        for k in range(a.seeds):
            t0 = time.time()
            r = run(mod.Controller(), tr, SEED0 + k, trace=bool(a.png), record=need_rec)
            r['wall_s'] = round(time.time() - t0, 1)
            res.append(r)
            drop_pct = 100.0 * r['lidar_dropped'] / max(1, r['lidar_dropped'] + r['lidar_emitted'])
            print(f"[{tr.group:4s}] {name:9s} seed {k:2d}  {r['result']:9s}  t {r['time']:6.1f}s  tape +{r['tape_penalty_s']:2.0f}s  laps {str(r['laps']):14s}  prog {r['progress_m']:5.1f}m  clear {r['min_clearance_m']:.3f}m  drop {drop_pct:4.1f}%")
        by_track[name] = _agg(res)
        by_group_rows.setdefault(tr.group, []).extend(res)
        if a.png:
            draw(tr, res, Path(a.png) / f'{name}.png')
        if need_rec and res:
            rep = _pick_representative(res)
            rep_dir = Path(a.replay) if a.replay else Path(a.video)
            rep_path = export_replay(tr, rep, rep_dir / f'{name}.replay.json')
            if a.video:
                mp4_path = render_replay(rep_path, Path(a.video) / f'{name}.mp4')
                print(f'  -> video saved: {mp4_path}')
        rows += [{k: v for k, v in r.items() if k not in ('path', 'telemetry')} for r in res]
    by_group = {g: _agg(rs) for g, rs in by_group_rows.items()}
    summary = dict(groups=by_group, tracks=by_track, overall=_agg(rows))
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    if a.json:
        Path(a.json).parent.mkdir(parents=True, exist_ok=True)
        Path(a.json).write_text(json.dumps(dict(summary=summary, runs=rows), ensure_ascii=False, indent=2, default=float), encoding='utf-8')
    return summary
if __name__ == '__main__':
    main()
