from __future__ import annotations
import argparse
import json
import math
import shutil
import subprocess
from pathlib import Path
import numpy as np
from common.params import CarParams
from homework.cone_track import tracks as T

def export_replay(track: T.Track, run_res: dict, out_path: Path) -> Path:
    payload = dict(schema='cone_track_replay_v1', track=track.name, group=track.group, seed=int(run_res['seed']), result=run_res['result'], ok=bool(run_res['ok']), time=float(run_res['time']), score_time=float(run_res['score_time']), tape_penalty_s=float(run_res['tape_penalty_s']), laps=list(run_res.get('laps', [])), progress_m=float(run_res['progress_m']), min_clearance_m=float(run_res['min_clearance_m']), lidar_dropped=int(run_res.get('lidar_dropped', 0)), lidar_emitted=int(run_res.get('lidar_emitted', 0)), fps=20, fields=['t', 'x', 'y', 'yaw', 'v', 'yaw_rate', 'servo', 'esc', 'rpm', 'gz', 'drop', 'n_valid', 'scan'], frames=run_res.get('telemetry', []))
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(payload, ensure_ascii=False), encoding='utf-8')
    return out_path

def _car_poly(x: float, y: float, yaw: float, cp: CarParams) -> np.ndarray:
    x0, x1, hw = (-cp.rear_overhang, cp.length - cp.rear_overhang, cp.width / 2.0)
    pts = np.array([[x0, -hw], [x1, -hw], [x1, hw], [x0, hw], [x0, -hw]], float)
    cs, sn = (math.cos(yaw), math.sin(yaw))
    return pts @ np.array([[cs, -sn], [sn, cs]]).T + (x, y)

def _draw_start_arrow(ax, start_pose):
    sx, sy, syaw = start_pose
    nx, ny = (-math.sin(syaw) * 0.72, math.cos(syaw) * 0.72)
    ax.plot([sx - nx, sx + nx], [sy - ny, sy + ny], color='#0F766E', lw=2.2, ls='-', alpha=0.85, zorder=3)
    ax.annotate('', xy=(sx + math.cos(syaw) * 0.65, sy + math.sin(syaw) * 0.65), xytext=(sx, sy), arrowprops=dict(arrowstyle='->', color='#0F766E', lw=1.8), zorder=4)

def render_replay(replay_or_path: dict | str | Path, out_mp4: str | Path, v_max_color: float=3.2, snap_out: str | Path | None=None) -> Path:
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection
    from matplotlib.colors import LinearSegmentedColormap, Normalize
    plt.rcParams['font.sans-serif'] = ['Microsoft YaHei', 'SimHei', 'PingFang SC', 'Noto Sans CJK SC', 'DejaVu Sans']
    plt.rcParams['axes.unicode_minus'] = False
    if isinstance(replay_or_path, (str, Path)):
        data = json.loads(Path(replay_or_path).read_text(encoding='utf-8'))
    else:
        data = replay_or_path
    frames = data.get('frames', [])
    if not frames:
        raise ValueError('回放模板中没有帧数据 (frames 为空)')
    tr = T.load(data['track'])
    cp = CarParams()
    fps = int(data.get('fps', 20))
    out_path = Path(out_mp4)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    BG = '#F7F9FC'
    CARD = '#FFFFFF'
    BORDER = '#CBD5E1'
    INK = '#0F172A'
    MUTED = '#64748B'
    speed_cmap = LinearSegmentedColormap.from_list('track_speed', ['#2563EB', '#06B6D4', '#10B981', '#F59E0B', '#EF4444'])
    speed_norm = Normalize(vmin=0.0, vmax=max(1.8, float(v_max_color)))
    W, H, dpi = (1280, 720, 100)
    fig = plt.figure(figsize=(W / dpi, H / dpi), dpi=dpi, facecolor=BG)
    gs = fig.add_gridspec(3, 2, width_ratios=[1.32, 1.0], hspace=0.44, wspace=0.16, left=0.042, right=0.955, top=0.875, bottom=0.075)
    status_ok = bool(data.get('ok', False))
    badge_txt = f"PASS  {data['score_time']:.2f}s" if status_ok else f"{str(data['result']).upper()}  {data['progress_m']:.1f}m"
    badge_fc = '#DCFCE7' if status_ok else '#FEE2E2'
    badge_ec = '#16A34A' if status_ok else '#DC2626'
    badge_fg = '#15803D' if status_ok else '#B91C1C'
    fig.text(0.042, 0.942, f"Cone Track Replay  |  [{data['group']}] {data['track']}  (seed {data['seed']})", fontsize=13.5, fontweight='bold', color=INK, va='center')
    fig.text(0.955, 0.942, badge_txt, fontsize=10.5, fontweight='bold', color=badge_fg, va='center', ha='right', bbox=dict(boxstyle='round,pad=0.35', fc=badge_fc, ec=badge_ec, lw=1.2))
    ax_map = fig.add_subplot(gs[:, 0])
    ax_map.set_facecolor(CARD)
    for sp in ax_map.spines.values():
        sp.set_edgecolor(BORDER)
        sp.set_linewidth(1.1)
    if len(tr.hit_cells):
        ax_map.scatter(tr.hit_cells[:, 0], tr.hit_cells[:, 1], c=tr.hit_cells[:, 2], cmap='Greys', vmin=0.0, vmax=1.15, s=7, marker='s', alpha=0.45, edgecolors='none', zorder=1)
    for poly in (tr.outer, tr.inner):
        p2 = np.vstack([poly, poly[:1]])
        ax_map.plot(p2[:, 0], p2[:, 1], color='#94A3B8', lw=1.2, alpha=0.85, zorder=2)
    for a, b in tr.tape if tr.tape is not None else []:
        ax_map.plot([a[0], b[0]], [a[1], b[1]], color='#EAB308', lw=2.8, ls='--', zorder=3)
    _draw_start_arrow(ax_map, tr.start)
    ax_map.scatter(tr.cones[:, 0], tr.cones[:, 1], c='#F97316', s=26, edgecolors='#FFFFFF', lw=0.5, zorder=4, label='锥桶')
    ax_map.plot([], [], color='#EAB308', lw=2.5, ls='--', label='黄胶带 V')
    allp = np.vstack([tr.outer, tr.inner, tr.cones])
    ax_map.set_xlim(allp[:, 0].min() - 1.3, allp[:, 0].max() + 1.3)
    ax_map.set_ylim(allp[:, 1].min() - 1.5, allp[:, 1].max() + 1.5)
    ax_map.set_aspect('equal', adjustable='box')
    ax_map.set_xlabel('X (m)', fontsize=8.5, color=MUTED)
    ax_map.set_ylabel('Y (m)', fontsize=8.5, color=MUTED)
    ax_map.tick_params(colors=MUTED, labelsize=8)
    ax_map.grid(True, color='#E2E8F0', lw=0.7)
    ax_map.set_title('赛道轨迹（路径按车速着色）与实时雷达观测', fontsize=10.5, fontweight='bold', color=INK, loc='left', pad=8)
    scan_scat = ax_map.scatter([], [], c='#0EA5E9', s=7, alpha=0.78, zorder=5, label='雷达回波')
    path_lc = LineCollection([], cmap=speed_cmap, norm=speed_norm, linewidths=2.8, capstyle='round', zorder=6)
    ax_map.add_collection(path_lc)
    car_fill, = ax_map.fill([], [], facecolor='#1E293B', edgecolor='#0F172A', lw=1.4, alpha=0.92, zorder=8)
    car_nose, = ax_map.plot([], [], color='#38BDF8', lw=2.2, zorder=9)
    sm = plt.cm.ScalarMappable(cmap=speed_cmap, norm=speed_norm)
    sm.set_array([])
    cax = ax_map.inset_axes([0.025, 0.045, 0.34, 0.026])
    cbar = fig.colorbar(sm, cax=cax, orientation='horizontal')
    cbar.ax.xaxis.set_ticks_position('top')
    cbar.ax.xaxis.set_label_position('top')
    cbar.set_label('车速着色 (m/s)', fontsize=7.6, color=INK, labelpad=3)
    cbar.ax.tick_params(labelsize=7, colors=MUTED, length=2, pad=1)
    cbar.outline.set_edgecolor(BORDER)
    ax_map.legend(loc='lower right', fontsize=7.8, framealpha=0.95, facecolor=CARD, edgecolor=BORDER, ncol=3)
    hud_box = ax_map.text(0.02, 0.975, '', transform=ax_map.transAxes, va='top', ha='left', fontsize=8.4, family='monospace', color=INK, bbox=dict(boxstyle='round,pad=0.35', fc='#FFFFFF', ec=BORDER, alpha=0.94), zorder=11)
    brake_badge = ax_map.text(0.98, 0.975, '● BRAKE', transform=ax_map.transAxes, va='top', ha='right', fontsize=8.8, fontweight='bold', color='#B91C1C', bbox=dict(boxstyle='round,pad=0.28', fc='#FEE2E2', ec='#EF4444', lw=1.0), visible=False, zorder=12)
    drop_badge = ax_map.text(0.98, 0.895, '▲ LIDAR DROP', transform=ax_map.transAxes, va='top', ha='right', fontsize=8.8, fontweight='bold', color='#9A3412', bbox=dict(boxstyle='round,pad=0.28', fc='#FFEDD5', ec='#F97316', lw=1.0), visible=False, zorder=12)
    ts = np.array([f[0] for f in frames], float)
    xs = np.array([f[1] for f in frames], float)
    ys = np.array([f[2] for f in frames], float)
    yaws = np.array([f[3] for f in frames], float)
    vs = np.array([f[4] for f in frames], float)
    w_act = np.array([f[5] for f in frames], float)
    servos = np.array([f[6] for f in frames], float)
    escs = np.array([f[7] for f in frames], float)
    rpms = np.array([f[8] for f in frames], float)
    gzs = np.array([f[9] for f in frames], float)
    drops = np.array([f[10] for f in frames], bool)
    n_valids = np.array([f[11] for f in frames], int)
    v_odo = rpms / 60.0 * (2.0 * math.pi * 0.032)

    def _style_card(ax, title):
        ax.set_facecolor(CARD)
        for sp in ax.spines.values():
            sp.set_edgecolor(BORDER)
            sp.set_linewidth(1.0)
        ax.tick_params(colors=MUTED, labelsize=8)
        ax.grid(True, color='#E2E8F0', lw=0.7)
        ax.set_title(title, fontsize=9.6, fontweight='bold', color=INK, loc='left', pad=5)
    ax1 = fig.add_subplot(gs[0, 1])
    _style_card(ax1, '① 车速与里程计（m/s）')
    l1_v, = ax1.plot([], [], color='#2563EB', lw=1.9, label='实际车速 v')
    l1_o, = ax1.plot([], [], color='#EF4444', lw=1.2, ls='--', alpha=0.85, label='里程计换算')
    l1_brk = ax1.scatter([], [], c='#EF4444', marker='s', s=14, zorder=5, label='刹车区')
    v_top_y = max(2.2, float(vs.max()) * 1.18)
    ax1.set_ylim(-0.08, v_top_y)
    ax1.set_ylabel('m/s', fontsize=8.2, color=MUTED)
    ax1.legend(loc='upper left', fontsize=7.4, ncol=3, framealpha=0.92, facecolor=CARD, edgecolor=BORDER)
    ax2 = fig.add_subplot(gs[1, 1])
    _style_card(ax2, '② 控制输入：电调 PWM & 舵机刻度')
    ax2_r = ax2.twinx()
    ax2_r.spines['right'].set_edgecolor(BORDER)
    ax2_r.tick_params(colors='#0284C7', labelsize=8)
    l2_esc, = ax2.plot([], [], color='#EA580C', lw=1.6, label='esc PWM')
    l2_srv, = ax2_r.plot([], [], color='#0284C7', lw=1.4, label='servo 刻度')
    ax2.axhline(1540, color='#94A3B8', ls=':', lw=0.8)
    ax2.axhline(1470, color='#EF4444', ls=':', lw=0.8)
    ax2.set_ylim(1445, 1700)
    ax2_r.set_ylim(15, 148)
    ax2.set_ylabel('PWM', fontsize=8.2, color='#EA580C')
    ax2_r.set_ylabel('servo', fontsize=8.2, color='#0284C7')
    ax2.legend([l2_esc, l2_srv], ['esc PWM', 'servo 刻度'], loc='lower left', fontsize=7.4, ncol=2, framealpha=0.92, facecolor=CARD, edgecolor=BORDER)
    ax3 = fig.add_subplot(gs[2, 1])
    _style_card(ax3, '③ 横摆角速度（IMU）与雷达掉帧 / 回波数')
    ax3_r = ax3.twinx()
    ax3_r.spines['right'].set_edgecolor(BORDER)
    ax3_r.tick_params(colors='#0EA5E9', labelsize=8)
    l3_w, = ax3.plot([], [], color='#0F172A', lw=1.5, label='实际横摆 ω')
    l3_gz, = ax3.plot([], [], color='#10B981', lw=1.1, alpha=0.85, label='IMU gyro_z')
    l3_nv, = ax3_r.plot([], [], color='#0EA5E9', lw=1.0, alpha=0.55, label='有效回波数')
    l3_drp = ax3.scatter([], [], c='#F97316', marker='v', s=24, zorder=6, label='Lidar 掉帧')
    ax3.set_ylim(-2.2, 2.2)
    ax3_r.set_ylim(0, 1750)
    ax3.set_ylabel('rad/s', fontsize=8.2, color=MUTED)
    ax3_r.set_ylabel('点数', fontsize=8.2, color='#0EA5E9')
    ax3.set_xlabel('时间 t (s)', fontsize=8.5, color=MUTED)
    ax3.legend([l3_w, l3_gz, l3_nv, l3_drp], ['实际 ω', 'IMU gz', '回波数', '掉帧'], loc='lower left', fontsize=7.2, ncol=4, framealpha=0.92, facecolor=CARD, edgecolor=BORDER)
    ffmpeg = shutil.which('ffmpeg')
    proc = None
    cv_writer = None
    if ffmpeg:
        proc = subprocess.Popen([ffmpeg, '-y', '-f', 'rawvideo', '-vcodec', 'rawvideo', '-s', f'{W}x{H}', '-pix_fmt', 'rgba', '-r', str(fps), '-i', '-', '-an', '-vcodec', 'libx264', '-pix_fmt', 'yuv420p', '-preset', 'fast', '-crf', '20', '-movflags', '+faststart', str(out_path)], stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    else:
        import cv2
        cv_writer = cv2.VideoWriter(str(out_path), cv2.VideoWriter_fourcc(*'mp4v'), float(fps), (W, H))
    WIN = 6.5
    snap_idx = min(len(frames) - 1, max(0, int(len(frames) * 0.65)))
    for i in range(len(frames)):
        t_now = ts[i]
        if i >= 1:
            pts = np.column_stack([xs[:i + 1], ys[:i + 1]])
            segs = np.stack([pts[:-1], pts[1:]], axis=1)
            path_lc.set_segments(segs)
            path_lc.set_array(0.5 * (vs[:i] + vs[1:i + 1]))
        spts = frames[i][12]
        if spts:
            scan_scat.set_offsets(np.asarray(spts, float))
            scan_scat.set_alpha(0.22 if drops[i] else 0.78)
        else:
            scan_scat.set_offsets(np.zeros((0, 2)))
        poly = _car_poly(xs[i], ys[i], yaws[i], cp)
        car_fill.set_xy(poly)
        car_nose.set_data([xs[i], xs[i] + math.cos(yaws[i]) * (cp.length - cp.rear_overhang + 0.14)], [ys[i], ys[i] + math.sin(yaws[i]) * (cp.length - cp.rear_overhang + 0.14)])
        braking = escs[i] <= 1500.0
        hud_box.set_text(f'TIME  {t_now:5.2f} s   |  SPEED  {vs[i]:4.2f} m/s\nPWM   {escs[i]:5.0f}     |  SERVO  {servos[i]:5.1f}\nRPM   {rpms[i]:5.0f}     |  SCAN   {n_valids[i]:4d}/1667')
        brake_badge.set_visible(bool(braking))
        drop_badge.set_visible(bool(drops[i]))
        t0 = max(0.0, t_now - WIN)
        j0 = int(np.searchsorted(ts, t0))
        sl = slice(j0, i + 1)
        t_seg = ts[sl]
        l1_v.set_data(t_seg, vs[sl])
        l1_o.set_data(t_seg, v_odo[sl])
        bm = escs[sl] <= 1500.0
        l1_brk.set_offsets(np.column_stack([t_seg[bm], vs[sl][bm]]) if bm.any() else np.zeros((0, 2)))
        l2_esc.set_data(t_seg, escs[sl])
        l2_srv.set_data(t_seg, servos[sl])
        l3_w.set_data(t_seg, w_act[sl])
        l3_gz.set_data(t_seg, gzs[sl])
        l3_nv.set_data(t_seg, n_valids[sl])
        dm = drops[sl]
        l3_drp.set_offsets(np.column_stack([t_seg[dm], np.full(int(dm.sum()), 1.92)]) if dm.any() else np.zeros((0, 2)))
        x_hi = max(WIN, t_now + 0.15)
        x_lo = x_hi - WIN
        for ax in (ax1, ax2, ax3):
            ax.set_xlim(x_lo, x_hi)
        fig.canvas.draw()
        rgba = np.asarray(fig.canvas.buffer_rgba())
        if proc is not None:
            proc.stdin.write(rgba.tobytes())
        else:
            cv_writer.write(rgba[:, :, 2::-1].copy())
        if snap_out is not None and i == snap_idx:
            fig.savefig(Path(snap_out), dpi=dpi)
    plt.close(fig)
    if proc is not None:
        proc.stdin.close()
        err = proc.stderr.read().decode('utf-8', errors='ignore')
        rc = proc.wait()
        if rc != 0:
            raise RuntimeError(f'ffmpeg failed ({rc}): {err[-300:]}')
    elif cv_writer is not None:
        cv_writer.release()
    return out_path

def main(argv=None):
    ap = argparse.ArgumentParser(description='使用浅色速度着色模板将 replay.json 渲染为 MP4 视频')
    ap.add_argument('replay', help='accept --replay 导出的 *.replay.json 文件')
    ap.add_argument('-o', '--out', default='', help='输出 MP4 路径 (默认与输入同目录同名 .mp4)')
    ap.add_argument('--vmax', type=float, default=3.2, help='路径速度着色上限 m/s')
    a = ap.parse_args(argv)
    src = Path(a.replay)
    dst = Path(a.out) if a.out else src.with_suffix('.mp4')
    p = render_replay(src, dst, v_max_color=a.vmax)
    print(f'Rendered video: {p}')
if __name__ == '__main__':
    main()
