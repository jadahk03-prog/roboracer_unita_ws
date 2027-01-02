"""report.md (Korean) and summary.json."""
import json

import numpy as np

LEVEL = {'low': '낮음(미사용)', 'medium': '보통', 'high': '높음'}


def num(x, digits=2):
    return '-' if x is None or not np.isfinite(x) else f'{x:.{digits}f}'


def table(head, rows):
    return ['| ' + ' | '.join(head) + ' |', '|' + '---|' * len(head),
            *('| ' + ' | '.join(str(c) for c in r) + ' |' for r in rows), '']


def speed_rows(rows):
    return table(['속도 [m/s]', '이벤트', '표본', '재현된 값', '중앙값', '최대', '±95 %', '신뢰도'],
                 [[num(r['v']), r['events'], r['samples'], num(r['value']),
                   num(r['median']), num(r['max']), num(r['ci95']),
                   LEVEL[r['confidence']]] for r in rows])


def span(rows):
    good = [r['v'] for r in rows if r['confidence'] != 'low']
    return f'{min(good):.2f}~{max(good):.2f} m/s' if good else '없음'


def bags_part(result):
    out = ['## 1. 데이터', '']
    for bag, run in zip_runs(result):
        out.append(f'- **{run.name}**: {run.t[-1] - run.t[0]:.0f} s, '
                   f'최고 {np.nanmax(run.v):.2f} m/s')
        if bag.missing:
            out.append('  - 없는 토픽: ' + ', '.join(sorted(set(bag.missing))))
        out += [f'  - {n}' for n in run.notes]
        m = run.mounting
        if m and m['used_extra']:
            out.append(f"  - **IMU 방향 불일치**: URDF yaw {m['urdf_yaw_deg']}°로는 바퀴 "
                       f"가속도와 맞지 않아 {m['used_extra']}° 더 돌려 분석했습니다. "
                       'URDF는 바꾸지 않았습니다. 차를 손으로 앞으로 밀어 확인하세요.')
        elif m and not m['conclusive']:
            out.append('  - IMU 장착 방향을 이 데이터로는 확인할 수 없습니다.')
    out += [f'- 제외: {s}' for s in result['skipped']]
    return out + ['']


def zip_runs(result):
    by_name = {b.name: b for b in result['bags']}
    return [(by_name[r.name], r) for r in result['runs']]


def accel_part(result):
    a, c = result['accel'], result['accel']['ceiling']
    out = ['## 2. 직선 가속 (ax_max_machines)', '',
           f"이벤트 {a['events']}개. 쓸 수 있는 구간: {span(a['table'])}. "
           '값은 측정 가속도에 항력을 더한 것입니다.', '', *speed_rows(a['table'])]
    if c and c['suspected']:
        out += [f"**주의:** 속도와 관계없이 약 {c['erpm_per_s']:.0f} ERPM/s에서 가속이 "
                f"잘리고, 그때 모터 전류는 {c['current']:.0f} A(최대 "
                f"{c['peak_current']:.0f} A)뿐입니다. 모터 한계가 아니라 VESC 속도 제어의 "
                '램프 설정으로 의심됩니다. VESC Tool에서 확인하기 전에는 이 표를 차량 '
                '한계로 보지 마세요.', '']
        if c['full_current_accel']:
            out += [f"최대 전류가 흐른 구간({c['full_current_events']}회)의 가속도는 "
                    f"{c['full_current_accel']:.1f} m/s²였습니다.", '']
    b = result['battery']
    if b:
        out += [f"배터리: 무부하 추정 {b['rest_voltage']:.2f} V, 강하 "
                f"{1000 * b['resistance']:.0f} mΩ, 최저 {b['min_voltage']:.2f} V, "
                f"최대 입력 {b['max_input']:.0f} A.", '']
    for s in result['stalls']:
        out.append(f"- **막힌 채 통전**: {s['run']} {s['t']:.1f} s부터 "
                   f"{s['seconds']:.1f} s 동안 {s['current']:.0f} A. 모터 과열 위험.")
    return out + ['']


def brake_part(result):
    b = result['brake']
    out = ['## 3. 제동 (b_ax_max_machines)', '',
           f"능동 제동 이벤트 {b['events']}개. 쓸 수 있는 구간: {span(b['table'])}. "
           '양수 감속도에서 항력을 뺀 값입니다.', '', *speed_rows(b['table'])]
    if b['coasting']:
        out += ['타력 주행(항력 포함 감속도):', '', *speed_rows(b['coasting'])]
    if b['stops']:
        pick = lambda k: np.array([s[k] for s in b['stops']])
        slid = sum(s['slipped'] for s in b['stops'])
        out += [f"감속 명령 {len(b['stops'])}회: 지연 중앙값 "
                f"{1000 * np.median(pick('delay')):.0f} ms, 최대 "
                f"{1000 * pick('delay').max():.0f} ms. 바퀴가 미끄러진 감속 {slid}회.", '',
                '가장 빠른 속도에서 시작한 다섯 번:', '',
                *table(['시작', '끝', '지연 [ms]', '거리 [m]', '평균 감속 [m/s²]', '바퀴 미끄럼'],
                       [[num(s['v_from']), num(s['v_to']), f"{1000 * s['delay']:.0f}",
                         num(s['distance']), num(s['decel']),
                         '예' if s['slipped'] else '']
                        for s in sorted(b['stops'], key=lambda s: -s['v_from'])[:5]]),
                '바퀴 속도로 잰 값입니다. 미끄러진 경우 실제 감속은 더 작고 거리는 더 깁니다.', '']
    return out


def lateral_part(result):
    lat, p = result['lateral'], result['lateral']['pooled']
    out = ['## 4. 횡방향과 ggv', '',
           '관측값은 차가 실제로 낸 값일 뿐 한계가 아닙니다. 조향을 더 해도 yaw rate가 '
           '늘지 않은 구간이 서로 다른 이벤트에서 반복될 때만 한계로 봅니다.', '',
           '**왼쪽**', '', *speed_rows(lat['left']), '**오른쪽**', '',
           *speed_rows(lat['right'])]
    if p['events']:
        out += [f"언더스티어 이벤트 {p['events']}회, 그때 횡가속도 중앙값 "
                f"{p['median']:.1f} m/s² (범위 {p['low']:.1f}~{p['high']:.1f}).", '']
    else:
        out += ['언더스티어가 관측되지 않았습니다. 횡방향 한계는 알 수 없습니다.', '']
    out += table(['bag', 'v·yaw rate 대 IMU 기울기', '상관', 'RMS 차 [m/s²]', '조향 대비 yaw 이득'],
                 [[c['run'], num(c['slope']), num(c['correlation']), num(c['rms']),
                   num(c['yaw_gain'])] for c in lat['imu_check']])
    out += ['yaw 이득이 1에서 멀면 서보 조향각 보정이 맞지 않는 것입니다.', '']
    if result['understeer_path']:
        out += ['경로 횡오차 평균 [m]:', '', *table(
            ['bag', '언더스티어 [s]', '언더스티어 중', '그 외'],
            [[u['run'], num(u['seconds'], 1), num(u['understeer'], 3), num(u['rest'], 3)]
             for u in result['understeer_path']])]
    if result['ggv']:
        out += ['ggv 행 후보:', '', *table(
            ['속도', 'ax(제동)', 'ay', 'ay 근거', '관측 ay', '이벤트', '신뢰도'],
            [[num(r['v']), num(r['ax']), num(r['ay']),
              '한계' if r['ay_source'] == 'limit' else '관측(하한)',
              num(r['ay_observed']), r['events'], LEVEL[r['confidence']]]
             for r in result['ggv']])]
    return out


def onset_text(o):
    if o['found']:
        return f"{o['found'][0]:.1f}~{o['found'][1]:.1f} m/s²부터"
    return o['reason'] or '-'


def lidar_part(result, cfg):
    out = ['## 5. 피칭과 LiDAR', '']
    p = result['pitch']
    if p:
        out += [f"가속 1 m/s²당 앞이 {p['slope_deg']:.2f}° 들립니다 "
                f"(상관 {p['correlation']:.2f}, 표본 {p['samples']}).", '']
    rate = lambda r, k: f"{r[k]['rms']:.1f} / {r[k]['p99']:.1f}" if r[k] else '-'
    out += ['차체 좌표 각속도, RMS / 99 % [°/s]:', '',
            *table(['bag', 'roll', 'pitch', 'yaw'],
                   [[r['run'], *(rate(r, k) for k in ('roll', 'pitch', 'yaw'))]
                    for r in result['rates']])]
    data = result['lidar']
    out += [f'- LiDAR 분석 제외: {s}' for s in result['lidar_skipped']]
    if not data:
        return out + ['LiDAR 분석은 하지 않았습니다.', '']
    wall, h = cfg['lidar']['wall_height'], data['lidar_height']
    drop = [f'{d} m: {np.degrees(np.arctan2(wall - h, d)):.2f}°' for d in (2, 3, 5, 8)]
    out += [f'LiDAR 높이 {h:.4f} m, 벽 {wall:.2f} m. 수평에서 이만큼 들리면 벽을 넘습니다: '
            + ', '.join(drop) + '.', '',
            '유실은 지도상 벽이 있어야 할 거리보다 멀게 측정된 빔입니다. inf를 유실로 '
            '세지 않았고, 지도에 벽이 없는 방향은 뺐으며, 같은 위치의 비가속 시 유실을 '
            '뺐습니다.', '',
            f"- 전방 ±{data['narrow'][5:]}° 벽 유실 증가: **{onset_text(data['detection'])}**",
            f"- 측면(대조군): {onset_text(data['side'])}",
            f"- 위치추정 튐 증가: **{onset_text(data['localisation'])}**", '']
    for key, label in (('calm', '비가속'), ('hard', '1.5 m/s² 초과')):
        tilt = data['tilt'][key]
        if tilt:
            out.append(f"- {label}: {tilt['distance']:.1f} m에서 빔 절반이 벽을 놓침. "
                       f"약 {tilt['tilt_deg']:.1f}° 들린 것과 같음(추정)")
    out += ['', *table(['벽 거리 [m]', '비가속 유실', '가속 유실'],
                       [[f"{r['lo']}~{r['hi']}", num(100 * r['calm'], 0) + ' %',
                         num(100 * r['hard'], 0) + ' %'] for r in data['distance']
                        if np.isfinite(r['calm']) or np.isfinite(r['hard'])])]
    rows = []
    for name, part in data['bags'].items():
        for sector, c in part['correlations'].items():
            s = part['sectors'][sector]
            rows.append([name, sector, num(100 * np.nanmean(s['valid']), 0) + ' %',
                         num(100 * np.nanmean(s['lost']), 0) + ' %', num(c['accel']),
                         num(c['pitch']), num(c['jump']), num(c.get('tracking'))])
    out += table(['bag', '영역', '유효 빔', '벽 유실', '유실-가속', '유실-피치',
                  '유실-MCL 튐', '유실-경로 오차'], rows)
    return out + ['마지막 네 열은 상관계수입니다. 상관은 원인을 증명하지 않습니다.', '']


def command_part(result):
    rows = []
    for c in result['commands']:
        rows.append([c['run'], c['pairs'], c['unpaired'],
                     num(100 * c['held_back'], 1) + ' %' if 'held_back' in c else '-',
                     num(c.get('max_held_back')), num(c.get('max_rise_raw'), 0),
                     num(c.get('max_rise_out'), 0)])
    if not rows:
        return []
    return ['## 6. 제어기 명령과 mux 출력', '', *table(
        ['bag', '짝지은 명령', '짝 없음', '리미터가 낮춘 비율', '최대 차 [m/s]',
         '원본 최대 상승 [m/s²]', '출력 최대 상승 [m/s²]'], rows)]


def write(result, cfg, folder, status, figures):
    v = result['vehicle']
    out = ['# 차량 동역학 분석', '',
           f'질량 {v.mass} kg, 항력계수 {v.drag}, v_max {v.v_max} m/s, '
           f'ERPM 계수 {v.gain}, 휠베이스 {v.wheelbase} m (모두 차량 설정 파일에서 읽음)', '',
           *bags_part(result), *accel_part(result), *brake_part(result),
           *lateral_part(result), *lidar_part(result, cfg), *command_part(result),
           '## 7. CSV 후보', '']
    for name, state, problems in status:
        out.append(f'- {name}: {state}')
        out += [f'  - 주의: {p}' for p in problems]
    out += ['', '## 8. 그림', '', *(f'![{n}]({n})\n' for n in figures)]
    (folder / 'report.md').write_text('\n'.join(out) + '\n')
    (folder / 'summary.json').write_text(
        json.dumps(clean(summary(result)), indent=1, ensure_ascii=False) + '\n')


def summary(result):
    data = result['lidar']
    drop = lambda d, *keys: {k: x for k, x in d.items() if k not in keys}
    return dict(
        bags=[r.name for r in result['runs']], skipped=result['skipped'],
        mounting={r.name: r.mounting for r in result['runs']},
        accel=drop(result['accel'], 'used'), brake=drop(result['brake'], 'used'),
        lateral=drop(result['lateral'], 'used'), ggv=result['ggv'],
        battery=result['battery'], stalls=result['stalls'], pitch=result['pitch'],
        rates=result['rates'], commands=result['commands'],
        understeer_path=result['understeer_path'],
        lidar=data and dict(drop(data, 'bags'), bags={
            name: {k: part[k] for k in ('geometry', 'correlations', 'lost_pose',
                                        'accel_jump', 'onset_detection', 'onset_side',
                                        'onset_localisation')}
            for name, part in data['bags'].items()}))


def clean(x):
    """Plain JSON: numpy types unpacked, nan as null."""
    if isinstance(x, dict):
        return {str(k): clean(y) for k, y in x.items()}
    if isinstance(x, (list, tuple, np.ndarray)):
        return [clean(y) for y in x]
    if isinstance(x, (bool, np.bool_)):
        return bool(x)
    if isinstance(x, (int, np.integer)):
        return int(x)
    if isinstance(x, (float, np.floating)):
        return float(x) if np.isfinite(x) else None
    return x
