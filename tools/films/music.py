"""Four short pieces, one for each film. python music.py <folder> [name]"""
import json, subprocess, sys, os, random
import imageio_ffmpeg
out = sys.argv[1]; only = sys.argv[2] if len(sys.argv) > 2 else None
os.chdir(out)
FF = imageio_ffmpeg.get_ffmpeg_exe()
# seconds, tempo, chords as (bass, notes), sounds, drums from bar, how busy
P = {
 'save':    (30.0, 112, [(33,(57,60,64)),(29,(57,60,65)),(36,(55,60,64)),(31,(55,59,62))], 'Two worlds, one breath', 'Night bus', 'Metal', 2, 1.0),
 'machine': (21.0,  88, [(38,(57,62,65)),(34,(58,62,65)),(41,(57,60,65)),(36,(55,60,64))], 'Frost on the bridge', 'Glass cutter', 'Tight birch', 2, 0.5),
 'play':    (30.0, 124, [(40,(59,64,67)),(36,(60,64,67)),(43,(59,62,67)),(38,(57,62,66))], 'They sing without words', 'Paper aeroplane', 'Rock', 1, 1.0),
 'learn':   (30.0, 100, [(36,(60,63,67)),(32,(60,63,68)),(39,(58,63,67)),(34,(58,62,65))], 'Slow curtain', 'Rubber room', 'Oak, loud', 1, 0.7),
}
for name, (secs, bpm, chords, pad, pluck, kit, start, busy) in P.items():
    if only and name != only: continue
    r = random.Random(name); b = 60 / bpm; bar = 4 * b
    ev = {k: [] for k in ('pad', 'pluck', 'bass', 'kick')}
    n = lambda k, t, d, key, v: t < secs - 0.4 and ev[k].extend([[round(t, 4), 'on', key, round(v, 2)], [round(min(t + d, secs - 0.2), 4), 'off', key]])
    bars = int(secs / bar) + 1
    for i in range(bars):
        t, (low, ch), last = i * bar, chords[i % 4], (i + 1) * bar > secs - 0.6 * bar
        for k in ch: n('pad', t, bar * 0.98, k, 0.55)
        if last:
            n('bass', t, bar, low, 0.8); n('kick', t, 0.3, 36, 0.9); n('kick', t, 0.9, 49, 0.6); continue
        grow = min(1.0, 0.45 + 0.09 * i)
        for s in range(16):
            if (s % 4 == 0 or r.random() < 0.55 * busy) and i >= 1:
                n('pluck', t + s * b / 4, b * 0.22, ch[(s * 2 + i) % 3] + 12 * (1 + (s % 8 == 6)), grow * (0.75 if s % 4 == 0 else 0.5))
        if i >= start:
            for s in ((0, 3, 6, 10, 12) if busy > 0.8 else (0, 6, 8)): n('bass', t + s * b / 4, b * 0.42, low, 0.8)
            for q in range(4): n('kick', t + q * b, 0.2, 36, 0.85) if busy > 0.8 or q % 2 == 0 else None
            for q in (1, 3): n('kick', t + q * b, 0.2, 38, 0.65)
            for s in range(8): n('kick', t + s * b / 2, 0.1, 42, 0.28 + 0.14 * (s % 2))
    for k in ev: ev[k].sort(key=lambda e: (e[0], e[1] == 'on'))
    f = lambda k: f'{name}-{k}.wav'
    score = {'seconds': secs, 'steps': [[
        {'plugin': 'cloudwright', 'preset': pad, 'out': f('pad'), 'events': ev['pad']},
        {'plugin': 'analogwright', 'preset': pluck, 'out': f('pluck'), 'events': ev['pluck']},
        {'plugin': 'lowwright', 'preset': 'Straight into the desk', 'out': f('bass'), 'events': ev['bass']},
        {'plugin': 'drumwright', 'preset': kit, 'out': f('kick'), 'events': ev['kick']}],
        [{'plugin': 'hallwright', 'input': f('pluck'), 'out': f('pluckhall')}]]}
    json.dump(score, open(f'{name}.json', 'w'))
    subprocess.run(['wright-score', 'play', f'{name}.json'], check=True)
    ins = sum((['-i', f(k)] for k in ('pad', 'pluck', 'pluckhall', 'bass', 'kick')), [])
    g = f'[0]volume=0.5[a];[1]volume=0.35[b];[2]volume=0.25[c];[3]volume=0.7[d];[4]volume=0.7[e];[a][b][c][d][e]amix=inputs=5:normalize=0,loudnorm=I=-15:TP=-1.5,afade=t=out:st={secs-1.2}:d=1.2'
    subprocess.run([FF, '-y', '-loglevel', 'error', *ins, '-filter_complex', g, '-ar', '48000', f'{name}.wav'], check=True)
