"""Compare learning and grant planning with the receiver planner from 2133815."""

from pathlib import Path
import os, re, shlex, subprocess, tempfile
here = Path(__file__).resolve().parent
root = here.parents[2]
source = subprocess.check_output(['git', 'show', '2133815:src/connection/relay_coord.c'], cwd=root).decode()
source = source[:source.index('bool relay_coord_direct_ready')] + source[source.index('bool relay_coord_is_capable'):]
# Omit the old diagnostic copies when building against the current plan layout.
source = source.replace('\t\t\t*relay_plan_watch(p, age) = *w;\n', '').replace('\t\t\tp->valid |= 1U << age;\n', '')
# Adapt the reference to the current state layout without changing its expiry policy.
source = source.replace('memset(rc->peer, 0, sizeof(rc->peer));',
    'memset(rc->peer, 0, sizeof(rc->peer));\n\tmemset(rc->peer_evidence_ms, 0, sizeof(rc->peer_evidence_ms));')
source = source.replace('memset(&rc->peer[i][id], 0, sizeof(rc->peer[i][id]));',
    'memset(&rc->peer[i][id], 0, sizeof(rc->peer[i][id]));\n\t\trc->peer_evidence_ms[id][i] = rc->peer_evidence_ms[i][id] = 0;')
source = source.replace('rc_peer_expire(struct rc_peer *p, uint32_t now)',
    'rc_peer_expire(struct rc_peer *p, uint32_t *stamp, uint32_t now)')
source = source.replace('now - p->evidence_ms', 'now - *stamp').replace(
    'memset(p, 0, sizeof(*p));', 'memset(p, 0, sizeof(*p));\n\t\t*stamp = 0;')
source = source.replace('rc_peer_expire(&rc->peer[helper][child], now)',
    'rc_peer_expire(&rc->peer[helper][child], &rc->peer_evidence_ms[helper][child], now)').replace(
    'rc_peer_expire(p, now)', 'rc_peer_expire(p, &rc->peer_evidence_ms[h][child], now)').replace(
    'p->evidence_ms = now', 'rc->peer_evidence_ms[h][child] = now')
source = source.replace('void relay_learn_snapshot_tick(struct rc_learn_snapshot *rc, uint32_t now)',
    'static void baseline_snapshot_tick(struct rc_learn_snapshot *rc, uint32_t stamp[RC_MAX][RC_MAX], uint32_t now)').replace(
    'rc_peer_expire(&rc->peer[h][c], now)', 'rc_peer_expire(&rc->peer[h][c], &stamp[h][c], now)').replace(
    'relay_learn_snapshot_tick(&s, now)', 'baseline_snapshot_tick(&s, rc->peer_evidence_ms, now)')
source = source.encode()
with tempfile.TemporaryDirectory() as directory:
    p = Path(directory)
    (p / 'old.c').write_bytes(source)
    names = sorted(set(re.findall(rb'\brelay_(?:coord|learn_snapshot|plan_snapshot|stage)_\w+\b', source)))
    (p / 'rename.h').write_text('\n'.join('#define '+n.decode()+' baseline_'+n.decode() for n in names)+'\n')
    cc = shlex.split(os.environ.get('CC', 'cc'))
    flags = ['-std=c11', '-O1', '-g', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined',
             '-I'+str(root / 'src/connection')]
    subprocess.run(cc+flags+['-include', str(p/'rename.h'), '-c', str(p/'old.c'), '-o', str(p/'old.o')], check=True)
    subprocess.run(cc+flags+[str(here/'test_snapshot_equivalence.c'), str(root/'src/connection/relay_coord.c'),
                             str(p/'old.o'), '-o', str(p/'test')], check=True)
    subprocess.run([str(p/'test')], check=True)
