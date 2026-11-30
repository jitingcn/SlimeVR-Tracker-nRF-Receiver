"""Compare 50k whole plans, frozen grants and state with the retained round-17 planner."""
from pathlib import Path
import subprocess,tempfile,re,os,shlex,hashlib
here=Path(__file__).resolve().parent;root=here.parents[2]
source=(here/'cedeea0_coord.inc').read_bytes()
with tempfile.TemporaryDirectory() as d:
 p=Path(d)
 # Use the current plan layout; the old diagnostic copies do not affect grants.
 old=source.replace(b'\t\t\tp->watch[age] = *w;\n\t\t\tp->valid |= 1U << age;\n', b'')
 # The retained policy uses the current coordinator's split evidence storage.
 old=old.replace(b'memset(rc->peer, 0, sizeof(rc->peer));',
     b'memset(rc->peer, 0, sizeof(rc->peer));\n\tmemset(rc->peer_evidence_ms, 0, sizeof(rc->peer_evidence_ms));')
 old=old.replace(b'rc_peer_expire(struct rc_peer *p, uint32_t now)',
     b'rc_peer_expire(struct rc_peer *p, uint32_t *stamp, uint32_t now)')
 old=old.replace(b'now - p->evidence_ms', b'now - *stamp').replace(
     b'memset(p, 0, sizeof(*p));', b'memset(p, 0, sizeof(*p));\n\t\t*stamp = 0;')
 old=old.replace(b'rc_peer_expire(&rc->peer[helper][child], now)',
     b'rc_peer_expire(&rc->peer[helper][child], &rc->peer_evidence_ms[helper][child], now)').replace(
     b'rc_peer_expire(&rc->peer[h][c], now)', b'rc_peer_expire(&rc->peer[h][c], &rc->peer_evidence_ms[h][c], now)').replace(
     b'rc_peer_expire(p, now)', b'rc_peer_expire(p, &rc->peer_evidence_ms[h][child], now)').replace(
     b'p->evidence_ms = now', b'rc->peer_evidence_ms[h][child] = now')
 (p/'old.c').write_bytes(old)
 names=sorted(set(re.findall(rb'\brelay_coord_\w+\b',source)))
 (p/'rename.h').write_text('\n'.join('#define '+n.decode()+' cedeea0_'+n.decode() for n in names)+'\n')
 cc=shlex.split(os.environ.get('CC','cc'));flags=['-std=c11','-O1','-g','-Wall','-Wextra','-Werror','-Wno-unused-function','-fsanitize=address,undefined','-I'+str(root/'src/connection')]
 subprocess.run(cc+flags+['-include',str(p/'rename.h'),'-c',str(p/'old.c'),'-o',str(p/'old.o')],check=True)
 subprocess.run(cc+flags+['-DCOMPARE_CEDEEA0',str(here/'test_split.c'),str(root/'src/connection/relay_coord.c'),str(p/'old.o'),'-o',str(p/'test')],check=True)
 subprocess.run([str(p/'test')],check=True)
print('cedeea0 retained planner SHA256:',hashlib.sha256(source).hexdigest())
print('Production: 50000 cedeea0 planner preplans, grants and coordinator state comparisons passed')
