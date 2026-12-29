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
# Adapt the historical baseline's survey cadence/threshold to the adaptive survey policy.
source = source.replace(
    'if (rc->learn.t[id].direct_permille < RC_HEAD_MIN_PERMILLE) p->fresh_survey |= RC_BIT(id);',
    'if (rc->learn.t[id].direct_permille < RC_REACTIVE_SURVEY_PERMILLE) p->fresh_survey |= RC_BIT(id);')
source = source.replace(
    '\tp->fresh_survey |= ~(c->primary_valid | c->backup_valid);\n\tp->fresh_survey &= c->members;',
    '\tuint16_t hearable = 0;\n'
    '\tunsigned mc = (unsigned)__builtin_popcount((unsigned)c->members);\n'
    '\tfor (unsigned hid = 0; hid < RC_MAX; hid++) {\n'
    '\t\tint s = relay_member_slot(c->members, (uint8_t)hid);\n'
    '\t\tif (s >= 0 && (s >= 2 || (unsigned)s + 2U < mc)) hearable |= RC_BIT(hid);\n'
    '\t}\n'
    '\tp->fresh_survey |= ~(c->primary_valid | c->backup_valid);\n'
    '\tp->fresh_survey &= hearable;')
source = source.replace(
    '\tif (c->frame % 10U == 0) {\n'
    '\t\tfor (unsigned n = 0; n < RC_MAX; n++) {\n'
    '\t\t\tunsigned child = (rc->survey_next + n) % RC_MAX;\n'
    '\t\t\tif (c->members & RC_BIT(child)) {',
    '\tunsigned hc = (unsigned)__builtin_popcount((unsigned)hearable);\n'
    '\tunsigned sp = hc ? RC_SURVEY_TARGET_REVISIT_FRAMES / hc : RC_SURVEY_MAX_PERIOD_FRAMES;\n'
    '\tif (sp > RC_SURVEY_MAX_PERIOD_FRAMES) sp = RC_SURVEY_MAX_PERIOD_FRAMES;\n'
    '\tif (sp < RC_SURVEY_MIN_PERIOD_FRAMES) sp = RC_SURVEY_MIN_PERIOD_FRAMES;\n'
    '\tif (hearable && c->frame % sp == 0) {\n'
    '\t\tfor (unsigned n = 0; n < RC_MAX; n++) {\n'
    '\t\t\tunsigned child = (rc->survey_next + n) % RC_MAX;\n'
    '\t\t\tif (hearable & RC_BIT(child)) {')
source = source.replace(
    '\t\tunsigned weakest = RC_HEAD_MIN_PERMILLE;\n'
    '\t\tfor (unsigned n = 0; n < RC_MAX; n++) {\n'
    '\t\t\tunsigned child = (rc->survey_next + n) % RC_MAX;\n'
    '\t\t\tunsigned direct = rc->learn.t[child].direct_permille;\n'
    '\t\t\tif ((c->members & RC_BIT(child)) && (direct || (c->expected & RC_BIT(child))) && direct < weakest) {',
    '\t\tunsigned weakest = RC_REACTIVE_SURVEY_PERMILLE;\n'
    '\t\tfor (unsigned n = 0; n < RC_MAX; n++) {\n'
    '\t\t\tunsigned child = (rc->survey_next + n) % RC_MAX;\n'
    '\t\t\tunsigned direct = rc->learn.t[child].direct_permille;\n'
    '\t\t\tif ((hearable & RC_BIT(child)) && (direct || (c->expected & RC_BIT(child))) && direct < weakest) {')
source = source.encode()
with tempfile.TemporaryDirectory() as directory:
    p = Path(directory)
    (p / 'old.c').write_bytes(source)
    header = (root / 'src/connection/relay_coord.h').read_text()
    assert header.count('struct rc_plan_learn learn;') == 1
    (p / 'relay_coord.h').write_text(header.replace('struct rc_plan_learn learn;', 'struct rc_learn_snapshot learn;'))
    names = sorted(set(re.findall(rb'\brelay_(?:coord|learn_snapshot|plan_snapshot|stage)_\w+\b', source)))
    (p / 'rename.h').write_text('\n'.join('#define '+n.decode()+' baseline_'+n.decode() for n in names)+'\n')
    cc = shlex.split(os.environ.get('CC', 'cc'))
    flags = ['-std=c11', '-O1', '-g', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined',
             '-I'+str(root / 'src/connection')]
    subprocess.run(cc+flags+['-include', str(p/'rename.h'), '-c', str(p/'old.c'), '-o', str(p/'old.o')], check=True)
    subprocess.run(cc+flags+[str(here/'test_snapshot_equivalence.c'), str(root/'src/connection/relay_coord.c'),
                             str(p/'old.o'), '-o', str(p/'test')], check=True)
    subprocess.run([str(p/'test')], check=True)
