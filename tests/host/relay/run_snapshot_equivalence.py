"""Compare learning and grant planning with the receiver planner from 2133815."""

from pathlib import Path
import os, re, shlex, subprocess, tempfile
here = Path(__file__).resolve().parent
root = here.parents[2]
source = subprocess.check_output(['git', 'show', '2133815:src/connection/relay_coord.c'], cwd=root).decode()
source = source[:source.index('bool relay_coord_direct_ready')] + source[source.index('bool relay_coord_is_capable'):]
# Omit the old diagnostic copies when building against the current plan layout.
source = source.replace('\t\t\t*relay_plan_watch(p, age) = *w;\n', '').replace('\t\t\tp->valid |= 1U << age;\n', '')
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
