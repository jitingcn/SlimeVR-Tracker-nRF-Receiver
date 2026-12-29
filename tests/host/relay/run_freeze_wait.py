"""Execute the production callback's RTC wait with a stopped clock."""
from pathlib import Path
import subprocess,tempfile
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'harness'))
from c_extract import esb_sources, extract_declaration, extract_function, extract_struct

esb = esb_sources(Path(__file__).resolve().parents[3])
diag = extract_struct(esb, 'relay_control_diagnostics')
state = extract_declaration(esb, 'relay_control_diag')
callback = extract_function(esb, 'relay_freeze_callback')
start = callback.index('\tunsigned polls = 65536;')
end = callback.index('\tunsigned key = irq_lock();', start)
code='''#include <stdint.h>
#include <stdbool.h>
#include <errno.h>
#include <assert.h>
'''+diag+'\n'+state+'''
struct work {unsigned freeze_rtc;int result;};
static struct {volatile unsigned COUNTER;} rtc;
#define NRF_RTC1 (&rtc)
static int relay_freeze_done;
static void k_sem_give(int *p){++*p;}
static void wait(struct work *w){
'''+callback[start:end]+'''}
int main(void){struct work w={.freeze_rtc=100};rtc.COUNTER=97;wait(&w);
assert(w.result==-ETIMEDOUT && relay_freeze_done==1 && relay_control_diag.freeze_timeout==1);
rtc.COUNTER=100;w.result=0;wait(&w);assert(w.result==0 && relay_freeze_done==1 && relay_control_diag.freeze_timeout==1);}
'''
with tempfile.TemporaryDirectory() as t:
 p=Path(t);(p/'t.c').write_text(code);subprocess.run(['cc','-Wall','-Werror',str(p/'t.c'),'-o',str(p/'t')],check=True);subprocess.run([str(p/'t')],check=True)
print('Stopped RTC callback wait terminates; freeze tick unchanged')
