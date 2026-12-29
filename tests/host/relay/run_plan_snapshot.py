"""Run actual unlocked control frame planning and fence its publication context."""
from pathlib import Path
import os, shlex, subprocess, sys, tempfile
root=Path(__file__).resolve().parents[3]
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'harness'))
from c_extract import esb_sources, extract_function

esb = esb_sources(root, relay=True)
functions='\n'.join(extract_function(esb, name) for name in (
    'relay_learn_update', 'relay_control_eligible', 'relay_control_context_current', 'relay_control_plan',
))
code=r'''
#define IRQ_PROBE_BEGIN(name)
#define IRQ_PROBE_END(name)
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "relay_coord.h"
#include "relay_demand.h"
_Static_assert(sizeof(struct rc_plan_snapshot)==1988, "control snapshot size");
_Static_assert(sizeof(struct rc_learn_snapshot)==1348, "learning snapshot size");
_Static_assert(sizeof(struct relay_coord)==4224 && offsetof(struct relay_coord, receipt)==3152, "coordinator layout");
struct esb_payload {uint8_t data[72];};
static struct relay_coord relay_coord;
static struct relay_runtime_settings relay_applied_settings={16,RELAY_REPAIR_SLOTS,16,100,120,RELAY_REPAIR_SLOTS,0};
static bool esb_initialized=true,esb_pairing,locked;
#define MAX_TRACKERS RC_MAX
static uint8_t relay_profile=1,relay_epoch=2;
static uint8_t relay_pairing_revision[MAX_TRACKERS];
static uint16_t tdma_active_mask=0x7ff;
static struct { bool valid; uint16_t revoked_mask; } tdma_staged;
static uint32_t relay_session=42,relay_origin=100,relay_layout_generation=7;
static unsigned locks, plans;
static uint32_t relay_learn_lock_max;
#define MAX(a,b) ((a)>(b)?(a):(b))
static uint32_t k_cycle_get_32(void){return 1;}
static void relay_learn_update(uint32_t now);
static unsigned irq_lock(void){assert(!locked);locked=true;locks++;return 0;}
static void irq_unlock(unsigned key){(void)key;assert(locked);locked=false;}
static uint32_t learn_now=5000;
static uint32_t k_uptime_get_32(void){assert(!locked);return learn_now;}
static void plan_watch(struct rc_plan_snapshot *snapshot,struct relay_control *c){
 assert(!locked);assert(snapshot->learn.t[15].direct_permille==987);
 assert(snapshot->learn.peer[15][14].heard==(plans ? 88 : 77));
 assert(snapshot->watch[0].frame==12 && snapshot->receipt[0].received==8);
 for(unsigned i=0;i<RC_MAX;i++)for(unsigned k=0;k<2;k++){
  assert(snapshot->learn.choice[i][k].helper==relay_coord.choice[i][k].helper);
  assert(snapshot->learn.choice[i][k].valid==relay_coord.choice[i][k].valid);
 }
 /* Learning can run while control frame still holds its captured input. */
 static struct rc_plan_snapshot before;
 memcpy(&before, snapshot, sizeof(before));
 relay_learn_update(learn_now);
 assert(!memcmp(snapshot, &before, sizeof(before)));
 relay_plan_snapshot_watch(snapshot,c);plans++;
 /* Concurrent evidence must survive; planning publishes no coordinator state. */
 relay_coord.peer[15][14].heard=88;
}
static void plan_grants(struct rc_plan_snapshot *snapshot,struct relay_control *c,struct rc_grant_plan *p,uint32_t now,bool stage){assert(!locked && !stage);relay_plan_snapshot_grants(snapshot,c,p,now,stage);plans++;}
static void encode(uint8_t *wire,const struct relay_control *c){assert(!locked);relay_control_encode(wire,c);plans++;}
#define relay_plan_snapshot_watch plan_watch
#define relay_plan_snapshot_grants plan_grants
#define relay_control_encode encode
'''+functions+r'''
int main(void){
 relay_coord_init(&relay_coord);relay_coord.enabled=true;
 for(unsigned i=0;i<11;i++)relay_coord_note_caps(&relay_coord,i,RELAY_INFO_CAPS);
 relay_coord.t[15].direct_permille=987;
 relay_coord_observe(&relay_coord,15,14,100,77,50,1);
 relay_coord.t[2].direct_permille=1000;
 relay_coord_observe(&relay_coord,2,0,30,0,0,0);
 relay_coord.choice[0][0]=(struct rc_choice){.helper=2,.valid=true};
 relay_coord.t[3].direct_permille=1000;
 relay_coord.choice[0][1]=(struct rc_choice){.helper=3,.challenger=4,.streak=2,.valid=true};
 relay_coord.watch[0].frame=12;relay_coord.receipt[0].received=8;
 struct relay_control c={.profile=1,.session=42,.epoch=2,.members=0x7ff,.expected=0x7ff,.repair_count=RELAY_REPAIR_SLOTS};
 struct rc_grant_plan p;struct esb_payload wire;
 relay_control_plan(&c,&p,&wire,relay_origin,relay_layout_generation);
 assert(plans==3 && !locked && locks==2*RC_MAX+RELAY_CACHE_MAX_FRAMES+4);
 assert(!(c.primary_valid&1));
 assert((c.backup_valid&1) && (c.helpers[0]>>4)==3);
 assert(relay_coord.peer[15][14].heard==88);
 /* Crossing 10 s doesn't age a frame's captured plan; learning ages live evidence. */
 learn_now=10000;
 relay_coord.choice[0][0]=(struct rc_choice){.helper=2,.valid=true};
 relay_control_plan(&c,&p,&wire,relay_origin,relay_layout_generation);
 assert(!(c.primary_valid&1) && relay_coord.peer[2][0].expected==0);
 relay_coord.choice[0][0]=(struct rc_choice){.helper=2,.valid=true};
 relay_control_plan(&c,&p,&wire,relay_origin,relay_layout_generation);
 assert((c.primary_valid&1) && (c.helpers[0]&15)==2);
 assert(relay_control_context_current(&c,100));
 c.epoch++;assert(!relay_control_context_current(&c,100));c.epoch--;
 c.session++;assert(!relay_control_context_current(&c,100));c.session--;
 c.members^=1;assert(!relay_control_context_current(&c,100));c.members^=1;
 assert(!relay_control_context_current(&c,101));
 esb_pairing=true;assert(relay_control_context_current(&c,100));esb_pairing=false; /* pairing pauses decisions, not control frame */
 /* Permission off keeps control frame for the applied profile 1 until its staged exit activates. */
 relay_coord.enabled=false;assert(relay_control_context_current(&c,100));
 relay_profile=0;assert(!relay_control_context_current(&c,100));relay_profile=1;
 relay_coord.t[3].capable=false;assert(relay_control_context_current(&c,100));relay_coord.t[3].capable=true;
 relay_coord.enabled=false;assert(relay_control_context_current(&c,100));relay_coord.enabled=true; /* relay off stages the exit */
 esb_initialized=false;assert(!relay_control_context_current(&c,100));esb_initialized=true;
 assert(relay_control_context_current(&c,100));
 return 0;
}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d);(p/'test.c').write_text(code)
 for index in (0,1):
  subprocess.run(shlex.split(os.environ.get('CC','cc'))+['-std=c11','-fsanitize=address,undefined','-Wall','-Wextra','-Werror','-Wno-unknown-attributes','-DRELAY_HOST_REPAIR_SLOTS='+str(3 if index else 5),'-I'+str(root/'src/connection'),str(p/'test.c'),str(root/'src/connection/relay_coord.c'),'-o',str(p/'test')],check=True)
  subprocess.run([str(p/'test')],check=True)
print('Overlapping control frame/learning snapshots stay independent, run unlocked, retain concurrent evidence and fence network context changes')

assert "static struct rc_grant_plan plan;" in extract_function(esb, 'relay_control_thread')
