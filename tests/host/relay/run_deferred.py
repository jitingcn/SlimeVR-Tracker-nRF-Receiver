"""Exercise the production deferred queues, including overload ordering."""
from pathlib import Path
import os, subprocess, tempfile, sys, shlex
here = Path(__file__).resolve().parent
sys.path.insert(0, str(here.parent / 'harness'))
from c_extract import esb_sources, extract_declaration, extract_function, extract_struct

esb = esb_sources(here.parents[2], relay=True)
code = '\n'.join((
    extract_declaration(esb, 'relay_learning_wake'),
    extract_function(esb, 'esb_forward_tracker_packet'),
    extract_struct(esb, 'relay_learning_observation'),
    extract_struct(esb, 'relay_learning_record'),
    '_Static_assert(sizeof(struct relay_learning_record) == 52, "compact relay learning record");',
    extract_declaration(esb, 'relay_learning_queue'),
    extract_declaration(esb, 'relay_learning_overflow'),
    extract_function(esb, 'relay_learning_apply'),
    extract_function(esb, 'relay_learning_submit'),
    extract_function(esb, 'relay_defer_capture'),
    extract_function(esb, 'relay_defer_report'),
    extract_function(esb, 'relay_learning_thread'),
    extract_declaration(esb, 'relay_learning_thread_id'),
    extract_struct(esb, 'relay_hid_record'),
    extract_declaration(esb, 'relay_hid_queue'),
    extract_declaration(esb, 'relay_hid_overflow'),
    extract_function(esb, 'relay_hid_packet'),
    extract_function(esb, 'relay_hid_step'),
    extract_function(esb, 'relay_hid_thread'),
    extract_declaration(esb, 'relay_hid_thread_id'),
))
prefix = r'''
#include <assert.h>
#include <setjmp.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "relay_coord.h"
#include "hid.h"
#include "thread_priority.h"
#define ARG_UNUSED(x) (void)(x)
#define BIT(n) (1U << (n))
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define K_NO_WAIT 0
#define K_FOREVER (-1)
#define K_SEM_DEFINE(name, initial, limit) unsigned name = initial
#define K_THREAD_DEFINE(id, stack, entry, a, b, c, priority, options, delay) \
 _Static_assert(priority == 3, "relay worker priority")
static unsigned irq_depth;
static jmp_buf worker_blocked;
static void (*on_learning_wait)(void);
static void (*after_hid_dequeue)(void);
static void k_sem_give(unsigned *sem) { *sem = 1; }
static int k_sem_take(unsigned *sem, int wait) {
 assert(wait == K_FOREVER && !irq_depth);
 if (!*sem && on_learning_wait) {
  void (*isr)(void) = on_learning_wait;
  on_learning_wait = NULL;
  isr();
  assert(*sem);
 }
 if (!*sem) longjmp(worker_blocked, 1);
 *sem = 0;
 return 0;
}
struct queue { unsigned size, capacity, head, count; unsigned char *data; };
#define K_MSGQ_DEFINE(n,s,c,a) static unsigned char n##_data[(s)*(c)]; static struct queue n = {s,c,0,0,n##_data}
static int k_msgq_put(struct queue *q, const void *p, int wait) {
 (void)wait; if(q->count == q->capacity) return -1;
 memcpy(q->data+((q->head+q->count)%q->capacity)*q->size,p,q->size);q->count++;return 0;
}
static int k_msgq_get(struct queue *q, void *p, int wait) {
 if (wait == K_FOREVER) {
  assert(!irq_depth);
  if (!q->count) longjmp(worker_blocked, 1);
 } else {
  assert(wait == K_NO_WAIT);
  if (!q->count) return -1;
 }
 memcpy(p,q->data+q->head*q->size,q->size);
 q->head=(q->head+1)%q->capacity;q->count--;
 if (wait == K_FOREVER && after_hid_dequeue) {
  after_hid_dequeue();
  after_hid_dequeue = NULL;
 }
 return 0;
}
static unsigned irq_lock(void){return irq_depth++;}
static void irq_unlock(unsigned key){assert(irq_depth == key + 1);irq_depth = key;}
#define MAX_TRACKERS RC_MAX
static struct relay_coord relay_coord;
static uint32_t relay_session=42;
static uint8_t relay_epoch=3;
static uint8_t relay_pairing_revision[MAX_TRACKERS];
/* PACKET STATS */
static struct { struct packet_stats stats; } tracker_slots[2];
static unsigned hid_attempts, hid_count, hid_drops;
static bool check_status;
static uint8_t status_counts[2];
static unsigned status_received, status_lost;
void hid_note_dropped(const uint8_t *data){(void)data;hid_drops++;}
static bool stalled;
static unsigned retry_sleeps;
static void k_usleep(int us) {
 assert(!irq_depth && us == 200 && stalled);
 ++retry_sleeps;
 stalled = false;
}
static bool hid_try_write_packet_n(const uint8_t *data, uint8_t rssi)
{
 assert(irq_depth);
 hid_attempts++;
 if (stalled) return false;
 if (check_status) {
  assert(data[0] == 3 && data[1] == 1);
  status_counts[0] = data[4];
  status_counts[1] = data[5];
  status_received += data[4];
  status_lost += data[5];
 } else {
  assert(data[0] == hid_count++);
 }
 assert(rssi == 50);
 return true;
}
bool hid_try_write_status_continuation(uint8_t data[16])
{
 return hid_try_write_packet_n(data, 50);
}
'''
prefix = prefix.replace('/* PACKET STATS */', extract_struct(esb, 'packet_stats'))
cases = r'''
static void run_until_blocked(void (*worker)(void)) {
 if (!setjmp(worker_blocked)) worker();
}
static void submit_at_learning_wait(void) {
 relay_defer_capture(&relay_coord, 2, 3, 50, 99);
}
static void replace_hid_slot(void) {
 ++relay_pairing_revision[1];
}

int main(void) {
 relay_coord_init(&relay_coord);
 for(unsigned i=0;i<129;i++){uint8_t p[16]={i,0,1};relay_hid_packet(p,50);p[0]=0;}
 assert(hid_count==0 && relay_hid_overflow==1 && relay_hid_dropped_output==1 && hid_drops==1 && relay_hid_queue.count==128);
 struct relay_hid_record output;bool pending=false;stalled=true;
 assert(!relay_hid_step(&output,&pending)&&pending&&output.data[0]==0);
 assert(!relay_hid_step(&output,&pending)&&pending&&relay_hid_queue.count==127);
 uint8_t newer[16]={128};relay_hid_packet(newer,50);
 stalled=false;
 for(unsigned i=0;i<129;i++)assert(relay_hid_step(&output,&pending));
 assert(hid_count==129 && relay_hid_enqueued==129 && relay_hid_refused==2 && hid_drops==1 && !pending);
 run_until_blocked(relay_hid_thread);

 uint8_t zero_quat[16] = {1};
 relay_hid_packet(zero_quat, 50);
 assert(relay_hid_step(&output, &pending) && !pending);
 assert(relay_hid_enqueued == 129);

 check_status = true;
 uint8_t status[16] = {3, 1};
 struct packet_stats *stats = &tracker_slots[1].stats;
 stats->total_received = 256;
 stats->total_gaps = 5;
 relay_hid_packet(status, 50);
 stalled = true;
 assert(!relay_hid_step(&output, &pending) && pending);
 assert(!stats->status_reported_received && !stats->status_reported_gaps && hid_drops == 1);
 stats->total_received++;
 stats->total_gaps++;
 stalled = false;
 assert(relay_hid_step(&output, &pending) && !pending);
 assert(status_received == 257 && status_lost == 6);
 assert(status_counts[0] == 2 && status_counts[1] == 0);
 assert(!relay_hid_queue.count);
 assert(stats->status_reported_received == 257 && stats->status_reported_gaps == 6);

 /* A backpressured record and a still-queued record belong to the retired
  * pairing. Neither may touch the replacement's RSSI or status cursor. */
 stalled = true;
 relay_hid_packet(status, 50);
 relay_hid_packet(status, 50);
 assert(!relay_hid_step(&output, &pending) && pending);
 relay_pairing_revision[1]++;
 memset(stats, 0, sizeof(*stats));
 stats->total_received = 12;
 stats->total_gaps = 3;
 relay_hid_packet(status, 50);
 relay_pairing_revision[0]++; /* unrelated slot reset leaves the new record intact */
 const unsigned attempts = hid_attempts;
 const unsigned enqueued = relay_hid_enqueued;
 assert(relay_hid_step(&output, &pending) && !pending);
 assert(relay_hid_step(&output, &pending) && !pending);
 assert(hid_attempts == attempts && relay_hid_enqueued == enqueued && relay_hid_dropped_output == 3);
 assert(!stats->status_reported_received && !stats->status_reported_gaps && hid_drops == 1);
 stalled = false;
 assert(relay_hid_step(&output, &pending) && !pending);
 assert(status_counts[0] == 12 && status_counts[1] == 3);
 assert(stats->status_reported_received == 12 && stats->status_reported_gaps == 3);
 relay_hid_packet(status, 50);
 after_hid_dequeue = replace_hid_slot;
 stalled = true;
 run_until_blocked(relay_hid_thread);
 assert(!after_hid_dequeue && !retry_sleeps && relay_hid_dropped_output == 4);
 relay_hid_packet(status, 50);
 run_until_blocked(relay_hid_thread);
 assert(retry_sleeps == 1 && !relay_hid_queue.count);

 run_until_blocked(relay_learning_thread);
 on_learning_wait = submit_at_learning_wait;
 run_until_blocked(relay_learning_thread);
 assert(!on_learning_wait && !relay_learning_queue.count);
 assert(relay_coord.peer_evidence_ms[2][3] == 99);

 relay_defer_capture(&relay_coord,1,3,50,100);
 for(unsigned i=1;i<17;i++)relay_defer_capture(&relay_coord,1,2,50,100+i);
 assert(relay_coord.peer_evidence_ms[1][3]==100);
 assert(relay_learning_overflow==1 && relay_coord.peer_evidence_ms[1][2]==116);
 const uint32_t frame = 30;
 struct relay_control c={.session=42,.epoch=3,.frame=frame,.members=BIT(1),.repair_count=1};
 c.grants[0].owner=1;
 struct relay_peer_report p={.session=42,.epoch=3,.helper=1,.count=1};
 p.entries[0]=(struct relay_peer_observation){.child=2,.expected=10,.heard=7,.rssi=50};

 /* Rejections must not leave work that a later valid grant could authorize. */
 assert(!relay_defer_report(&relay_coord,&c,frame+1,0,&p,200));
 assert(!relay_defer_report(&relay_coord,&c,frame,1,&p,200));
 c.grants[0].owner=7;
 assert(!relay_defer_report(&relay_coord,&c,frame,0,&p,200));
 c.grants[0].owner=1;
 c.grants[0].children=BIT(2);
 assert(!relay_defer_report(&relay_coord,&c,frame,0,&p,200));
 c.grants[0].children=0;
 c.members=BIT(2);
 assert(!relay_defer_report(&relay_coord,&c,frame,0,&p,200));
 c.members=BIT(1);
 ++p.session;
 assert(!relay_defer_report(&relay_coord,&c,frame,0,&p,200));
 ++c.session;
 assert(!relay_defer_report(&relay_coord,&c,frame,0,&p,200));
 --c.session;
 --p.session;
 ++p.epoch;
 assert(!relay_defer_report(&relay_coord,&c,frame,0,&p,200));
 ++c.epoch;
 assert(!relay_defer_report(&relay_coord,&c,frame,0,&p,200));
 --c.epoch;
 --p.epoch;
 assert(relay_learning_queue.count==0 && relay_coord.peer_evidence_ms[1][2]==116);

 /* Subsequent grant and decoder-buffer reuse cannot change accepted observations. */
 assert(relay_defer_report(&relay_coord,&c,frame,0,&p,200));
 ++c.frame;c.session=99;c.grants[0].owner=7;p.entries[0].heard=0;
 struct relay_learning_record r;
 assert(!k_msgq_get(&relay_learning_queue,&r,0));relay_learning_apply(&r);
 assert(relay_coord.peer[1][2].heard==7 && relay_coord.peer[1][2].expected==10);
 relay_epoch++;relay_learning_apply(&r);assert(relay_coord.peer[1][2].heard==7);
 relay_epoch--;
 /* Unrelated ID reset must not drop valid queued captures or reports. */
 relay_defer_capture(&relay_coord,1,4,50,300);
 relay_pairing_revision[9]++;
 assert(!k_msgq_get(&relay_learning_queue,&r,0));relay_learning_apply(&r);
 assert(relay_coord.peer_evidence_ms[1][4]==300);

 /* Resetting the capture's child fences that capture even on the same session/epoch. */
 relay_defer_capture(&relay_coord,1,5,50,305);
 relay_pairing_revision[5]++;
 assert(!k_msgq_get(&relay_learning_queue,&r,0));relay_learning_apply(&r);
 assert(relay_coord.peer_evidence_ms[1][5]==0);

 /* Records submitted after the revocation on the applied layout are accepted. */
 relay_defer_capture(&relay_coord,1,5,50,306);
 assert(!k_msgq_get(&relay_learning_queue,&r,0));relay_learning_apply(&r);
 assert(relay_coord.peer_evidence_ms[1][5]==306);

 /* Mixed report: unrelated reset keeps all; resetting one child drops only that entry. */
 struct relay_control cm={.session=42,.epoch=3,.frame=frame,.members=BIT(1)|BIT(6)|BIT(7),.repair_count=5};
 cm.grants[0].owner=1;
 struct relay_peer_report pm={.session=42,.epoch=3,.helper=1,.count=2};
 pm.entries[0]=(struct relay_peer_observation){.child=6,.expected=10,.heard=8,.rssi=50};
 pm.entries[1]=(struct relay_peer_observation){.child=7,.expected=10,.heard=6,.rssi=52};
 assert(relay_defer_report(&relay_coord,&cm,frame,0,&pm,400));
 relay_pairing_revision[9]++;
 relay_pairing_revision[7]++;
 assert(!k_msgq_get(&relay_learning_queue,&r,0));relay_learning_apply(&r);
 assert(relay_coord.peer[1][6].heard==8 && relay_coord.peer[1][6].expected==10);
 assert(relay_coord.peer[1][7].heard==0 && relay_coord.peer[1][7].expected==0);

 /* Resetting the helper drops the entire queued report. */
 pm.entries[0]=(struct relay_peer_observation){.child=6,.expected=10,.heard=9,.rssi=50};
 pm.count=1;
 assert(relay_defer_report(&relay_coord,&cm,frame,0,&pm,410));
 relay_pairing_revision[1]++;
 assert(!k_msgq_get(&relay_learning_queue,&r,0));relay_learning_apply(&r);
 assert(relay_coord.peer[1][6].heard==8 && relay_coord.peer[1][6].expected==10);

 /* A full report retains all eight observations, including silent links. */
 struct relay_control full_grant={.session=42,.epoch=3,.frame=frame,.members=BIT(0),.repair_count=1};
 struct relay_peer_report full={.session=42,.epoch=3,.helper=0,.count=RELAY_PEER_REPORT_ENTRIES};
 for (unsigned i=0;i<RELAY_PEER_REPORT_ENTRIES;i++) {
  full.entries[i]=(struct relay_peer_observation){.child=8+i,.expected=20+i,.heard=i,.rssi=50+i};
 }
 relay_defer_capture(&relay_coord,0,8,64,420);
 assert(!k_msgq_get(&relay_learning_queue,&r,0));relay_learning_apply(&r);
 assert(relay_coord.peer[0][8].rssi_x8==8U*64U);

 assert(relay_defer_report(&relay_coord,&full_grant,frame,0,&full,430));
 ++relay_session;
 assert(!k_msgq_get(&relay_learning_queue,&r,0));relay_learning_apply(&r);
 assert(relay_coord.peer_evidence_ms[0][8]==420 && relay_coord.peer_evidence_ms[0][15]==0);
 --relay_session;

 assert(relay_defer_report(&relay_coord,&full_grant,frame,0,&full,440));
 assert(!k_msgq_get(&relay_learning_queue,&r,0));relay_learning_apply(&r);
 for (unsigned i=0;i<RELAY_PEER_REPORT_ENTRIES;i++) {
  const struct rc_peer *peer=&relay_coord.peer[0][8+i];
  assert(peer->expected==20+i && peer->heard==i && relay_coord.peer_evidence_ms[0][8+i]==440);
  assert(peer->rssi_x8==8U*(i ? 50+i : 64));
 }
 return 0;
}
'''
with tempfile.TemporaryDirectory() as tmp:
    c=Path(tmp)/'deferred.c';exe=Path(tmp)/'deferred';c.write_text(prefix+code+cases)
    subprocess.run(shlex.split(os.environ.get('CC','cc'))+['-std=c11','-Wall','-Wextra','-Werror','-fsanitize=address,undefined','-I'+str(here.parents[2]/'src/connection'),'-I'+str(here.parents[2]/'src'),str(c),str(here.parents[2]/'src/connection/relay_coord.c'),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
print('Deferred HID and learning wakes, overflow order, grant and pairing fences passed')
