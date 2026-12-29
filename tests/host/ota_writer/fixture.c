#define _GNU_SOURCE
#include <assert.h>
#include <errno.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>
#define LOG_MODULE_REGISTER(...)
#define LOG_INF(...)
#define LOG_DBG(...)
#define LOG_WRN(...)
#define LOG_ERR(...)
#define ARG_UNUSED(x) (void)(x)
#define __ASSERT_NO_MSG(x) assert(x)
#define BUILD_ASSERT(cond, msg) _Static_assert(cond, msg)
#define CONFIG_DATA_COLLECT 1
#define MIN(a,b) ((a)<(b)?(a):(b))
#define MAX(a,b) ((a)>(b)?(a):(b))
#define ARRAY_SIZE(a) (sizeof(a)/sizeof((a)[0]))
#define ROUND_UP(n,a) (((n)+(a)-1)/(a)*(a))
#define ACL_ACL_PERM_WRITE_Msk (1u<<1)
#define ACL_ACL_PERM_READ_Msk (1u<<2)
static struct { struct { uint32_t ADDR, SIZE, PERM; } ACL[8]; } acl;
#define NRF_ACL (&acl)
#define WDT_RUNSTATUS_RUNSTATUS_Msk 1u
#define WDT_RR_RR_Reload 0x6e524635u
static volatile struct { uint32_t RUNSTATUS, RREN, RR[8]; } watchdog;
#define NRF_WDT (&watchdog)
#if TEST_52833
#define CONFIG_SOC_NRF52833 1
#define FLASH_SIZE 0x80000u
#else
#define CONFIG_SOC_NRF52840 1
#define FLASH_SIZE 0x100000u
#endif
#if TEST_MCUBOOT
#define CONFIG_BOOTLOADER_MCUBOOT 1
#endif
#if TEST_UF2
#define CONFIG_BUILD_OUTPUT_UF2 1
#endif
#define CONFIG_BOARD "probe"
#define DT_NODE_EXISTS(x) TEST_MCUBOOT
#define DT_NODELABEL(x) 0
#define DT_CHOSEN(x) 0
#define PARTITION_NODE_OFFSET(x) (TEST_MCUBOOT ? 0xc000 : 0x1000)
#define PARTITION_ID(x) 0
#define RCV_OTA_WRITER_PRIORITY 5
#define RECEIVER_OTA_ID 0xFE
#define K_FOREVER (-1)
#define K_NO_WAIT 0
#define __ramfunc
#define FUNC_NORETURN
#define K_MSEC(x) (x)
#define K_MUTEX_DEFINE(name) pthread_mutex_t name = PTHREAD_RECURSIVE_MUTEX_INITIALIZER_NP
static int k_mutex_lock(pthread_mutex_t *m, int timeout) {
    return timeout == K_NO_WAIT ? -pthread_mutex_trylock(m) : -pthread_mutex_lock(m);
}
#define k_mutex_unlock pthread_mutex_unlock
struct k_work { void (*fn)(struct k_work *); };
struct k_work_delayable { struct k_work work; int64_t due; };
#define K_WORK_DELAYABLE_DEFINE(name, handler) struct k_work_delayable name = {{handler}, 0}
static int64_t now_ms = 123;
static void k_work_reschedule(struct k_work_delayable *w, int delay) { w->due = now_ms + delay; }
static void k_work_schedule(struct k_work_delayable *w, int delay) {
    if (!w->due) k_work_reschedule(w, delay);
}
static void k_work_cancel_delayable(struct k_work_delayable *w) { w->due = 0; }
static void run_due_work(struct k_work_delayable *w) {
    assert(w->due && now_ms >= w->due);
    w->due = 0;
    w->work.fn(&w->work);
}
#define K_THREAD_STACK_DEFINE(n,s) char n[s]
#define K_SEM_DEFINE(n,c,m) struct k_sem n = {PTHREAD_MUTEX_INITIALIZER,PTHREAD_COND_INITIALIZER,c}
#define __noinit
#define __aligned(n)
#define STRUCT_SECTION_ITERABLE(type, name) struct type name
#define Z_MSGQ_INITIALIZER(name, buf, size, count) \
    {PTHREAD_MUTEX_INITIALIZER,PTHREAD_COND_INITIALIZER,PTHREAD_COND_INITIALIZER,(uint8_t *)(buf),0,0,false}
typedef atomic_int atomic_t;
#define atomic_get(a) atomic_load(a)
#define atomic_set(a,v) atomic_store(a,v)
#define atomic_clear(a) atomic_store(a,0)
#define atomic_cas(a, old, new) atomic_compare_exchange_strong(a, &(int){old}, new)
#define MAX_TRACKERS 16
static atomic_t radio_operation_busy;
#define radio_owned (atomic_get(&radio_operation_busy) != 0)
static bool esb_radio_fault, tracker_ota_active;
bool receiver_ota_is_active(void);
static bool esb_ota_relay_is_active(void) { return tracker_ota_active; }
static bool esb_ota_relay_abort_pending(uint8_t id) { return false; }
static bool data_collect_is_active(void) { return false; }
static bool data_collect_batch_is_active(void) { return false; }
static void esb_auto_loss_invalidate(void) {}
static bool raw_off_timeout;
static unsigned raw_stop_calls;
static void (*reset_hook)(void);
enum dc_ota_owner { DC_OTA_NONE, DC_OTA_TRACKER, DC_OTA_RECEIVER };
static enum dc_ota_owner dc_owner;
static bool dc_pending;
static unsigned claims, releases;
static bool data_collect_ota_claim(enum dc_ota_owner owner) {
    assert(owner == DC_OTA_RECEIVER && raw_stop_calls > claims);
    assert(radio_owned || receiver_ota_is_active());
    claims++;
    if (dc_pending || (dc_owner != DC_OTA_NONE && dc_owner != owner)) return false;
    dc_owner = owner;
    return true;
}
static void data_collect_ota_release(enum dc_ota_owner owner) {
    assert(owner == DC_OTA_RECEIVER && dc_owner == owner);
    releases++;
    dc_owner = DC_OTA_NONE;
}
static int esb_ota_stop_collection(void) {
    raw_stop_calls++;
    return raw_off_timeout ? -ETIMEDOUT : 0;
}
struct device { int unused; } device;
#define DEVICE_DT_GET(x) (&device)
static bool device_is_ready(const struct device *d) { return true; }
static int64_t k_uptime_get(void) { return now_ms; }
static void k_msleep(int ms) {}
static uint16_t sys_get_be16(const uint8_t *p) { return (p[0]<<8)|p[1]; }
static uint32_t sys_get_le32(const uint8_t *p) { return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24); }
static void sys_put_be16(uint16_t n,uint8_t *p) { p[0]=n>>8; p[1]=n; }
static void sys_put_le32(uint32_t n,uint8_t *p) { for(int i=0;i<4;i++) p[i]=n>>(8*i); }
static uint32_t crc32_ieee_update(uint32_t c,const uint8_t *p,size_t n) {
    c=~c; while(n--) { c^=*p++; for(int i=0;i<8;i++) c=(c>>1)^((0-(c&1))&0xEDB88320); } return ~c;
}
static uint8_t last_status[16];
static void (*status_observer)(const uint8_t *);
static void (*status_entry_hook)(void);
static bool hid_write_packet_n(const uint8_t *p, uint8_t rssi) {
    (void)rssi;
    memcpy(last_status,p,16);
    if(status_observer) status_observer(p);
    return true;
}
struct k_sem { pthread_mutex_t lock; pthread_cond_t available; int count; };
static unsigned slot_resets, fail_sem_take;
static void k_sem_reset(struct k_sem *s) { pthread_mutex_lock(&s->lock); s->count=0; slot_resets++; pthread_mutex_unlock(&s->lock); }
static void k_sem_give(struct k_sem *s) { pthread_mutex_lock(&s->lock); s->count=1; pthread_cond_broadcast(&s->available); pthread_mutex_unlock(&s->lock); }
static int k_sem_take(struct k_sem *s,int timeout) {
    pthread_mutex_lock(&s->lock);
    int ret=(fail_sem_take || !s->count)?-EBUSY:0;
    if(fail_sem_take) fail_sem_take--;
    if(!ret) s->count--;
    pthread_mutex_unlock(&s->lock);
    return ret;
}
static void wait_sem_available(struct k_sem *s) {
    pthread_mutex_lock(&s->lock);
    while(!s->count) pthread_cond_wait(&s->available,&s->lock);
    pthread_mutex_unlock(&s->lock);
}
struct k_msgq { pthread_mutex_t lock; pthread_cond_t wake,idle; uint8_t *data; unsigned count,first; bool waiting; };
static unsigned purges;
static int fail_command=-1;
static unsigned command_puts[256];
static void (*before_put)(uint8_t), (*after_put)(uint8_t);
static void k_msgq_purge(struct k_msgq *q) { pthread_mutex_lock(&q->lock); q->count=q->first=0; purges++; pthread_mutex_unlock(&q->lock); }
static int k_msgq_put(struct k_msgq *q,const uint8_t *p,int timeout) {
    if(before_put) before_put(*p);
    command_puts[*p]++;
    if(*p==fail_command) return -ENOMSG;
    pthread_mutex_lock(&q->lock); if(q->count==4) { pthread_mutex_unlock(&q->lock); return -ENOMSG; }
    q->data[(q->first+q->count++)%4]=*p; q->waiting=false;
    pthread_cond_signal(&q->wake); pthread_mutex_unlock(&q->lock);
    if(after_put) after_put(*p);
    return 0;
}
static int k_msgq_get(struct k_msgq *q,uint8_t *p,int timeout) {
    pthread_mutex_lock(&q->lock);
    while(!q->count) {
        q->waiting=true; pthread_cond_broadcast(&q->idle);
        pthread_cond_wait(&q->wake,&q->lock);
    }
    q->waiting=false;
    *p=q->data[q->first]; q->first=(q->first+1)%4; q->count--;
    pthread_mutex_unlock(&q->lock);
    return 0;
}
static void wait_msgq_idle(struct k_msgq *q) {
    pthread_mutex_lock(&q->lock);
    while(!q->waiting || q->count) pthread_cond_wait(&q->idle,&q->lock);
    pthread_mutex_unlock(&q->lock);
}
struct k_thread { pthread_t id; void (*fn)(void *,void *,void *); bool joined; };
static unsigned creates, joins, join_failures;
static pthread_mutex_t gate_lock=PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t gate_cond=PTHREAD_COND_INITIALIZER;
static bool hold_write, hold_read, hold_erase, leaf_entered, release_leaf, thread_exited;
static void writer_exited(void) {
    pthread_mutex_lock(&gate_lock);
    thread_exited=true;
    pthread_cond_broadcast(&gate_cond);
    pthread_mutex_unlock(&gate_lock);
}
static void *thread_entry(void *arg) {
    struct k_thread *t=arg; t->fn(NULL,NULL,NULL);
    writer_exited();
    return NULL;
}
static void k_thread_create(struct k_thread *t,void *stack,int size,void (*fn)(void *,void *,void *),void *a,void *b,void *c,int prio,int flags,int delay) {
    assert(!creates || t->joined); creates++; t->joined=false; t->fn=fn; thread_exited=false; assert(!pthread_create(&t->id,NULL,thread_entry,t));
}
static void k_thread_name_set(struct k_thread *t,const char *name) {}
static int k_thread_join(struct k_thread *t,int timeout) {
    assert(receiver_ota_is_active() && dc_owner == DC_OTA_RECEIVER);
    assert(timeout>0 && timeout<=5000); joins++;
    if(join_failures) { join_failures--; return -EAGAIN; }
    assert(!pthread_join(t->id,NULL)); t->joined=true; return 0;
}
static void pause_leaf(bool hold) {
    if(!hold) return;
    pthread_mutex_lock(&gate_lock); leaf_entered=true; pthread_cond_broadcast(&gate_cond);
    while(!release_leaf) pthread_cond_wait(&gate_cond,&gate_lock);
    pthread_mutex_unlock(&gate_lock);
}
static void wait_leaf(void) { pthread_mutex_lock(&gate_lock); while(!leaf_entered) pthread_cond_wait(&gate_cond,&gate_lock); pthread_mutex_unlock(&gate_lock); }
static void release_leaf_gate(void) {
    pthread_mutex_lock(&gate_lock);
    hold_write=hold_read=hold_erase=false;
    release_leaf=true; pthread_cond_broadcast(&gate_cond);
    pthread_mutex_unlock(&gate_lock);
}
static void arm_write_gate(void) {
    pthread_mutex_lock(&gate_lock);
    leaf_entered=false; release_leaf=false; hold_write=true;
    pthread_mutex_unlock(&gate_lock);
}
static void release_and_wait(void) {
    release_leaf_gate();
    pthread_mutex_lock(&gate_lock);
    while(!thread_exited) pthread_cond_wait(&gate_cond,&gate_lock);
    pthread_mutex_unlock(&gate_lock);
}
/* Receiver nrf528{33,40}_mcuboot.overlay layout, ending at storage_partition. */
enum {
    SECONDARY_FLASH_BASE=TEST_52833 ? 0x3d000 : 0x7d000,
    SECONDARY_FLASH_SIZE=TEST_52833 ? 0x31000 : 0x71000,
};
static _Alignas(4) uint8_t flash_memory[FLASH_SIZE];
static uint8_t *staging;
static unsigned erases,writes,reads,reboots;
static unsigned worker_erases,worker_writes,fail_erase_call,fail_write_call;
static unsigned copies, fail_read_call;
static int upgrade_error;
static bool fail_flatten;
static size_t secondary_image_offset;
static size_t last_read_size;
static uint32_t last_read_addr;
static void erase_flash(uint32_t addr,size_t size) {
    assert(addr%4096==0 && size%4096==0);
    assert(addr<=sizeof(flash_memory) && size<=sizeof(flash_memory)-addr);
    memset(flash_memory+addr,0xff,size);
    erases++;
}
static int flash_erase(const struct device *d,uint32_t addr,size_t size) {
    worker_erases++;
    pause_leaf(hold_erase);
    if(worker_erases==fail_erase_call) return -EIO;
    erase_flash(addr,size);
    return 0;
}
static int flash_flatten(const struct device *d,uint32_t addr,size_t size) {
    assert(dc_owner == DC_OTA_RECEIVER);
    assert(addr>=SECONDARY_FLASH_BASE && addr<=SECONDARY_FLASH_BASE+SECONDARY_FLASH_SIZE);
    assert(size<=SECONDARY_FLASH_SIZE-(addr-SECONDARY_FLASH_BASE));
    if (fail_flatten) return -EIO;
    erase_flash(addr,size);
    return 0;
}
static int flash_write(const struct device *d,uint32_t addr,const void *p,size_t size) {
    uint8_t admitted[4096];
    assert(size<=sizeof(admitted));
    assert(addr<=sizeof(flash_memory) && size<=sizeof(flash_memory)-addr);
    memcpy(admitted,p,size);
    worker_writes++;
    pause_leaf(hold_write);
    assert(!memcmp(admitted,p,size));
    if(worker_writes==fail_write_call) return -EIO;
    for(size_t i=0;i<size;i++) {
        assert((flash_memory[addr+i]&admitted[i])==admitted[i]);
        flash_memory[addr+i]&=admitted[i];
    }
    pthread_mutex_lock(&gate_lock);
    writes++; pthread_cond_broadcast(&gate_cond);
    pthread_mutex_unlock(&gate_lock);
    return 0;
}
static void wait_writes(unsigned count) {
    pthread_mutex_lock(&gate_lock);
    while(writes<count) pthread_cond_wait(&gate_cond,&gate_lock);
    pthread_mutex_unlock(&gate_lock);
}
static int flash_read(const struct device *d,uint32_t addr,void *p,size_t size) {
    pause_leaf(hold_read);
    reads++;
    last_read_addr=addr;
    last_read_size=size;
    if (reads==fail_read_call) return -EIO;
    assert(addr<=sizeof(flash_memory) && size<=sizeof(flash_memory)-addr);
    memcpy(p,flash_memory+addr,size);
    return 0;
}
struct flash_area { uint32_t fa_off,fa_size; } secondary_area={SECONDARY_FLASH_BASE,SECONDARY_FLASH_SIZE};
static int flash_area_open(int id,const struct flash_area **a) { *a=&secondary_area; return 0; }
static void flash_area_close(const struct flash_area *a) {}
static size_t boot_get_image_start_offset(int id) { return secondary_image_offset; }
static ssize_t boot_get_area_trailer_status_offset(int id) { return SECONDARY_FLASH_SIZE-32; }
static bool boot_is_img_confirmed(void) { return true; }
#define BOOT_UPGRADE_TEST 0
#define SYS_REBOOT_COLD 0
static int boot_request_upgrade(int mode) { return upgrade_error; }
static void sys_reboot(int type) { reboots++; }

/* NVMC_MODEL */

/* PRODUCTION_SOURCE */

static uint8_t data_image_byte(uint32_t offset);
static void data_report(uint16_t seq, size_t available, size_t needed);
static void wait_slot_free(unsigned slot) {
    assert(slot<2);
    wait_sem_available(slot_sems[slot]);
}
static void wait_writer_idle(void) { wait_msgq_idle(&page_write_msgq); }

static void model_reset(void) {
    copies++;
    writer_exited();
    pthread_exit(NULL);
}
static void command(uint8_t type) { uint8_t p[2]={type,RECEIVER_OTA_ID}; receiver_ota_process_hid(p,sizeof(p)); }
static void begin_with_base(uint32_t size,uint32_t crc,uint32_t flash_base,const char *board) {
    uint8_t p[64]={HID_OTA_BEGIN,RECEIVER_OTA_ID}; sys_put_le32(size,p+2); sys_put_le32(crc,p+6);
    sys_put_be16((size+59)/60,p+10); p[12]=OTA_PROTOCOL_VERSION;
    strncpy((char *)(p+13),board,47);
    sys_put_be16((uint16_t)(flash_base >> 12), p+61);
    receiver_ota_process_hid(p,sizeof(p));
    if(rcv_ota.staging_base) {
        assert(rcv_ota.staging_base<sizeof(flash_memory));
        staging=flash_memory+rcv_ota.staging_base;
    }
}
static void begin_with_crc(uint32_t size,uint32_t crc) {
    begin_with_base(size,crc,0,CONFIG_BOARD);
}
static void begin(uint32_t size) { begin_with_crc(size,0); }
static void start_busy_write(void) {
    begin(8192); assert(rcv_ota.state==RCV_OTA_READY); hold_write=true;
    for(uint16_t seq=0;seq<=68;seq++) data_report(seq,60,60);
    wait_leaf();
    assert(rcv_ota.page_buf_offset==44);
    assert(k_sem_take(slot_sems[rcv_ota.next_write_slot],K_NO_WAIT)==-EBUSY);
}
static void pending_admission(void) {
    uint8_t p[64]={HID_OTA_DATA,RECEIVER_OTA_ID};
    receiver_ota_process_hid(p,sizeof(p)); command(HID_OTA_VERIFY); command(HID_OTA_ACTIVATE);
}
static void assert_pinned(void) {
    unsigned old_creates = creates, old_stops = raw_stop_calls;
    command(HID_OTA_ABORT);
    assert(last_status[2] == OTA_STATUS_TIMEOUT);
    begin(2048);
    assert(last_status[2] == OTA_STATUS_TIMEOUT);
    now_ms += 60000;
    rcv_ota_idle_work.work.fn(&rcv_ota_idle_work.work);
    assert(joins == 1 && creates == old_creates && raw_stop_calls == old_stops);
    assert(receiver_ota_is_active() && dc_owner == DC_OTA_RECEIVER && !releases);
    assert(!rcv_ota_writer_thread.joined && radio_operation_begin(false, true) == -EBUSY);
}
static void timeout_case(bool aborting) {
    start_busy_write();
    if(!aborting) {
        /* A real sequence error makes a replacement BEGIN admissible. */
        uint8_t bad[8]={HID_OTA_DATA,RECEIVER_OTA_ID};
        sys_put_be16(rcv_ota.next_expected_seq+1,bad+2);
        receiver_ota_process_hid(bad,sizeof(bad));
        assert(rcv_ota.state==RCV_OTA_ERROR);
    }
    /* Full queue: failed shutdown enqueue must not prevent retirement. */
    uint8_t cmd=WRITER_CMD_VERIFY; for(int i=0;i<4;i++) assert(!k_msgq_put(&page_write_msgq,&cmd,0));
    typeof(rcv_ota) saved=rcv_ota;
    struct page_write_req saved_reqs[2]; memcpy(saved_reqs,ota_workspace.pages,sizeof(saved_reqs));
    unsigned old_erases=erases,old_resets=slot_resets,old_purges=purges,old_creates=creates;
    join_failures=1;
    if(aborting) command(HID_OTA_ABORT); else begin(2048);
    assert(last_status[2]==OTA_STATUS_TIMEOUT);
    assert(!memcmp(&saved,&rcv_ota,sizeof(saved)));
    assert(esb_radio_tracker_ota_begin()==-EBUSY && !radio_owned);
    pending_admission();
    assert(!memcmp(&saved,&rcv_ota,sizeof(saved)));
    begin(2048);
    assert(joins==1 && last_status[2]==OTA_STATUS_TIMEOUT);
    assert(!memcmp(&saved,&rcv_ota,sizeof(saved)));
    assert(!memcmp(saved_reqs,ota_workspace.pages,sizeof(saved_reqs)));
    assert(k_sem_take(slot_sems[saved.next_write_slot],K_NO_WAIT)==-EBUSY);
    assert(erases==old_erases && slot_resets==old_resets && purges==old_purges && creates==old_creates);
    release_and_wait(); assert(writes==1);
    for(uint32_t i=0;i<4096;i++) assert(staging[i]==data_image_byte(i));
    assert(staging[4096]==0xff);
    assert(esb_radio_tracker_ota_begin()==-EBUSY && !radio_owned);
    assert_pinned();
    assert(!memcmp(saved_reqs,ota_workspace.pages,sizeof(saved_reqs)));
    assert(k_sem_take(slot_sems[saved.next_write_slot],K_NO_WAIT)==-EBUSY);
}
static void verify_timeout(void) {
    begin(256); memset(staging,0x33,256); hold_read=true;
    rcv_ota.image_crc32=crc32_ieee_update(0,staging,256); rcv_ota.bytes_written=256;
    command(HID_OTA_VERIFY); wait_leaf(); typeof(rcv_ota) saved=rcv_ota;
    join_failures=1; command(HID_OTA_ABORT);
    assert(last_status[2]==OTA_STATUS_TIMEOUT && !memcmp(&saved,&rcv_ota,sizeof(saved)));
    begin(512); assert(!memcmp(&saved,&rcv_ota,sizeof(saved)));
    release_and_wait(); assert(reads==1 && rcv_ota.state==RCV_OTA_VERIFIED && rcv_ota.error_code==0);
    /* The finishing verifier must not replace the outstanding stop error. */
    assert(last_status[2]==OTA_STATUS_TIMEOUT);
    assert_pinned();
}
static void complete_before_return(uint8_t cmd);
static void activation(bool error) {
    begin(256); rcv_ota.state=RCV_OTA_VERIFIED;
    upgrade_error=error?-EIO:0;
    after_put=complete_before_return;
    command(HID_OTA_ACTIVATE);
    after_put=NULL;
    assert(rcv_ota.state==(error?RCV_OTA_ERROR:RCV_OTA_COMPLETE)); assert(reboots==!error);
    begin(512); assert(joins==1 && creates==2 && rcv_ota.state==RCV_OTA_READY); command(HID_OTA_ABORT);
}
static bool verify_status_waiting, release_verify_status, verify_status_sent;
static unsigned activation_entries;
static void wait_for_exit(void) {
    pthread_mutex_lock(&gate_lock);
    while(!thread_exited) pthread_cond_wait(&gate_cond,&gate_lock);
    pthread_mutex_unlock(&gate_lock);
}
static void pause_verified_status(void) {
    if(!pthread_equal(pthread_self(),rcv_ota_writer_thread.id) ||
       rcv_ota.state!=RCV_OTA_VERIFIED) return;
    pthread_mutex_lock(&gate_lock);
    verify_status_waiting=true; pthread_cond_broadcast(&gate_cond);
    while(!release_verify_status) pthread_cond_wait(&gate_cond,&gate_lock);
    pthread_mutex_unlock(&gate_lock);
}
static void observe_admission_status(const uint8_t *p) {
    if(p[2]==OTA_STATUS_RECEIVING && pthread_equal(pthread_self(),rcv_ota_writer_thread.id)) {
        pthread_mutex_lock(&gate_lock);
        verify_status_sent=true; pthread_cond_broadcast(&gate_cond);
        pthread_mutex_unlock(&gate_lock);
    }
    if(p[2]==OTA_STATUS_ACTIVATING && !activation_entries) {
        assert(pthread_equal(pthread_self(),rcv_ota_writer_thread.id));
        activation_entries++;
        unsigned old_puts=command_puts[WRITER_CMD_ACTIVATE];
        command(HID_OTA_ACTIVATE);
        assert(command_puts[WRITER_CMD_ACTIVATE]==old_puts);
    }
}
static void pending_interleave(uint8_t cmd) {
    if(cmd!=WRITER_CMD_ACTIVATE) return;
    assert(rcv_ota.state==RCV_OTA_ACTIVATE_PENDING);
    assert(command_puts[cmd]==0);
    command(HID_OTA_ACTIVATE);
    assert(last_status[2]==OTA_STATUS_RECEIVING && command_puts[cmd]==0);
    command(HID_OTA_VERIFY);
    assert(command_puts[WRITER_CMD_VERIFY]==1);
    pthread_mutex_lock(&gate_lock);
    release_verify_status=true; pthread_cond_broadcast(&gate_cond);
    while(!verify_status_sent) pthread_cond_wait(&gate_cond,&gate_lock);
    pthread_mutex_unlock(&gate_lock);
    assert(last_status[2]==OTA_STATUS_RECEIVING && activation_entries==0);
}
static void complete_before_return(uint8_t cmd) {
    if(cmd==WRITER_CMD_ACTIVATE) wait_for_exit();
}
static void admission_race(bool error) {
    begin(256); memset(staging,0x33,256);
    rcv_ota.image_crc32=crc32_ieee_update(0,staging,256); rcv_ota.bytes_written=256;
    status_entry_hook=pause_verified_status; status_observer=observe_admission_status;
    command(HID_OTA_VERIFY);
    pthread_mutex_lock(&gate_lock);
    while(!verify_status_waiting) pthread_cond_wait(&gate_cond,&gate_lock);
    pthread_mutex_unlock(&gate_lock);
    command(HID_OTA_VERIFY);
    assert(command_puts[WRITER_CMD_VERIFY]==1 && last_status[2]==OTA_STATUS_VERIFY_OK);
    before_put=pending_interleave; upgrade_error=error?-EIO:0;
    command(HID_OTA_ACTIVATE);
    wait_for_exit();
    assert(activation_entries==1 && command_puts[WRITER_CMD_ACTIVATE]==1);
    assert(rcv_ota.state==(error?RCV_OTA_ERROR:RCV_OTA_COMPLETE));
    assert(last_status[2]==(error?OTA_STATUS_FLASH_ERROR:OTA_STATUS_COMPLETE));
    command(HID_OTA_ACTIVATE);
    assert(command_puts[WRITER_CMD_ACTIVATE]==1 && page_write_msgq.count==0);
    before_put=after_put=NULL; status_entry_hook=NULL; status_observer=NULL;
    command(HID_OTA_ABORT);
}
static void command_failure(bool activate) {
    begin(256); rcv_ota.bytes_written=256;
    if(activate) rcv_ota.state=RCV_OTA_VERIFIED;
    fail_command=activate?WRITER_CMD_ACTIVATE:WRITER_CMD_VERIFY;
    command(activate?HID_OTA_ACTIVATE:HID_OTA_VERIFY);
    assert(rcv_ota.state==RCV_OTA_ERROR && rcv_ota.error_code==OTA_STATUS_ERROR);
    assert(last_status[2]==OTA_STATUS_ERROR && page_write_msgq.count==0);
    command(activate?HID_OTA_ACTIVATE:HID_OTA_VERIFY);
    assert(command_puts[fail_command]==1 && last_status[2]==OTA_STATUS_ERROR);
    fail_command=-1; command(HID_OTA_ABORT);
}
static void activation_eligibility(void) {
    begin(256);
    command(HID_OTA_ACTIVATE);
    assert(rcv_ota.state==RCV_OTA_READY && command_puts[WRITER_CMD_ACTIVATE]==0);
    assert(last_status[2]==OTA_STATUS_READY);
    rcv_ota.state=RCV_OTA_VERIFYING;
    command(HID_OTA_ACTIVATE);
    assert(rcv_ota.state==RCV_OTA_VERIFYING && command_puts[WRITER_CMD_ACTIVATE]==0);
    assert(last_status[2]==OTA_STATUS_RECEIVING);
    command(HID_OTA_ABORT);
}
static void *timeout_thread(void *unused) {
    run_due_work(&rcv_ota_idle_work);
    return NULL;
}

static void timeout_during_dispatch(void) {
    pthread_t worker;
    now_ms = rcv_ota_idle_work.due;
    assert(!pthread_create(&worker, NULL, timeout_thread, NULL));
    assert(!pthread_join(worker, NULL));
    assert(rcv_ota_idle_work.due > now_ms);
    assert(receiver_ota_is_active() && dc_owner == DC_OTA_RECEIVER && !releases);
}

static void try_collection_during_reset(void) {
    reset_hook = NULL;
    assert(!radio_owned && radio_operation_begin(false, true) == -EBUSY);
    timeout_during_dispatch();
}

static void replacement(void) {
    begin(256);
    data_report(1, 60, 60);
    assert(rcv_ota.state == RCV_OTA_ERROR);
    reset_hook = try_collection_during_reset;
    begin(512);
    assert(!reset_hook && creates == 2 && joins == 1 && claims == 2 && !releases);
    assert(rcv_ota.state == RCV_OTA_READY && rcv_ota.image_size == 512);
    rcv_ota_idle_work.work.fn(&rcv_ota_idle_work.work);
    assert(receiver_ota_is_active() && dc_owner == DC_OTA_RECEIVER);
    now_ms += 60000;
    run_due_work(&rcv_ota_idle_work);
    assert(!receiver_ota_is_active() && dc_owner == DC_OTA_NONE && joins == 2 && releases == 1);
    assert(radio_operation_begin(false, true) == 0);
    esb_radio_operation_end();
}

static void idle_dispatch(void) {
    uint8_t image[120];
    for (size_t i = 0; i < sizeof(image); i++) image[i] = data_image_byte(i);
    begin_with_crc(sizeof(image), crc32_ieee_update(0, image, sizeof(image)));
    assert(rcv_ota_idle_work.due == now_ms + 60000);
    now_ms += 59000;
    status_entry_hook = timeout_during_dispatch;
    data_report(0, 60, 60);
    status_entry_hook = NULL;
    assert(rcv_ota.state == RCV_OTA_RECEIVING && rcv_ota.bytes_written == 60);
    assert(rcv_ota_idle_work.due > now_ms && rcv_ota_idle_work.due < now_ms + 60000);
    data_report(1, 60, 60);
    now_ms += 59000;
    rcv_ota_idle_work.work.fn(&rcv_ota_idle_work.work);
    assert(rcv_ota.bytes_written == sizeof(image) && !joins);
    hold_read = true;
    command(HID_OTA_VERIFY);
    wait_leaf();
    now_ms += 1000;
    rcv_ota_idle_work.work.fn(&rcv_ota_idle_work.work);
    assert(rcv_ota_idle_work.due == now_ms + 59000);
    now_ms += 59000;
    run_due_work(&rcv_ota_idle_work);
    assert(rcv_ota.state == RCV_OTA_VERIFYING && !joins);
    release_leaf_gate();
    wait_writer_idle();
    assert(rcv_ota.state == RCV_OTA_VERIFIED && dc_owner == DC_OTA_RECEIVER);
    now_ms += 60000;
    run_due_work(&rcv_ota_idle_work);
    assert(joins == 1 && releases == 1 && !receiver_ota_is_active() && !rcv_ota_idle_work.due);
}

static void idle_join_timeout(void) {
    start_busy_write();
    join_failures = 1;
    now_ms += 60000;
    run_due_work(&rcv_ota_idle_work);
    assert(last_status[2] == OTA_STATUS_TIMEOUT && !rcv_ota_idle_work.due);
    release_and_wait();
    assert_pinned();
}

static void raw_stop_admission(void) {
    command(HID_OTA_QUERY_INFO);
    assert(raw_stop_calls == 0);
    assert(esb_radio_tracker_ota_begin()==0);
    tracker_ota_active = true;
    memset(ota_workspace.ring, 0x5a, sizeof(ota_workspace.ring));
    esb_radio_operation_end();
    begin(2048);
    assert(last_status[2]==OTA_STATUS_ERROR && last_status[11]==OTA_BEGIN_DETAIL_BUSY);
    assert(!receiver_ota_is_active());
    data_report(0, 60, 60);
    command(HID_OTA_VERIFY);
    command(HID_OTA_ACTIVATE);
    command(HID_OTA_ABORT);
    assert(!raw_stop_calls && !creates && !erases);
    const uint8_t *ring = (const uint8_t *)ota_workspace.ring;
    for(size_t i=0; i<sizeof(ota_workspace.ring); i++) assert(ring[i]==0x5a);
    tracker_ota_active = false;
    raw_off_timeout = true;
    begin(2048);
    assert(raw_stop_calls == 1 && last_status[2] == OTA_STATUS_TIMEOUT);
    assert(!radio_owned && rcv_ota.state == RCV_OTA_IDLE && creates == 0 && erases == 0);
    assert(esb_radio_tracker_ota_begin()==0);
    for(size_t i=0; i<sizeof(ota_workspace.ring); i++) assert(ring[i]==0x5a);
    esb_radio_operation_end();
    raw_off_timeout = false;
    assert(!claims);
    dc_pending = true;
    memset(ota_workspace.dc_buf, 0xa5, sizeof(ota_workspace.dc_buf));
    begin(2048);
    assert(last_status[2] == OTA_STATUS_ERROR && last_status[11] == OTA_BEGIN_DETAIL_BUSY);
    assert(!receiver_ota_is_active() && !creates && !erases && !releases);
    for (size_t i=0; i<sizeof(ota_workspace.dc_buf); i++) assert(ota_workspace.dc_buf[i]==0xa5);
    dc_pending = false;
    begin(2048);
    assert(raw_stop_calls == 3 && creates == 1 && rcv_ota.state == RCV_OTA_READY);
    assert(dc_owner == DC_OTA_RECEIVER && esb_radio_tracker_ota_begin()==-EBUSY && !radio_owned);
    command(HID_OTA_ABORT);
    assert(dc_owner == DC_OTA_NONE && releases == 1 && !receiver_ota_is_active());
    assert(esb_radio_tracker_ota_begin()==0);
    ota_workspace.ring[0].length=5;
    esb_radio_operation_end();
}
static void acl_admission(void) {
    const uint32_t size=4097;
    const uint32_t page=RCV_OTA_FLASH_PAGE_SIZE;
    const struct { uint32_t addr, perm; bool rejected; } regions[]={
        {RCV_OTA_FLASH_BASE,ACL_ACL_PERM_WRITE_Msk,!TEST_MCUBOOT},
        {RCV_OTA_FLASH_BASE+page,ACL_ACL_PERM_WRITE_Msk,!TEST_MCUBOOT},
        {RCV_OTA_FLASH_END-page,ACL_ACL_PERM_READ_Msk,!TEST_MCUBOOT},
        {RCV_OTA_BOOTLOADER_SETTINGS_ADDR,ACL_ACL_PERM_WRITE_Msk,TEST_UF2},
        {RCV_OTA_BOOTLOADER_SETTINGS_ADDR,ACL_ACL_PERM_READ_Msk,TEST_UF2},
        {RCV_OTA_FLASH_BASE+2*page,ACL_ACL_PERM_WRITE_Msk,false},
        {RCV_OTA_FLASH_BASE,0,false},
    };
    for(size_t i=0;i<ARRAY_SIZE(regions);i++) {
        acl.ACL[7]=(typeof(acl.ACL[7])){regions[i].addr,page,regions[i].perm};
        unsigned old_creates=creates,old_erases=erases,old_raw_stop_calls=raw_stop_calls;
        begin(size);
        if(regions[i].rejected) {
            assert(!receiver_ota_is_active() && last_status[2]==OTA_STATUS_FLASH_ERROR);
            assert(creates==old_creates && erases==old_erases && raw_stop_calls==old_raw_stop_calls);
        } else {
            assert(rcv_ota.state==RCV_OTA_READY && last_status[2]==OTA_STATUS_READY);
            assert(creates==old_creates+1);
        }
        command(HID_OTA_ABORT);
    }
}

static void mcuboot_offset(void) {
    const uint32_t image_size=521;
    const uint32_t slot_end=SECONDARY_FLASH_BASE+SECONDARY_FLASH_SIZE;
    uint8_t image[521];
    for (uint32_t i=0; i<image_size; i++) image[i]=data_image_byte(i);
    uint32_t crc=crc32_ieee_update(0,image,sizeof(image));
    memset(flash_memory+SECONDARY_FLASH_BASE-4096,0x12,4096);
    memset(flash_memory+SECONDARY_FLASH_BASE,0x34,SECONDARY_FLASH_SIZE);
    memset(flash_memory+slot_end,0x56,4096);
    secondary_image_offset=4096;

    begin(SECONDARY_FLASH_SIZE-32-secondary_image_offset+1);
    assert(last_status[2]==OTA_STATUS_SIZE_ERROR && !creates && !erases);
    fail_flatten=true;
    begin_with_crc(image_size,crc);
    assert(last_status[2]==OTA_STATUS_FLASH_ERROR && !creates && !erases);
    assert(!receiver_ota_is_active() && dc_owner == DC_OTA_NONE && releases == 1);
    fail_flatten=false;
    begin_with_crc(image_size,crc);
    assert(last_status[2]==OTA_STATUS_READY && creates==1 && erases==1);
    assert(rcv_ota.staging_base==SECONDARY_FLASH_BASE+4096);
    for (uint32_t i=SECONDARY_FLASH_BASE; i<slot_end; i++) assert(flash_memory[i]==0xff);

    for (uint16_t seq=0; seq*60<image_size; seq++) {
        size_t length=MIN(60,image_size-seq*60);
        data_report(seq,length,length);
    }
    command(HID_OTA_VERIFY);
    wait_writer_idle();
    assert(last_status[2]==OTA_STATUS_VERIFY_OK && writes==1 && erases==1);
    assert(!memcmp(staging,image,sizeof(image)));
    for (uint32_t i=0; i<4096; i++) {
        assert(flash_memory[SECONDARY_FLASH_BASE-4096+i]==0x12);
        assert(flash_memory[SECONDARY_FLASH_BASE+i]==0xff);
        assert(flash_memory[slot_end+i]==0x56);
    }
    command(HID_OTA_ABORT);
}
static void bl_writer_cases(bool reject_case) {
#if RCV_OTA_BL_SUPPORTED
    const uint32_t img_size = RCV_OTA_BL_CONFIG_OFFSET + 0x53u; /* 38995 bytes, non-4B aligned */
    static uint8_t img[RCV_OTA_BL_IMAGE_MAX_SIZE];
    bl_model_seed_device(RCV_OTA_FLASH_BASE, "nRF52-TestReceiver", 0x239A00B3u);
    uint8_t saved_settings[RCV_OTA_FLASH_PAGE_SIZE];
    memcpy(saved_settings, flash_memory + RCV_OTA_BL_SETTINGS_ADDR, sizeof(saved_settings));

    if (reject_case) {
        bl_model_build_image(img, img_size, "nRF52-WrongBoard", 0x239A00B3u, 0x22u);
        uint32_t crc = crc32_ieee_update(0, img, img_size);

        /* Board target mismatch rejected before ownership. */
        begin_with_base(img_size, crc, RCV_OTA_BL_REGION_START, "wrong_board");
        assert(last_status[2] == OTA_STATUS_BOARD_MISMATCH && !receiver_ota_is_active());

        /* ACL lock on bootloader region rejected at BEGIN. */
        acl.ACL[0] = (typeof(acl.ACL[0])){RCV_OTA_BL_REGION_START, 4096, ACL_ACL_PERM_WRITE_Msk};
        begin_with_base(img_size, crc, RCV_OTA_BL_REGION_START, CONFIG_BOARD);
        assert(last_status[2] == OTA_STATUS_FLASH_ERROR && !receiver_ota_is_active());
        acl.ACL[0].SIZE = 0;

        dc_pending = true;
        begin_with_base(img_size, crc, RCV_OTA_BL_REGION_START, CONFIG_BOARD);
        assert(last_status[2] == OTA_STATUS_ERROR && last_status[11] == OTA_BEGIN_DETAIL_BUSY);
        assert(!receiver_ota_is_active() && !creates);
        dc_pending = false;

        /* Mismatched Board-ID inside staged image rejected at VERIFY. */
        begin_with_base(img_size, crc, RCV_OTA_BL_REGION_START, CONFIG_BOARD);
        assert(last_status[2] == OTA_STATUS_READY && rcv_ota.is_bootloader);
        for (uint32_t off = 0; off < img_size; off += 60u) {
            size_t chunk = MIN(60u, img_size - off);
            if (rcv_ota.page_buf_offset == 0) {
                wait_slot_free(rcv_ota.next_write_slot);
            } else if (rcv_ota.page_buf_offset + chunk > RCV_OTA_FLASH_PAGE_SIZE) {
                wait_slot_free(1u - rcv_ota.next_write_slot);
            }
            uint8_t report[64] = {HID_OTA_DATA, RECEIVER_OTA_ID};
            sys_put_be16((uint16_t)(off / 60u), report + 2);
            memcpy(report + 4, img + off, chunk);
            receiver_ota_process_hid(report, 4 + chunk);
        }
        command(HID_OTA_VERIFY);
        wait_writer_idle();
        assert(rcv_ota.state == RCV_OTA_ERROR && last_status[2] == OTA_STATUS_BOARD_MISMATCH);
        command(HID_OTA_ACTIVATE);
        assert(bl_activates == 0);
        command(HID_OTA_ABORT);
        assert(!receiver_ota_is_active());
        return;
    }

    bl_model_build_image(img, img_size, "nRF52-TestReceiver", 0x239A00B3u, 0x22u);
    uint32_t crc = crc32_ieee_update(0, img, img_size);
    begin_with_base(img_size, crc, RCV_OTA_BL_REGION_START, CONFIG_BOARD);
    assert(last_status[2] == OTA_STATUS_READY && rcv_ota.is_bootloader);
    assert(rcv_ota.staging_base == RCV_OTA_FLASH_END - RCV_OTA_BL_IMAGE_MAX_SIZE);

    /* Mismatched BEGIN while active must return ERROR+BUSY without disturbing session. */
    begin_with_base(img_size, crc ^ 0xA5A5A5A5u, RCV_OTA_BL_REGION_START, CONFIG_BOARD);
    assert(last_status[2] == OTA_STATUS_ERROR && last_status[11] == OTA_BEGIN_DETAIL_BUSY);
    assert(rcv_ota.state == RCV_OTA_READY && rcv_ota.image_crc32 == crc);

    for (uint32_t off = 0; off < img_size; off += 60u) {
        size_t chunk = MIN(60u, img_size - off);
        if (rcv_ota.page_buf_offset == 0) {
            wait_slot_free(rcv_ota.next_write_slot);
        } else if (rcv_ota.page_buf_offset + chunk > RCV_OTA_FLASH_PAGE_SIZE) {
            wait_slot_free(1u - rcv_ota.next_write_slot);
        }
        uint8_t report[64] = {HID_OTA_DATA, RECEIVER_OTA_ID};
        sys_put_be16((uint16_t)(off / 60u), report + 2);
        memcpy(report + 4, img + off, chunk);
        receiver_ota_process_hid(report, 4 + chunk);
    }
    command(HID_OTA_VERIFY);
    wait_writer_idle();
    assert(rcv_ota.state == RCV_OTA_VERIFIED && last_status[2] == OTA_STATUS_VERIFY_OK);
    for (uint32_t i = img_size; i < RCV_OTA_BL_IMAGE_MAX_SIZE; i++) {
        assert(flash_memory[rcv_ota.staging_base + i] == 0xFFu);
    }
    command(HID_OTA_ACTIVATE);
    wait_for_exit();
    assert(last_status[2] == OTA_STATUS_ACTIVATING);
    assert(bl_activates == 1 && bl_activate_staging_base == rcv_ota.staging_base);
    assert(copies == 0 && reboots == 0);
    assert(memcmp(flash_memory + RCV_OTA_BL_SETTINGS_ADDR, saved_settings, sizeof(saved_settings)) == 0);
    command(HID_OTA_ABORT);
    assert(rcv_ota.state == RCV_OTA_ACTIVATING && last_status[2] == OTA_STATUS_ACTIVATING);
    assert(!rcv_ota_writer_thread.joined);
    assert(k_thread_join(&rcv_ota_writer_thread, K_MSEC(5000)) == 0);
    writer_created = false;
#else
    (void)reject_case;
    abort();
#endif
}

/* CRC_SETTINGS_CASES */
int main(int argc,char **argv) {
    assert(argc==2);
    memset(flash_memory,0xff,sizeof(flash_memory));
    if(crc_settings_case(argv[1])) return 0;
    if(slot_case(argv[1])) {
        printf("PASS %s mcuboot=%d uf2=%d\n",argv[1],TEST_MCUBOOT,TEST_UF2);
        return 0;
    }
    if(!strcmp(argv[1],"begin_timeout")) timeout_case(false);
    else if(!strcmp(argv[1],"abort_timeout")) timeout_case(true);
    else if(!strcmp(argv[1],"verify_timeout")) verify_timeout();
    else if(!strcmp(argv[1],"complete")) activation(false);
    else if(!strcmp(argv[1],"activation_error")) activation(true);
    else if(!strcmp(argv[1],"verify_enqueue_error")) command_failure(false);
    else if(!strcmp(argv[1],"activate_enqueue_error")) command_failure(true);
    else if(!strcmp(argv[1],"admission_complete")) admission_race(false);
    else if(!strcmp(argv[1],"admission_error")) admission_race(true);
    else if(!strcmp(argv[1],"activation_eligibility")) activation_eligibility();
    else if(!strcmp(argv[1],"raw_stop_admission")) raw_stop_admission();
    else if(!strcmp(argv[1],"replacement")) replacement();
    else if(!strcmp(argv[1],"idle_dispatch")) idle_dispatch();
    else if(!strcmp(argv[1],"idle_join_timeout")) idle_join_timeout();
    else if(!strcmp(argv[1],"acl_admission")) acl_admission();
    else if(!strcmp(argv[1],"mcuboot_offset")) mcuboot_offset();
    else if(!strcmp(argv[1],"wdt_reload")) {
        watchdog.RREN=(1u<<1)|(1u<<7);
        feed_watchdog();
        for(size_t i=0;i<ARRAY_SIZE(watchdog.RR);i++) assert(watchdog.RR[i]==0);
        watchdog.RUNSTATUS=WDT_RUNSTATUS_RUNSTATUS_Msk;
        feed_watchdog();
        for(size_t i=0;i<ARRAY_SIZE(watchdog.RR);i++) {
            assert(watchdog.RR[i]==(i==1 || i==7 ? WDT_RR_RR_Reload : 0));
        }
    }
    else if(!strcmp(argv[1],"data_payload")) data_payload_cases();
    else if(!strcmp(argv[1],"bl_writer_ok")) bl_writer_cases(false);
    else if(!strcmp(argv[1],"bl_writer_reject")) bl_writer_cases(true);
    else if(!strcmp(argv[1],"abort")) { command(HID_OTA_ABORT); assert(joins==0); begin(256); command(HID_OTA_ABORT); assert(joins==1 && rcv_ota.state==RCV_OTA_IDLE); begin(512); command(HID_OTA_ABORT); assert(joins==2 && creates==2); }
    else abort();
    printf("PASS %s mcuboot=%d nrf52833=%d\n",argv[1],TEST_MCUBOOT,TEST_52833);
}
