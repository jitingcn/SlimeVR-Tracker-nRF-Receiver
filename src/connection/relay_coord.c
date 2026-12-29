#ifdef CONFIG_RELAY_RESCUE_DIAGNOSTICS
#include "frame_ledger.h"
#endif
/* Receiver-side relay coordinator. Pure policy; see relay_coord.h. */
#include "relay_coord.h"
#include "relay_demand.h"

#include <string.h>
#ifdef __ZEPHYR__
#include <zephyr/toolchain.h>
#include <zephyr/irq.h>
#else
#define __ramfunc
#endif

#define RC_BIT(i) ((uint16_t)(1U << (i)))

static bool rc_after(uint32_t now, uint32_t then, uint32_t interval)
{
	return (uint32_t)(now - then) >= interval;
}

static void rc_auto_restart(struct relay_coord *rc);

unsigned relay_stage_maintenance_stride(const struct relay_runtime_settings *applied)
{
	return applied->repair_floor < 2U ? RELAY_MAINTENANCE_PAIR_PERIOD : 4U;
}

uint32_t relay_stage_lead_ticks(const struct relay_runtime_settings *applied, uint8_t direct)
{
	/* cap - 1 selects the longest padding interval of the rational grid. */
	uint16_t cap = applied->tps_max;
	uint8_t repairs = applied->max_repairs;
	uint32_t regular = relay_runtime_period(cap - 1U, direct, repairs,
		applied->slot_ticks, cap, applied->control_repeat_mode);
	uint32_t maintenance = repairs < 2U ? relay_runtime_period(cap - 1U, direct, 2U,
		applied->slot_ticks, cap, applied->control_repeat_mode) : regular;
	uint32_t turn = (relay_stage_maintenance_stride(applied) - 1U) * regular + maintenance;
	/* Oldest-first gives each member a turn every direct reservations. Allow
	 * one already planned frame, the last exchange, and the clock margin. */
	uint32_t margin = (32768U * (RELAY_LAYOUT_ACTIVATION_MS - RELAY_LAYOUT_GRANT_MS) + 999U) / 1000U;
	uint32_t lead = 3U * direct * turn + 2U * maintenance + margin;
	uint32_t native_lead = (32768U * RELAY_LAYOUT_ACTIVATION_MS + 999U) / 1000U;
	return lead > native_lead ? lead : native_lead;
}

void relay_coord_init(struct relay_coord *rc)
{
	memset(rc, 0, sizeof(*rc));

}

void relay_coord_note_caps(struct relay_coord *rc, uint8_t id, uint8_t caps)
{
	if (id < RC_MAX) {
		uint8_t version = caps >> RELAY_CAP_VERSION_SHIFT;
		rc->t[id].protocol_version = version;
		rc->t[id].capable = (caps & RELAY_CAP_HELPER) != 0
			&& version == RELAY_PROTOCOL_VERSION;
		if (rc->t[id].capable && (caps & RELAY_CAP_NATIVE_TEST)) {
			rc->native_test_members |= RC_BIT(id);
		} else {
			rc->native_test_members &= ~RC_BIT(id);
		}
	}
}

void relay_coord_forget(struct relay_coord *rc, uint8_t id, uint32_t now_ms)
{
	(void)now_ms;
	if (id >= RC_MAX) {
		return;
	}
	rc->published_valid &= ~(1U << id);
	rc->native_test_members &= ~RC_BIT(id);
	for (unsigned i = 0; i < RELAY_CACHE_MAX_FRAMES; i++) {
		rc->receipt[i].received &= ~(1U << id);
	}
	memset(&rc->t[id], 0, sizeof(rc->t[id]));
	memset(&rc->w[id], 0, sizeof(rc->w[id]));
	/* A new session owes nothing for the old one's poor direct link. */
	rc->auto_poor_members &= (uint16_t)~RC_BIT(id);
	rc->auto_poor_since[id] = 0;
	rc->auto_outage_members &= (uint16_t)~RC_BIT(id);
	rc_auto_restart(rc);
	for (unsigned i = 0; i < RC_MAX; i++) {
		memset(&rc->peer[id][i], 0, sizeof(rc->peer[id][i]));
		memset(&rc->peer[i][id], 0, sizeof(rc->peer[i][id]));
		rc->peer_evidence_ms[id][i] = 0;
		rc->peer_evidence_ms[i][id] = 0;
	}
}

void relay_coord_note_frame(struct relay_coord *rc, uint8_t id, enum rc_path path,
	int seq_result, uint8_t gaps, uint8_t rssi, uint32_t now_ms)
{
	if (id >= RC_MAX) {
		return;
	}
	struct rc_tracker *t = &rc->t[id];
	struct rc_window *w = &rc->w[id];
	bool accepted = seq_result == RC_SEQ_NORMAL || seq_result == RC_SEQ_GAP || seq_result == RC_SEQ_RESTART;
	t->last_any_ms = now_ms;
	t->seen = true;
	if (path == RC_DIRECT) {
		t->last_direct_ms = now_ms;
		t->direct_seen = true;
		if (rssi) {
			w->rssi_sum += rssi;
			w->rssi_count++;
		}
		if (accepted) {
			w->direct++;
		} else if (seq_result == RC_SEQ_DUP) {
			w->direct_dup++;
		}
	} else if (accepted) {
		w->relayed++;
	} else if (seq_result == RC_SEQ_DUP) {
		w->relayed_dup++;
	}
	if (accepted && seq_result != RC_SEQ_RESTART) {
		/* A gap is a frame lost on both paths: a relayed copy always arrives
		 * before the child's next frame, so it would have filled the gap. */
		w->gaps += gaps;
	}
}

struct rc_judgement {
	uint16_t expected;
	uint16_t permille;
	uint16_t direct;
};

static struct rc_judgement rc_judge(const struct rc_window *w)
{
	struct rc_judgement j;
	j.direct = w->direct;
	j.expected = (uint16_t)(w->direct + w->relayed + w->gaps);
	j.permille = j.expected ? (uint16_t)((uint32_t)w->direct * 1000U / j.expected) : 1000U;
	return j;
}

/* Judge once RC_MIN_EXPECTED frames have accumulated; expected == 0 means
 * no judgement this window. */
static struct rc_judgement rc_accumulate(struct rc_tracker *t, const struct rc_window *w)
{
	struct rc_judgement in = rc_judge(w);
	struct rc_judgement out = {0, 1000U, 0};
	t->acc_direct = (uint16_t)(t->acc_direct + w->direct);
	t->acc_expected = (uint16_t)(t->acc_expected + in.expected);
	t->acc_windows++;
	if (t->acc_expected >= RC_MIN_EXPECTED) {
		out.expected = t->acc_expected;
		out.direct = t->acc_direct;
		out.permille = (uint16_t)((uint32_t)t->acc_direct * 1000U / t->acc_expected);
	}
	if (out.expected || t->acc_windows >= RC_JUDGE_MAX_WINDOWS) {
		t->acc_direct = 0;
		t->acc_expected = 0;
		t->acc_windows = 0;
	}
	return out;
}

/* Missed about RC_MIN_EXPECTED frames at the tracker's own rate. The rate is
 * learned from windows that carried frames, so it does not decay while the
 * tracker is obstructed; an unknown rate never counts as silence. */
static bool rc_direct_quiet(const struct rc_tracker *t, uint32_t now, uint32_t native_age)
{
	uint32_t gap = now - t->last_direct_ms;
	if (gap > native_age) {
		gap = native_age;
	}
	return t->direct_seen && gap >= RC_SILENT_MIN_MS - 1U
		&& (uint64_t)gap * t->rate_x16 >= (uint64_t)RC_MIN_EXPECTED * 16U * RC_WINDOW_MS;
}

/* Members weak by the entry streak rule on a fresh judgement. */
static uint16_t rc_auto_weak(const struct relay_coord *rc, uint16_t members, uint32_t now)
{
	uint16_t weak = 0;
	for (unsigned i = 0; i < RC_MAX; i++) {
		const struct rc_tracker *t = &rc->t[i];
		if ((members & RC_BIT(i)) && t->seen && t->weak_windows >= RC_WEAK_WINDOWS
		    && !rc_after(now, t->quality_ms, RC_AUTO_QUALITY_MAX_MS))
			weak |= RC_BIT(i);
	}
	return weak;
}

_Static_assert(RC_GOOD_PERMILLE % 100U == 0U, "exact pooled recovery balance");
/* Pool one stats interval into the recovery window. Until the balance first
 * clamps, it is >= 0 exactly while direct / expected frames across the window
 * is >= RC_GOOD_PERMILLE. After clamping, its sign can differ from that pool. */
static void rc_auto_pool(int16_t *balance, struct rc_judgement j)
{
	int32_t b = *balance + ((int32_t)j.direct * 1000
		- (int32_t)j.expected * (int32_t)RC_GOOD_PERMILLE) / 100;
	*balance = (int16_t)(b > INT16_MAX ? INT16_MAX : b < INT16_MIN ? INT16_MIN : b);
}

static void rc_auto_restart(struct relay_coord *rc)
{
	rc->auto_good_since = 0;
	for (unsigned i = 0; i < RC_MAX; i++)
		rc->t[i].recovery_expected = 0;
	memset(rc->auto_balance, 0, sizeof(rc->auto_balance));
}

/* Zero is reserved for an inactive window. Preserve the duration on ordinary
 * ticks, including even timestamps. At rollover the error is one millisecond. */
static uint32_t rc_auto_since(uint32_t now)
{
	return now ? now : UINT32_MAX;
}

/* A member starts a new streak when it changes between weak and silent. */
static uint16_t rc_auto_sustained(struct relay_coord *rc, uint16_t poor, uint16_t outage, uint32_t now)
{
	uint16_t sustained = 0;
	uint16_t changed = rc->auto_outage_members ^ outage;
	rc->auto_outage_members = outage;
	for (unsigned i = 0; i < RC_MAX; i++) {
		uint32_t *since = &rc->auto_poor_since[i];
		uint32_t threshold = (outage & RC_BIT(i)) ? RC_AUTO_OUTAGE_ENTER_MS : RC_AUTO_ENTER_MS;
		if (!(poor & RC_BIT(i))) {
			*since = 0;
		} else if (!*since || (changed & RC_BIT(i))) {
			*since = rc_auto_since(now);
		} else if ((int32_t)(now - *since) >= (int32_t)threshold
		    && ((outage & RC_BIT(i)) || rc->t[i].direct_window_weak)) {
			/* Sparse windows may leave the pooled verdict unchanged for
			 * several ticks. Require current loss before acting on it. */
			sustained |= RC_BIT(i);
		}
	}
	return sustained;
}

/* Fence partial/OTA-contended windows and anchor a clean native baseline. */
void relay_coord_fence_native(struct relay_coord *rc, uint32_t now)
{
	rc->auto_exit_pending = false;
	rc->auto_native_since = rc_auto_since(now);
	memset(rc->w, 0, sizeof(rc->w));
	for (unsigned i = 0; i < RC_MAX; i++) {
		struct rc_tracker *t = &rc->t[i];
		t->acc_direct = 0;
		t->acc_expected = 0;
		t->acc_windows = 0;
		t->weak_windows = 0;
		t->direct_window_weak = false;
	}
	(void)rc_auto_sustained(rc, 0U, 0U, now);
	rc_auto_restart(rc);
}

/* Fence the last partial relay window at actual activation, including
 * low-rate counts carried over from earlier judgements. */
void relay_coord_auto_native(struct relay_coord *rc, uint32_t now)
{
	if (!rc->auto_exit_pending) {
		return;
	}
	relay_coord_fence_native(rc, now);
}

/* Called after the 500 ms quality judgement. No delivery statistic can
 * authorize exit: repaired frames remain missing from direct_permille. */
void relay_coord_auto_update(struct relay_coord *rc, uint16_t members,
	uint32_t now, bool applied, bool eligible)
{
	bool ready = relay_coord_ready(rc, members);
	if (!ready) {
		rc->auto_engaged = false;
	}
	/* A member that leaves owes nothing; one that rejoins starts unremembered. */
	rc->auto_poor_members &= rc->auto_engaged ? members : 0U;
	if (applied && !rc->auto_applied) rc->auto_applied_since = now;
	rc->auto_applied = applied;
	uint32_t native_age = rc->auto_native_since ? now - rc->auto_native_since : UINT32_MAX;
	/* After the slowest nonzero rate can qualify, the boundary no longer
	 * changes the silence verdict. Drop it well before the clock wraps. */
	if (native_age >= RC_MIN_EXPECTED * 16U * RC_WINDOW_MS) {
		rc->auto_native_since = 0;
	}
	if (!eligible || !ready) {
		rc->auto_members = members;
		rc_auto_restart(rc);
		(void)rc_auto_sustained(rc, 0U, 0U, now);
		return;
	}
	uint16_t outage = 0;
	bool fresh = true;
	for (unsigned i = 0; i < RC_MAX; i++) {
		if (!(members & RC_BIT(i))) continue;
		const struct rc_tracker *t = &rc->t[i];
		if (rc_direct_quiet(t, now, native_age)) {
			outage |= RC_BIT(i);
		}
		fresh &= t->seen && !rc_after(now, t->quality_ms, RC_AUTO_QUALITY_MAX_MS);
	}
	/* Isolated judgements below RC_WEAK_PERMILLE neither mark a member nor
	 * restart recovery; a weak streak, silence or stale quality restarts it.
	 * Only a streak as long as the entry window marks an untouched member. */
	uint16_t poor = rc_auto_weak(rc, members, now) | outage;
	uint16_t sustained = rc_auto_sustained(rc, poor, outage, now);
	if (rc->auto_engaged) rc->auto_poor_members |= sustained;
	if (members != rc->auto_members) {
		/* Preserve continuing members' streaks across a roster change. */
		rc->auto_members = members;
		rc_auto_restart(rc);
		return;
	}
	if (poor || !fresh) {
		rc_auto_restart(rc);
	} else if (!rc->auto_good_since) {
		/* The opening judgement covers time before this recovery window. */
		rc_auto_restart(rc);
		rc->auto_good_since = rc_auto_since(now);
	}
	if (!rc->auto_engaged && sustained && !rc->auto_exit_pending && native_age >= RC_AUTO_REENTRY_MS) {
		rc->auto_engaged = true;
		rc->auto_poor_members = poor; /* the trigger set */
		rc_auto_restart(rc);
	} else if (rc->auto_engaged && rc->auto_good_since
	    && (int32_t)(now - rc->auto_good_since) >= (int32_t)RC_AUTO_RECOVER_MS) {
		/* Untouched links need only stay non-weak. Every remembered link
		 * must pool the separate good threshold over the window. */
		bool owed = false, sampled = true;
		for (unsigned i = 0; i < RC_MAX; i++) {
			if (!(rc->auto_poor_members & RC_BIT(i))) continue;
			if (rc->t[i].recovery_expected < RC_MIN_EXPECTED) sampled = false;
			else if (rc->auto_balance[i] < 0) owed = true;
		}
		if (owed) {
			/* Consecutive windows: early loss is not averaged away. */
			rc_auto_restart(rc);
		} else if (sampled
			   && applied && rc_after(now, rc->auto_applied_since, RC_AUTO_HOLD_MS)) {
			rc->auto_engaged = false;
			rc->auto_exit_pending = true;
			rc->auto_poor_members = 0;
			rc_auto_restart(rc);
		}
	}
}

void relay_coord_tick(struct relay_coord *rc, uint16_t member_mask, uint32_t now)
{
	struct rc_judgement j[RC_MAX];
	struct rc_judgement jd[RC_MAX]; /* accumulated, see rc_accumulate() */

	for (uint8_t i = 0; i < RC_MAX; i++) {
		struct rc_tracker *t = &rc->t[i];
		struct rc_window *w = &rc->w[i];
		j[i] = rc_judge(w);
		if (w->rssi_count) {
			uint8_t avg = (uint8_t)(w->rssi_sum / w->rssi_count);
			t->rssi = t->rssi ? (uint8_t)((3U * t->rssi + avg) / 4U) : avg;
		}
		t->direct_window_weak = j[i].permille < RC_WEAK_PERMILLE;
		if (j[i].expected) {
			uint32_t sample = 16U * j[i].expected;
			uint32_t rate = t->rate_x16 ? (3U * t->rate_x16 + sample) / 4U : sample;
			t->rate_x16 = (uint16_t)(rate > UINT16_MAX ? UINT16_MAX : rate);
		}
		if (rc->auto_engaged && rc->auto_good_since) {
			rc_auto_pool(&rc->auto_balance[i], j[i]);
			unsigned expected = t->recovery_expected + (unsigned)j[i].expected;
			t->recovery_expected = expected < RC_MIN_EXPECTED ? expected : RC_MIN_EXPECTED;
		}
		jd[i] = rc_accumulate(t, w);
		if (jd[i].expected) {
			t->direct_permille = jd[i].permille;
			t->quality_ms = now;
			if (jd[i].permille < RC_WEAK_PERMILLE) {
				if (t->weak_windows < UINT8_MAX) {
					t->weak_windows++;
				}
			} else {
				t->weak_windows = 0;
			}

		}
	}
	memset(rc->w, 0, sizeof(rc->w));
	(void)member_mask;
}

void relay_coord_trailer(const struct relay_coord *rc, uint8_t id, uint8_t epoch,
	uint16_t member_mask, struct relay_pong_trailer *out)
{
	(void)rc; (void)id;
	*out = (struct relay_pong_trailer){.epoch = epoch, .member_mask = member_mask};
}

bool relay_coord_is_capable(const struct relay_coord *rc, uint8_t id)
{
	return id < RC_MAX && rc->t[id].capable;
}

void relay_coord_set_enabled(struct relay_coord *rc, bool enabled)
{
	rc->enabled = enabled;
	if (!enabled) {
		rc->auto_engaged = false;
		(void)rc_auto_sustained(rc, 0U, 0U, 0U);
		rc_auto_restart(rc);
	}
}

bool relay_coord_ready(const struct relay_coord *rc, uint16_t members)
{
	return rc->enabled && relay_coord_capable(rc, members);
}

bool relay_coord_requested(const struct relay_coord *rc, enum relay_mode mode, uint16_t members)
{
	return (mode == RELAY_MODE_FORCE || (mode == RELAY_MODE_AUTO && rc->auto_engaged))
		&& !(rc->native_test_members & members)
		&& relay_coord_ready(rc, members);
}

bool relay_coord_capable(const struct relay_coord *rc, uint16_t members)
{
	if (!members) {
		return false;
	}
	for (uint8_t id = 0; id < RC_MAX; id++) {
		if ((members & RC_BIT(id))
		    && (!rc->t[id].capable || rc->t[id].protocol_version != RELAY_PROTOCOL_VERSION)) {
			return false;
		}
	}
	return true;
}

/* Frame order, rather than the wrapping native sequence, governs HID in relay. */
void relay_coord_fast_reset(struct relay_coord *rc)
{
	memset(rc->watch, 0, sizeof(rc->watch));
	memset(rc->receipt, 0, sizeof(rc->receipt));
	rc->published_valid = 0;
	memset(rc->choice, 0, sizeof(rc->choice));
	memset(rc->peer, 0, sizeof(rc->peer));
	memset(rc->peer_evidence_ms, 0, sizeof(rc->peer_evidence_ms));
	rc->learn_members = 0;
	memset(rc->report_ms, 0, sizeof(rc->report_ms));
	rc->report_next = rc->survey_next = 0;
}

void relay_coord_receive(struct relay_coord *rc, uint8_t id, uint32_t frame)
{
	if ((unsigned)id >= RC_MAX) {
		return;
	}
#ifdef __ZEPHYR__
	unsigned key = irq_lock();
#endif
	struct rc_receipt *r = &rc->receipt[frame % (rc->cache_frames ? rc->cache_frames : 3U)];
	if (r->frame != frame) {
		r->frame = frame;
		r->received = 0;
	}
	r->received |= 1U << id;
#ifdef __ZEPHYR__
	irq_unlock(key);
#endif
}

/* Repair records are at most two frames old. Retain 32 publication bits so
 * a previously delivered older frame remains distinguishable from a unique
 * frame overtaken by a newer publication. Early radio receipts are separate. */
bool relay_coord_was_published(const struct relay_coord *rc, uint8_t id, uint32_t frame)
{
	if ((unsigned)id >= RC_MAX) {
		return false;
	}
	uint32_t age = rc->published[id] - frame;
	return (rc->published_valid & (1U << id)) && age < 32 &&
		(rc->published_history[id] & (1U << age));
}

/* Publication is in frame order, so a skipped frame can never be published
 * later: it was lost on both paths. Jumps over 80 frames are a restart, as in
 * check_packet_sequence(), and add no gaps. */
uint8_t relay_coord_skipped(const struct relay_coord *rc, uint8_t id, uint32_t frame)
{
	if (id >= RC_MAX || !(rc->published_valid & (1U << id))) {
		return 0;
	}
	int32_t advance = (int32_t)(frame - rc->published[id]);
	return advance > 1 && advance <= 80 ? (uint8_t)(advance - 1) : 0;
}

bool relay_coord_publish(struct relay_coord *rc, uint8_t id, uint32_t frame)
{
	if ((unsigned)id >= RC_MAX) {
		return false;
	}
	relay_coord_receive(rc, id, frame);
	if ((rc->published_valid & (1U << id)) && (int32_t)(frame - rc->published[id]) <= 0) {
		return false;
	}
	uint32_t advance = frame - rc->published[id];
	if (!(rc->published_valid & (1U << id)) || advance >= 32) {
		rc->published_history[id] = 1;
	} else {
		rc->published_history[id] = (rc->published_history[id] << advance) | 1U;
	}
	rc->published_valid |= 1U << id;
	rc->published[id] = frame;
	return true;
}

uint16_t relay_coord_peer_ratio(const struct rc_peer *p)
{
	return p->expected ? (uint32_t)p->heard * 1000U / p->expected : 0;
}

/* Directed evidence older than 10 s says nothing about the current layout. */
static void rc_peer_expire(struct rc_peer *p, uint32_t *evidence_ms, uint32_t now)
{
	if (relay_peer_expired(*evidence_ms, now)) {
		memset(p, 0, sizeof(*p));
		*evidence_ms = 0;
	}
}

/* Caller serializes this single live cell against incoming reports. */
void relay_coord_expire_peer(struct relay_coord *rc, unsigned helper,
	unsigned child, uint32_t now)
{
	if ((unsigned)helper >= RC_MAX || (unsigned)child >= RC_MAX) {
		return;
	}
	rc_peer_expire(&rc->peer[helper][child], &rc->peer_evidence_ms[helper][child], now);
}

static void rc_peer_capture(struct rc_peer *p, uint32_t *evidence_ms, uint8_t rssi, uint32_t now)
{
	rc_peer_expire(p, evidence_ms, now);
	if (rssi) {
		p->rssi_x8 = relay_rssi_avg_x8(p->rssi_x8, rssi);
	}
	*evidence_ms = now;
}

void relay_coord_capture(struct relay_coord *rc, uint8_t h, uint8_t child, uint8_t rssi, uint32_t now)
{
	if ((unsigned)h >= RC_MAX || (unsigned)child >= RC_MAX) {
		return;
	}
	rc_peer_capture(&rc->peer[h][child], &rc->peer_evidence_ms[h][child], rssi, now);
}

bool relay_coord_report_granted(const struct relay_control *grant, unsigned slot,
	const struct relay_peer_report *r)
{
	return r->helper < RC_MAX && r->session == grant->session && r->epoch == grant->epoch
		&& slot < grant->repair_count && grant->grants[slot].owner == r->helper
		&& !grant->grants[slot].children && (grant->members & RC_BIT(r->helper));
}

void relay_coord_observe(struct relay_coord *rc, uint8_t helper, uint8_t child,
	uint8_t expected, uint8_t heard, uint8_t rssi, uint32_t now)
{
	if (child >= RC_MAX) {
		return;
	}
	struct rc_peer *p = &rc->peer[helper][child];
	rc_peer_capture(p, &rc->peer_evidence_ms[helper][child], heard ? rssi : 0, now);
	/* A report can bring 239 stored counts up to 359 before halving.
	 * Heard never exceeds expected; both fit in bytes after decay. */
	unsigned total_expected = (unsigned)p->expected + expected;
	unsigned total_heard = (unsigned)p->heard + heard;
	if (total_expected >= 240U) {
		total_expected /= 2U;
		total_heard /= 2U;
	}
	p->expected = (uint8_t)total_expected;
	p->heard = (uint8_t)total_heard;
}

static bool rc_link_listener(const struct rc_peer peer[][RC_MAX], const struct rc_link_input *t,
	uint16_t members, uint8_t child, uint8_t h)
{
	if ((unsigned)h >= RC_MAX || (unsigned)child >= RC_MAX) return false;
	const struct rc_peer *p = &peer[h][child];
	/* Unknown peers may collect provisional evidence. A measured silent
	 * link must yield its repair slots; surveys can establish recovery. */
	return relay_can_overhear(members, h, child) && t[h].direct_permille >= RC_HEAD_MIN_PERMILLE &&
		!(p->expected >= 30U && p->heard == 0);
}

static bool rc_listener(const struct rc_plan_learn *rc, uint8_t child, uint8_t h)
{
	return rc_link_listener(rc->peer, rc->t, rc->learn_members, child, h);
}

static bool rc_better(const struct rc_peer peer[][RC_MAX], const struct rc_link_input *t,
	uint8_t child, uint8_t a, uint8_t b, const uint8_t *load)
{
	const struct rc_peer *pa = &peer[a][child], *pb = &peer[b][child];
	int diff = (int)relay_coord_peer_ratio(pa) - relay_coord_peer_ratio(pb);
	if (diff > 50 || diff < -50) {
		return diff > 0;
	}
	unsigned ra = pa->rssi_x8 ? pa->rssi_x8 : (t[a].rssi ? 8U * t[a].rssi : 2040U);
	unsigned rb = pb->rssi_x8 ? pb->rssi_x8 : (t[b].rssi ? 8U * t[b].rssi : 2040U);
	if (ra != rb) {
		return ra < rb;
	}
	return load[a] != load[b] ? load[a] < load[b] : a < b;
}

/* Rank eligible helpers for one child in the learning snapshot. */
static int rc_best_listener(const struct rc_learn_snapshot *rc, uint8_t child,
	const uint8_t *load, uint16_t excluded)
{
	int best = -1;
	for (uint8_t h = 0; h < RC_MAX; h++) {
		if ((excluded & RC_BIT(h)) || !rc_link_listener(rc->peer, rc->t, rc->learn_members, child, h)) continue;
		if (best >= 0) {
			const struct rc_peer *a = &rc->peer[h][child], *b = &rc->peer[best][child];
			/* With reports pending, a returned repair proves the directed
			 * path. Receiver RSSI alone says nothing about this child. */
			if (!a->heard && !b->heard && !!a->rssi_x8 != !!b->rssi_x8) {
				if (a->rssi_x8) best = h;
				continue;
			}
		}
		if (best < 0 || rc_better(rc->peer, rc->t, child, h, best, load)) best = h;
	}
	return best;
}

static void rc_learn_preferences(struct rc_learn_snapshot *rc, uint32_t now)
{
	for (uint8_t c = 0; c < RC_MAX; c++) {
		uint8_t load[RC_MAX] = {0};
		for (unsigned k = 0; k < 2; k++) {
			struct rc_choice *q = &rc->choice[c][k];
			q->valid = q->valid && rc_link_listener(rc->peer, rc->t, rc->learn_members, c, q->helper);
			if (q->valid) load[q->helper]++;
		}
		for (unsigned k = 0; k < 2; k++) {
			struct rc_choice *q = &rc->choice[c][k], *other = &rc->choice[c][1U-k];
			if (q->valid) {
				load[q->helper]--;
			}
			uint16_t excluded = k && other->valid && other->helper < RC_MAX ? RC_BIT(other->helper) : 0;
			int best = rc_best_listener(rc, c, load, excluded);
			bool replace = !q->valid;
			if (q->valid && best >= 0 && best != q->helper) {
				const struct rc_peer *old = &rc->peer[q->helper][c], *p = &rc->peer[best][c];
				int margin = (int)relay_coord_peer_ratio(p) - relay_coord_peer_ratio(old);
				bool beats = margin >= 50 || (margin >= -50 && margin <= 50 &&
					p->rssi_x8 && (!old->rssi_x8 || old->rssi_x8 >= p->rssi_x8 + 48U));
				bool failed = old->expected >= 30 && relay_coord_peer_ratio(old) < 900;
				if (failed) {
					replace = true;
				} else if (beats && rc_after(now, q->since_ms, 1000U)) {
					q->streak = q->streak && q->challenger == best ? q->streak + 1U : 1U;
					q->challenger = best;
					replace = q->streak >= 2;
				} else {
					q->streak = 0;
				}
			} else {
				q->streak = 0;
			}
			if (replace) {
				if (other->valid && best == other->helper) {
					load[other->helper]--;
					*other = (struct rc_choice){.valid = q->valid, .helper = q->helper, .since_ms = now};
					if (other->valid) load[other->helper]++;
				}
				*q = (struct rc_choice){.valid = best >= 0, .helper = best < 0 ? 0 : best, .since_ms = now};
			}
			if (q->valid) {
				load[q->helper]++;
			}
		}
	}
}

/* Bounded alternating-path search. Each helper is visited once and each
 * existing choice queued at most once. No recursion on the stats stack. */
static bool rc_cover(struct rc_learn_snapshot *rc, struct rc_choice preferred[RC_MAX][2],
	uint8_t *load, uint8_t child, unsigned kind, uint32_t now)
{
	uint8_t queue[2 * RC_MAX], parent[2 * RC_MAX];
	unsigned count = 1;
	uint16_t visited = 0;
	queue[0] = 2U * child + kind;
	parent[queue[0]] = 0xff;
	for (unsigned at = 0; at < count; at++) {
		unsigned node = queue[at], c = node / 2U, k = node % 2U;
		const struct rc_choice *other = &rc->choice[c][1U-k];
		uint16_t excluded = other->valid && other->helper < RC_MAX ? RC_BIT(other->helper) : 0;
		for (unsigned n = 0; n < RC_MAX; n++) {
			int best = rc_best_listener(rc, c, load, visited | excluded);
			const struct rc_choice *want = &preferred[c][k];
			if (!n && want->valid && !(visited & RC_BIT(want->helper)) &&
			    rc_link_listener(rc->peer, rc->t, rc->learn_members, c, want->helper) &&
			    !(rc->choice[c][1U-k].valid && rc->choice[c][1U-k].helper == want->helper)) best = want->helper;
			if (best < 0) break;
			visited |= RC_BIT(best);
			if (load[best] < RELAY_MAX_CHILDREN) {
				/* Rotate assignments back to the newly covered root. */
				for (unsigned move = node; move != 0xff; move = parent[move]) {
					struct rc_choice *q = &rc->choice[move/2U][move%2U];
					const struct rc_choice *pref = &preferred[move/2U][move%2U];
					unsigned old = q->helper;
					if (q->valid) load[old]--;
					*q = pref->valid && pref->helper == best ? *pref :
						(struct rc_choice){.valid=true, .helper=best, .since_ms=now};
					load[best]++;
					best = old;
				}
				return true;
			}
			for (unsigned next = 0; next < 2U * RC_MAX; next++) {
				const struct rc_choice *q = &rc->choice[next/2U][next%2U];
				if (q->valid && q->helper == best) {
					parent[next] = node;
					queue[count++] = next;
				}
			}
		}
	}
	return false;
}

void relay_learn_snapshot_tick(struct rc_learn_snapshot *rc, uint32_t now)
{
	uint8_t load[RC_MAX] = {0};
	rc_learn_preferences(rc, now);
	struct rc_choice preferred[RC_MAX][2];
	memcpy(preferred, rc->choice, sizeof(preferred));
	memset(rc->choice, 0, sizeof(rc->choice));
	/* Weak primaries, weak backups, healthy primaries, healthy backups.
	 * Augmentation retains all coverage already allocated at higher priority. */
	for (unsigned phase = 0; phase < 4; phase++) {
		for (uint8_t c = 0; c < RC_MAX; c++) {
			bool weak = rc->t[c].direct_permille < RC_HEAD_MIN_PERMILLE;
			if (weak != (phase < 2)) continue;
			(void)rc_cover(rc, preferred, load, c, phase % 2, now);
		}
	}
}

void relay_plan_snapshot_watch(struct rc_plan_snapshot *rc, struct relay_control *c)
{
	rc->learn.learn_members = c->members;
	c->primary_valid = c->backup_valid = 0;
	memset(c->helpers, 0, sizeof(c->helpers));
	for (uint8_t child = 0; child < RC_MAX; child++) {
		for (unsigned k = 0; k < 2; k++) {
			const struct rc_plan_choice *q = &rc->learn.choice[child][k];
			if (!q->valid || !rc_listener(&rc->learn, child, q->helper)) {
				continue;
			}
			c->helpers[child] |= q->helper << (k * 4U);
			if (k) c->backup_valid |= RC_BIT(child);
			else c->primary_valid |= RC_BIT(child);
		}
	}
}

static uint16_t rc_watch_helpers(const struct rc_watch *w, unsigned child)
{
	if (w->survey & RC_BIT(child)) return w->members;
	uint16_t helpers = 0;
	if (w->primary_valid & RC_BIT(child)) helpers |= RC_BIT(w->helpers[child] & 15U);
	if (w->backup_valid & RC_BIT(child)) helpers |= RC_BIT(w->helpers[child] >> 4);
	return helpers;
}

static bool rc_watch_matches(const struct rc_watch *w, const struct relay_control *c, uint32_t frame)
{
	return w->frame == frame && w->session == c->session && w->epoch == c->epoch && w->members == c->members;
}

void relay_coord_fill_watch_gaps(struct relay_coord *rc, const struct relay_control *c)
{
	unsigned depth = rc->cache_frames ? rc->cache_frames : RELAY_CACHE_FRAMES;
	if (rc_watch_matches(&rc->watch[c->frame % depth], c, c->frame)) {
		return;
	}

	/* A published watch starts one frame after control. Its roles can still
	 * capture in the following two frames, even with no intervening broadcast.
	 * Keep those capture watches until their records age out of the cache. */
	unsigned gap = 1;
	const struct rc_watch *last;
	for (;;) {
		uint32_t frame = c->frame - gap;
		last = &rc->watch[frame % depth];
		if (last->frame == frame && last->members && !last->carried) {
			if (!rc_watch_matches(last, c, frame)) {
				return;
			}
			break;
		}
		if (++gap >= depth + RELAY_CACHE_FRAMES - 1U) {
			return;
		}
	}

	uint32_t prior_frame = last->frame - 1U;
	const struct rc_watch *prior = &rc->watch[prior_frame % depth];
	bool prior_valid = !prior->carried && rc_watch_matches(prior, c, prior_frame);
	for (unsigned ahead = 1; ahead < RELAY_CACHE_FRAMES && ahead <= gap; ahead++) {
		if (gap - ahead >= depth) {
			continue;
		}
		uint32_t frame = last->frame + ahead;
		struct rc_watch *held = &rc->watch[frame % depth];
		if (rc_watch_matches(held, c, frame)) {
			continue;
		}
		*held = (struct rc_watch){
			.frame = frame, .session = c->session, .epoch = c->epoch, .members = c->members,
			.carried = true, .primary_valid = last->primary_valid, .backup_valid = last->backup_valid,
		};
		memcpy(held->helpers, last->helpers, sizeof(held->helpers));
		for (unsigned child = 0; child < RC_MAX; child++) {
			held->listeners[child] = rc_watch_helpers(last, child);
			if (ahead == 1U && prior_valid) {
				held->listeners[child] |= rc_watch_helpers(prior, child);
			}
		}
	}
}

static bool rc_narrow_pool(const struct relay_control *c)
{
	return c->repair_count <= 3U;
}

static bool rc_rescue_better(
	const struct rc_plan_snapshot *rc,
	bool narrow,
	uint16_t tried,
	unsigned child,
	unsigned h,
	int incumbent,
	const uint8_t *load
)
{
	if (incumbent < 0) return true;
	bool old = (tried & RC_BIT(incumbent)) != 0;
	bool retry = (tried & RC_BIT(h)) != 0;
	if (old != retry) {
		return old;
	}
	if (narrow) {
		/* Rescue capacity needs the best measured copy probability. Do not trade
		 * several percent of capture for a small RSSI advantage at last chance. */
		unsigned candidate = relay_coord_peer_ratio(&rc->learn.peer[h][child]);
		unsigned previous = relay_coord_peer_ratio(&rc->learn.peer[incumbent][child]);
		if (candidate != previous) {
			return candidate > previous;
		}
	}
	return rc_better(rc->learn.peer, rc->learn.t, child, h, incumbent, load);
}

/* Capture history is permission to listen, not proof of capture. Try up to two eligible
 * alternates for a missing record, oldest first, never inferred from RSSI alone.
 * The frozen step rechecks that the selected record is still missing. */
static void rc_plan_rescue(const struct rc_plan_snapshot *rc, const struct relay_control *c,
	struct rc_grant_plan *p)
{
	for (unsigned remaining = relay_control_cache_frames(c); remaining > 0; remaining--) {
		unsigned age = remaining - 1U;
		uint32_t frame = c->frame - age;
		const struct rc_watch *w = &rc->watch[frame % (rc->cache_frames ? rc->cache_frames : 3U)];
		const struct rc_receipt *r = &rc->receipt[frame % (rc->cache_frames ? rc->cache_frames : 3U)];
		if (w->frame != frame || w->session != c->session || w->epoch != c->epoch ||
		    w->members != c->members) continue;
		uint16_t missing = c->expected & ~(r->frame == frame ? r->received : 0);
		unsigned first = 0;
		uint16_t tail = missing;
		if (rc_narrow_pool(c)) {
			/* A narrow pool cannot leave the same later-ID child behind on every
			 * tied deadline. Rotate the first rescue among the missing children. */
			uint16_t pivot = missing;
			unsigned rank = missing ? c->frame % relay_mask_count(missing) : 0;
			while (rank--) {
				pivot &= pivot - 1U;
			}
			first = pivot ? __builtin_ctz((unsigned)pivot) : 0;
			tail = missing & (uint16_t)(0xffffU << first);
		}
		while (missing) {
			unsigned child;
			if (rc_narrow_pool(c)) {
				child = __builtin_ctz((unsigned)(tail ? tail : missing));
				missing &= ~RC_BIT(child);
				tail &= ~RC_BIT(child);
			} else {
				child = __builtin_ctz((unsigned)missing);
				missing &= missing - 1U;
			}
			uint16_t listeners = w->listeners[child] | rc_watch_helpers(w, child);
			int best = -1, second = -1;
			uint16_t tried = w->rescue_tried[child];
			const uint8_t load[RC_MAX] = {0};
			for (unsigned h = 0; h < RC_MAX; h++) {
				if (!(listeners & RC_BIT(h)) ||
				    ((w->primary_valid & RC_BIT(child)) && (w->helpers[child] & 15U) == h) ||
				    ((w->backup_valid & RC_BIT(child)) && (w->helpers[child] >> 4) == h) ||
				    !relay_can_overhear(w->members, h, child) || !rc_listener(&rc->learn, child, h)) continue;
				if (rc_rescue_better(rc, rc_narrow_pool(c), tried, child, h, best, load)) {
					second = best;
					best = h;
				} else if (rc_rescue_better(rc, rc_narrow_pool(c), tried, child, h, second, load)) {
					second = h;
				}
			}
			if (best >= 0) {
				p->rescue_child = RC_BIT(child);
				p->rescue_helper = best;
				p->rescue_second = second < 0 ? RELAY_OWNER_IDLE : (unsigned)second;
				p->rescue_age = age;
				return;
			}
		}
	}
}

/* Reserve a late opportunity for the oldest debt. A holder that previously
 * raced R0 gets a retry after preparation time; otherwise try the qualified
 * alternate already selected by rescue planning. Coverage is permission from
 * the capture-frame watch, never an assumption that the cache holds a copy. */
static void rc_plan_emergency(const struct rc_plan_snapshot *rc, const struct relay_control *c, struct rc_grant_plan *p)
{
	const unsigned age = relay_control_cache_frames(c) - 1U;
	const struct rc_watch *w = &rc->watch[(c->frame - age) % (rc->cache_frames ? rc->cache_frames : 3U)];
	if (!p->rescue_child || p->rescue_age != age) {
		return;
	}
	unsigned child = __builtin_ctz((unsigned)p->rescue_child);
	unsigned helper = p->rescue_helper;
	int retry = -1;
	const uint8_t load[RC_MAX] = {0};
	for (unsigned h = 0; h < RC_MAX; h++) {
		if (!(w->r0_only[child] & RC_BIT(h)) || !relay_can_overhear(w->members, h, child)
			|| !rc_listener(&rc->learn, child, h)) {
			continue;
		}
		if (retry < 0 || rc_better(rc->learn.peer, rc->learn.t, child, h, retry, load)) {
			retry = h;
		}
	}
	if (retry >= 0) {
		helper = retry;
	}
	p->emergency_child = p->rescue_child;
	p->emergency_helper = helper;
	for (unsigned ch = 0; ch < RC_MAX; ch++) {
		if (!(c->expected & RC_BIT(ch)) || !relay_can_overhear(w->members, helper, ch)
			|| !rc_listener(&rc->learn, ch, helper)) {
			continue;
		}
		if ((w->listeners[ch] | rc_watch_helpers(w, ch)) & RC_BIT(helper)) {
			p->emergency_coverage |= RC_BIT(ch);
		}
	}
	p->emergency_coverage |= p->emergency_child;
}

/* Diagnostic only, before freeze. Flags: listener, primary, backup,
 * topology, uplink, silent, tried, eligible, selected, other choice. Rank
 * includes ineligible peers so the historical ordering can be reconstructed. */
#ifdef CONFIG_RELAY_RESCUE_DIAGNOSTICS
static void
rc_rescue_diagnose(const struct rc_plan_snapshot *rc, const struct relay_control *c, const struct rc_grant_plan *p)
{
	const uint8_t load[RC_MAX] = {0};
	for (unsigned age = 0; age < relay_control_cache_frames(c); age++) {
		uint32_t frame = c->frame - age;
		const struct rc_watch *w = &rc->watch[frame % (rc->cache_frames ? rc->cache_frames : 3U)];
		const struct rc_receipt *r = &rc->receipt[frame % (rc->cache_frames ? rc->cache_frames : 3U)];
		if (w->frame != frame || w->session != c->session || w->epoch != c->epoch || w->members != c->members) {
			continue;
		}
		uint16_t missing = c->expected & ~(r->frame == frame ? r->received : 0);
		for (unsigned child = 0; child < RC_MAX; child++) {
			if (!(missing & RC_BIT(child)) || !ledger_child_enabled(child)) {
				continue;
			}
			uint16_t listeners = w->listeners[child] | rc_watch_helpers(w, child);
			uint16_t tried = w->rescue_tried[child];
			for (unsigned h = 0; h < RC_MAX; h++) {
				bool listener = listeners & RC_BIT(h);
				bool primary = (w->primary_valid & RC_BIT(child)) && (w->helpers[child] & 15U) == h;
				bool backup = (w->backup_valid & RC_BIT(child)) && (w->helpers[child] >> 4) == h;
				bool topology
					= relay_can_overhear(w->members, h, child) && relay_can_overhear(rc->learn.learn_members, h, child);
				bool uplink = rc->learn.t[h].direct_permille >= RC_HEAD_MIN_PERMILLE;
				bool silent = rc->learn.peer[h][child].expected >= 30U && rc->learn.peer[h][child].heard == 0;
				bool eligible = listener && !primary && !backup && topology && uplink && !silent;
				bool choice = p->rescue_child == RC_BIT(child) && p->rescue_age == age;
				unsigned flags = listener | (primary << 1) | (backup << 2) | (topology << 3) | (uplink << 4)
							   | (silent << 5) | (!!(tried & RC_BIT(h)) << 6) | (eligible << 7)
							   | (choice && (p->rescue_helper == h || p->rescue_second == h) ? 256U : 0U)
							   | (p->rescue_child && !choice ? 512U : 0U);
				unsigned rank = 0;
				for (unsigned j = 0; j < RC_MAX; j++) {
					if (j != h && rc_rescue_better(rc, rc_narrow_pool(c), tried, child, j, h, load)) {
						rank++;
					}
				}
				ledger_note(c->session, frame, child, LEDGER_CANDIDATE_FLAGS, flags, h, age);
				ledger_note(c->session, frame, child, LEDGER_CANDIDATE_UPLINK, rc->learn.t[h].direct_permille, h, age);
				ledger_note(c->session, frame, child, LEDGER_CANDIDATE_RANK, rank, h, age);
			}
		}
	}
}
#endif

static inline bool rc_has_overhear_candidate(uint16_t members, unsigned child)
{
	int slot = relay_member_slot(members, (uint8_t)child);
	unsigned count = (unsigned)__builtin_popcount((unsigned)members);
	return slot >= 0 && (slot >= 2 || (unsigned)slot + 2U < count);
}

static inline unsigned rc_survey_period_frames(uint16_t hearable)
{
	unsigned count = (unsigned)__builtin_popcount((unsigned)hearable);
	if (count == 0U) {
		return RC_SURVEY_MAX_PERIOD_FRAMES;
	}
	unsigned period = RC_SURVEY_TARGET_REVISIT_FRAMES / count;
	if (period > RC_SURVEY_MAX_PERIOD_FRAMES) {
		return RC_SURVEY_MAX_PERIOD_FRAMES;
	}
	return period < RC_SURVEY_MIN_PERIOD_FRAMES ? RC_SURVEY_MIN_PERIOD_FRAMES : period;
}

static void rc_finish_demand(struct relay_control *c, const struct rc_grant_plan *p, uint8_t *wire);
/* Selection scans run before the mask freeze. Ties retain rotation order. */
void relay_plan_snapshot_grants(struct rc_plan_snapshot *rc, struct relay_control *c,
	struct rc_grant_plan *p, uint32_t now_ms, bool stage_maintenance)
{
	for (unsigned i = 0; i < RELAY_REPAIR_MAX; i++) {
		c->grants[i] = (struct relay_grant){.owner = RELAY_OWNER_IDLE};
	}
	c->maintenance_owner = RELAY_OWNER_IDLE;
	c->flags &= ~RELAY_CONTROL_MAINTENANCE;
	*p = (struct rc_grant_plan){.now_ms = now_ms, .maintenance = -1, .reporter = -1};
	uint32_t oldest_m = 0, oldest_r = 0;
	uint16_t blocked = 0;
	uint16_t hearable = 0;
	for (unsigned n = 0; n < RC_MAX; n++) {
		unsigned id = (rc->maintenance_next + n) % RC_MAX;
		if ((c->members & RC_BIT(id)) && rc_has_overhear_candidate(c->members, id)) {
			hearable |= RC_BIT(id);
		}
		if (rc->learn.t[id].direct_permille < RC_REACTIVE_SURVEY_PERMILLE) p->fresh_survey |= RC_BIT(id);
		if (!rc->learn.t[id].direct_permille && (c->expected & RC_BIT(id))) blocked |= RC_BIT(id);
		uint32_t age = now_ms - rc->maintenance_ms[id];
		if ((c->members & RC_BIT(id)) && (stage_maintenance || age >= RC_MAINTENANCE_MS) &&
		    (p->maintenance < 0 || age > oldest_m)) {
			p->maintenance = id;
			oldest_m = age;
		}
		id = (rc->report_next + n) % RC_MAX;
		age = now_ms - rc->report_ms[id];
		if ((c->members & RC_BIT(id)) && age >= 1000U &&
		    (p->reporter < 0 || age > oldest_r)) {
			p->reporter = id;
			oldest_r = age;
		}
	}
	/* A tracker that misses control frame can still listen under either of the preceding
	 * two control frame plans. Match its unchanged three-frame control lifetime exactly.
	 * Keep raw plans separate so inherited listeners cannot extend themselves. */
	for (unsigned child = 0; child < RC_MAX; child++) {
		if (c->primary_valid & RC_BIT(child))
			p->next_listeners[child] |= RC_BIT(c->helpers[child] & 15U);
		if (c->backup_valid & RC_BIT(child))
			p->next_listeners[child] |= RC_BIT(c->helpers[child] >> 4);
	}
	for (unsigned age = 0; age < 2U; age++) {
		uint32_t frame = c->frame - age;
		const struct rc_watch *w = &rc->watch[frame % (rc->cache_frames ? rc->cache_frames : 3U)];
		if (w->carried || !rc_watch_matches(w, c, frame)) continue;
		for (unsigned child = 0; child < RC_MAX; child++)
			p->next_listeners[child] |= rc_watch_helpers(w, child);
	}
	/* A repaired weak uplink still needs alternate copies on the next frame.
	 * Keep the existing two-survey cap; exclude members with no non-adjacent listener. */
	p->fresh_survey |= ~(c->primary_valid | c->backup_valid);
	p->fresh_survey &= hearable;
	rc_plan_rescue(rc, c, p);
	if (rc_narrow_pool(c)) {
		rc_plan_emergency(rc, c, p);
	}
#ifdef CONFIG_RELAY_RESCUE_DIAGNOSTICS
	rc_rescue_diagnose(rc, c, p);
#endif
	if (c->repair_count < 2U) {
		p->maintenance = -1;
	}
	p->urgent = p->maintenance >= 0
			 && (stage_maintenance || oldest_m >= RC_MAINTENANCE_URGENT_MS
				 || (c->on_demand && c->frame % RELAY_MAINTENANCE_PAIR_PERIOD == 0));
	unsigned survey_period = rc_survey_period_frames(hearable);
	if (hearable && c->frame % survey_period == 0) {
		for (unsigned n = 0; n < RC_MAX; n++) {
			unsigned child = (rc->survey_next + n) % RC_MAX;
			if (hearable & RC_BIT(child)) {
				p->survey = RC_BIT(child);
				p->survey_next = (child + 1U) % RC_MAX;
				break;
			}
		}
	} else {
		/* Reactive surveys begin after a miss. Keep extra listeners ready
		 * for the next isolated miss on an intermittent weak direct path.
		 * One preplanned survey leaves the existing second survey available
		 * for missing records. Periodic exploration keeps its own cursor. */
		unsigned weakest = RC_REACTIVE_SURVEY_PERMILLE;
		for (unsigned n = 0; n < RC_MAX; n++) {
			unsigned child = (rc->survey_next + n) % RC_MAX;
			unsigned direct = rc->learn.t[child].direct_permille;
			if ((hearable & RC_BIT(child)) && (direct || (c->expected & RC_BIT(child))) && direct < weakest) {
				weakest = direct;
				p->survey = RC_BIT(child);
			}
		}
		p->survey_next = rc->survey_next;
		/* A fully blocked but active source still needs listening coverage.
		 * Rotate zero-direct ties so simultaneous drops share that coverage. */
		if (p->survey && weakest == 0) {
			p->survey_next = (__builtin_ctz((unsigned)p->survey) + 1U) % RC_MAX;
		}
	}
	for (unsigned age = 0; age < relay_control_cache_frames(c); age++) {
		uint32_t frame = c->frame - age;
		const struct rc_watch *w = &rc->watch[frame % (rc->cache_frames ? rc->cache_frames : 3U)];
		p->receipt_index[age] = frame % (rc->cache_frames ? rc->cache_frames : 3U);
		if (rc_watch_matches(w, c, frame)) {
#ifdef CONFIG_RELAY_FRAME_LEDGER
			p->ledger_watch[age].survey = w->survey;
			memcpy(p->ledger_watch[age].helpers, w->helpers, sizeof(w->helpers));
#endif
			if (c->on_demand) {
				for (unsigned ch = 0; ch < RC_MAX; ch++) {
					uint16_t holders = w->listeners[ch] | rc_watch_helpers(w, ch);
					for (unsigned h = 0; h < RC_MAX; h++) {
						if ((holders & RC_BIT(h)) && rc_listener(&rc->learn, ch, h)) {
							p->demand_eligible[age] |= RC_BIT(ch);
							if (!age) {
								p->fresh_helper[ch] = h;
								p->fresh_candidates |= RC_BIT(ch);
								p->fresh_coverage[h] |= RC_BIT(ch);
							}
							break;
						}
					}
				}
			}

			for (unsigned copy = 0; copy < 2; copy++) {
				uint16_t children = (copy ? w->backup_valid : w->primary_valid);
				while (children) {
					unsigned child = __builtin_ctz((unsigned)children);
					children &= children - 1U;
					/* On an aged miss, alternate the lead lane when both original
					 * reservations exist. The primary then gets a later slot
					 * instead of repeatedly racing R0 with retained records.
					 * Even frames lead with backup, odd frames with primary.
					 * Fresh repairs and single-helper records keep their order. */
					unsigned selected_copy
						= age && !(c->frame & 1U) && (w->primary_valid & w->backup_valid & RC_BIT(child)) ? 1U - copy
																										  : copy;
					unsigned h = (w->helpers[child] >> (selected_copy * 4U)) & 15U;
					/* The planned alternate must not wait behind another failed
					 * reservation for this exact retained frame. Reuse the one
					 * existing rescue search; keep the other original lane. */
					if (age && !copy && p->rescue_age == age && p->rescue_child == RC_BIT(child)
						&& (w->rescue_tried[child] & RC_BIT(h))
						&& !(w->rescue_tried[child] & RC_BIT(p->rescue_helper))) {
						h = p->rescue_helper;
					}
					if ((unsigned)h >= RC_MAX) continue;
					if (c->on_demand) {
						unsigned lane = 4U - age, bit = copy * 16U + child;
						if (!age && rc_listener(&rc->learn, child, h)) {
							/* Replace the provisional listener with the actual
							 * static primary lane, then retain its backup too. */
							if (!copy && (p->fresh_candidates & RC_BIT(child))) {
								p->fresh_coverage[p->fresh_helper[child]] &= ~RC_BIT(child);
							}
							p->fresh_helper[bit] = h;
							p->fresh_candidates |= 1U << bit;
							p->fresh_coverage[h] |= 1U << bit;
						}
						p->demand_helper[lane][bit] = h;
						p->demand_children[lane][h] |= 1U << bit;
						p->demand_candidates[lane] |= 1U << bit;
						continue;
					}
					unsigned position;
					if (rc_narrow_pool(c)) {
						/* A narrow pool must try the backup of an expiring record
						 * before spending its remaining capacity on younger work. */
						position = ((2U - age) * 2U + copy) * RELAY_MAX_TRACKERS + child;
					} else {
						position = (copy * 3U + 2U - age) * 16U + child;
					}
					/* Several fully blocked children can exhaust a static pool
					 * while an already-open grant still has payload space. An
					 * assigned alternate that returned this child's data can fill
					 * that grant without opening a slot or changing the age order. */
					if (!copy && !rc_narrow_pool(c) && (blocked & (blocked - 1U)) &&
					    (blocked & w->primary_valid & w->backup_valid & RC_BIT(child))) {
						unsigned alt = (w->helpers[child] >> (selected_copy ? 0 : 4U)) & 15U;
						if (rc->learn.peer[alt][child].rssi_x8 && rc_listener(&rc->learn, child, alt))
							p->children[position / 32U][alt] |= 1U << (position % 32U);
					}
					p->helper[position / 32U][position % 32U] = h;
					p->children[position / 32U][h] |= 1U << (position % 32U);
					p->candidates[position / 32U] |= 1U << (position % 32U);
				}
			}
		}
	}
	if (c->on_demand) {
		for (unsigned age = 0; age < 5; age++) {
			const struct rc_receipt *r = &rc->receipt[p->receipt_index[age]];
			relay_control_missing(c, age) = c->expected & ~(r->frame == c->frame - age ? r->received : 0);
		}
		/* A two-slot maintenance exchange must not consume the last repair
		 * capacity for retained qualified poses. It resumes once both fit. */
		uint16_t aged = 0;
		for (unsigned age = 1; age < 5; age++) {
			aged |= relay_control_missing(c, age) & p->demand_eligible[age];
		}
		if (!stage_maintenance && aged && c->repair_count < relay_mask_count(aged) + 2U) {
			p->maintenance = -1;
			p->urgent = false;
		}

		uint8_t wire[72];
		relay_control_encode(wire, c);
		rc_finish_demand(c, p, wire);
		relay_coord_read_grants(c, wire);
		for (unsigned i = 0; i < c->repair_count; i++) {
			unsigned h = c->grants[i].owner;
			uint32_t children = c->grants[i].children;
			p->planned_fresh |= h < RC_MAX ? p->fresh_coverage[h] & (children | (children << 16)) : 0;
		}
	}
}

static void rc_apply_maintenance(struct relay_control *c,
	const struct rc_grant_plan *p)
{
	c->maintenance_owner = p->maintenance;
	c->flags |= RELAY_CONTROL_MAINTENANCE;
	c->grants[0] = (struct relay_grant){.owner = RELAY_OWNER_MAINTENANCE};
	c->grants[1] = c->grants[0];
}

/* Attribute provenance: Frozen allocator is included in linked 10,000-payload equivalence and round 11 encode-cycle evidence. Retain its call/placement boundary. */
static inline __attribute__((always_inline)) uint16_t rc_take_records(uint32_t *pending,
	uint32_t candidates, unsigned *capacity)
{
	uint32_t records = *pending & candidates;
	uint32_t rest = records;
	/* All callers start with at most three records. Spell out that bound
	 * so the frozen encoder pays no loop-back branch for each record. */
	if (rest && *capacity) {
		rest &= rest - 1U;
		(*capacity)--;
	}
	if (rest && *capacity) {
		rest &= rest - 1U;
		(*capacity)--;
	}
	if (rest && *capacity) {
		rest &= rest - 1U;
		(*capacity)--;
	}
	uint32_t selected = records ^ rest;
	*pending &= ~selected;
	return selected | (selected >> 16);
}

/* Share the allocator while keeping the post-arm record scan optimized. */
#if defined(__GNUC__) && !defined(__clang__)
__attribute__((optimize("O2")))
#endif
RELAY_RAMFUNC __attribute__((noinline)) void relay_coord_finish_static_frozen(
	struct relay_control *c, const struct rc_grant_plan *p, uint8_t *wire)
{
	unsigned limit = c->repair_count;
	bool narrow = rc_narrow_pool(c);
	if (!limit) {
		return;
	}

	bool emergency = narrow && (c->missing[2] & p->emergency_child) != 0;
	if (emergency) {
		limit--;
		wire[RELAY_CONTROL_OFF_OWNERS + limit] = p->emergency_helper;
		relay_put_be16(
			wire + RELAY_CONTROL_OFF_CHILDREN + 2U * limit,
			p->emergency_coverage & (c->missing[0] | c->missing[1] | c->missing[2])
		);
	}

	unsigned idle = 0;
	if (p->urgent && c->repair_count >= 2U) {
		rc_apply_maintenance(c, p);

		wire[RELAY_CONTROL_OFF_OWNERS] = wire[RELAY_CONTROL_OFF_OWNER_SECOND] = RELAY_OWNER_MAINTENANCE;
		/* A two-slot maintenance reservation can replace the emergency
		 * repair in R1. Its old child mask must not remain on the wire. */
		if (c->repair_count == 2U) {
			relay_put_be16(wire + RELAY_CONTROL_OFF_CHILDREN + 2U, 0);
		}

		idle = 2;
	}

	/* Full pool: primary oldest first, then backup oldest first.
	 * Narrow pool: both lanes of an older deadline precede younger work.
	 * Fill one helper's next three records ahead of the scan. Removing those
	 * records leaves exactly the next slot-opening record of the single-pass
	 * algorithm, including a fourth record for the same helper. */

	uint32_t a = (c->missing[2] | ((uint32_t)c->missing[narrow ? 2 : 1] << 16)) & p->candidates[0];
	uint32_t b = ((narrow ? c->missing[1] : c->missing[0]) |
		      ((uint32_t)c->missing[narrow ? 1 : 2] << 16)) & p->candidates[1];
	uint32_t d = (c->missing[narrow ? 0 : 1] | ((uint32_t)c->missing[0] << 16)) & p->candidates[2];

	while (idle < limit && (a | b | d)) {
		unsigned helper = a ? p->helper[0][__builtin_ctz(a)]
						: b ? p->helper[1][__builtin_ctz(b)]
							: p->helper[2][__builtin_ctz(d)];
		unsigned capacity = RELAY_MAX_CHILDREN;
		uint16_t children = rc_take_records(&a, p->children[0][helper], &capacity);
		if (capacity) {
			children |= rc_take_records(&b, p->children[1][helper], &capacity);
		}
		if (capacity) {
			children |= rc_take_records(&d, p->children[2][helper], &capacity);
		}
		wire[RELAY_CONTROL_OFF_OWNERS + idle] = helper;
		relay_put_be16(wire + RELAY_CONTROL_OFF_CHILDREN + 2U * idle, children);
		idle++;
	}

	unsigned repair_end = idle;
	if (p->maintenance >= 0 && idle == 0 && c->repair_count >= 2U) {
		rc_apply_maintenance(c, p);

		wire[RELAY_CONTROL_OFF_OWNERS] = wire[RELAY_CONTROL_OFF_OWNER_SECOND] = RELAY_OWNER_MAINTENANCE;
		/* A two-slot maintenance reservation can replace the emergency
		 * repair in R1. Its old child mask must not remain on the wire. */
		if (c->repair_count == 2U) {
			relay_put_be16(wire + RELAY_CONTROL_OFF_CHILDREN + 2U, 0);
		}

		idle = 2;
	}
	c->survey = p->survey;
	uint16_t failed = c->missing[0] & p->fresh_survey;
	for (unsigned age = 1; age < RELAY_CACHE_FRAMES; age++) {
		failed |= c->missing[age];
	}
	failed &= c->members;
	unsigned surveys = c->survey != 0;
	failed &= ~c->survey;
	while (failed && surveys < 2) {
		unsigned child = __builtin_ctz((unsigned)failed);
		failed &= failed - 1U;
		surveys++;
		c->survey |= RC_BIT(child);
	}
	if (p->reporter >= 0 && idle < limit) {
		wire[RELAY_CONTROL_OFF_OWNERS + idle++] = p->reporter;
	}
	/* Prefer a surveyed alternate over a same-helper retry in otherwise idle
	 * capacity. Helpers retain refused records but suppress successful ones.
	 * All distinct repairs, maintenance and reports keep their priority. */
	unsigned retry = p->urgent ? 2U : 0U;
	if (idle < limit && (c->missing[p->rescue_age] & p->rescue_child)) {
		wire[RELAY_CONTROL_OFF_OWNERS + idle] = p->rescue_helper;
		relay_put_be16(wire + RELAY_CONTROL_OFF_CHILDREN + 2U * idle, p->rescue_child);
		/* A second distinct survey copy uses only another otherwise idle slot. */
		if (++idle < limit && p->rescue_second < RC_MAX) {
			wire[RELAY_CONTROL_OFF_OWNERS + idle] = p->rescue_second;
			relay_put_be16(wire + RELAY_CONTROL_OFF_CHILDREN + 2U * idle, p->rescue_child);
		}
	} else if (idle < limit && retry < repair_end) {
		wire[RELAY_CONTROL_OFF_OWNERS + idle] = wire[RELAY_CONTROL_OFF_OWNERS + retry];
		wire[RELAY_CONTROL_OFF_CHILDREN + 2U * idle] = wire[RELAY_CONTROL_OFF_CHILDREN + 2U * retry];
		wire[RELAY_CONTROL_OFF_CHILDREN_LOW + 2U * idle] = wire[RELAY_CONTROL_OFF_CHILDREN_LOW + 2U * retry];
	}

	/* A retained copy must not repeatedly race R0. Keep all grant masks and
	 * maintenance reservations; only rotate physical repair opportunities. */
	if (!emergency && c->repair_count == 3 && !(c->flags & RELAY_CONTROL_MAINTENANCE)) {
		uint8_t owners[3];
		uint16_t children[3];
		for (unsigned i = 0; i < 3; i++) {
			owners[i] = wire[RELAY_CONTROL_OFF_OWNERS + i];
			children[i] = relay_get_be16(wire + RELAY_CONTROL_OFF_CHILDREN + 2U * i);
		}
		unsigned first = c->frame % 3U;
		for (unsigned i = 0; i < 3; i++) {
			unsigned from = (i + first) % 3U;
			wire[RELAY_CONTROL_OFF_OWNERS + i] = owners[from];
			relay_put_be16(wire + RELAY_CONTROL_OFF_CHILDREN + 2U * i, children[from]);
		}
	}
}

/* Five-age path. Planning stores oldest-first lanes; freeze only removes receipts. */
static void rc_finish_demand(struct relay_control *c, const struct rc_grant_plan *p, uint8_t *wire)
{
	uint32_t pending[5];
	for (unsigned i = 0; i < 5; i++) {
		pending[i] = (relay_control_missing(c, 4 - i) | ((uint32_t)relay_control_missing(c, 4 - i) << 16))
				   & p->demand_candidates[i];
	}
	unsigned slot = 0;
	if (p->urgent && c->repair_count >= 2) {
		rc_apply_maintenance(c, p);
		wire[46] = wire[47] = RELAY_OWNER_MAINTENANCE;
		slot = 2;
	}
	unsigned passes = rc_narrow_pool(c) ? 1U : 2U;
	for (unsigned pass = 0; pass < passes && slot < c->repair_count; pass++) {
		uint32_t lane_mask = passes == 1 ? UINT32_MAX : pass ? 0xffff0000U : 0xffffU;
		for (unsigned lane = 0; lane < 5 && slot < c->repair_count; lane++) {
			while ((pending[lane] & lane_mask) && slot < c->repair_count) {
				unsigned h = p->demand_helper[lane][__builtin_ctz(pending[lane] & lane_mask)];
				unsigned capacity = RELAY_MAX_CHILDREN;
				uint16_t children = 0;
				for (unsigned group = 0; group < passes && capacity; group++) {
					uint32_t mask = passes == 1 ? UINT32_MAX : group ? 0xffff0000U : 0xffffU;
					for (unsigned k = 0; k < 5 && capacity; k++) {
						children |= rc_take_records(&pending[k], p->demand_children[k][h] & mask, &capacity);
					}
				}
				wire[46 + slot] = h;
				relay_put_be16(wire + 51 + 2 * slot, children);
				slot++;
			}
		}
	}
	if (p->maintenance >= 0 && slot == 0 && c->repair_count >= 2) {
		rc_apply_maintenance(c, p);
		wire[46] = wire[47] = RELAY_OWNER_MAINTENANCE;
		slot = 2;
	}
	/* Apply spare-slot policy once, after frozen receipts are known. */
	c->survey = p->survey;
}

#if defined(__GNUC__) && !defined(__clang__)
/* The on-demand encoder has a separate post-arm cycle budget. */
__attribute__((optimize("O3")))
#endif
RELAY_RAMFUNC void relay_coord_finish_frozen(struct relay_control *c, const struct rc_grant_plan *p, uint8_t *wire)
{
	if (c->on_demand) {
		uint16_t missing = c->missing[0] | c->missing[1] | c->missing[2] | c->missing_extra[0] | c->missing_extra[1];
		/* Every preplanned owner/child pair retains its reservation when
		 * that child is missing at freeze. Clear the exact covered lanes
		 * once; a delivered child has no bit in fresh. */
		uint32_t fresh = (c->missing[0] | ((uint32_t)c->missing[0] << 16)) & p->fresh_candidates & ~p->planned_fresh;
		unsigned available = 0, repair_slots = 0;
		for (unsigned i = 0; i < c->repair_count; i++) {
			uint16_t children = c->grants[i].children & missing;
			relay_put_be16(wire + RELAY_CONTROL_OFF_CHILDREN + 2 * i, children);
			if (children) {
				repair_slots |= 1U << i;
			} else {
				available |= 1U << i;
			}
		}
		if (c->flags & RELAY_CONTROL_MAINTENANCE) {
			available &= ~3U;
		}
		while (fresh && available) {
			unsigned i = __builtin_ctz(available);
			available &= available - 1U;
			unsigned h = p->fresh_helper[__builtin_ctz(fresh)];
			uint32_t records = fresh & p->fresh_coverage[h], rest = records;
			rest &= rest - 1U;
			rest &= rest - 1U;
			rest &= rest - 1U;
			records ^= rest;
			fresh &= ~records;
			wire[RELAY_CONTROL_OFF_OWNERS + i] = h;
			relay_put_be16(wire + RELAY_CONTROL_OFF_CHILDREN + 2 * i, records | (records >> 16));
			repair_slots |= 1U << i;
		}
		/* Match static full-pool spare-slot priority: report, surveyed
		 * alternate(s), otherwise retry the first repair reservation. */
		if (available && p->reporter >= 0) {
			unsigned i = __builtin_ctz(available);
			available &= available - 1U;
			wire[RELAY_CONTROL_OFF_OWNERS + i] = p->reporter;
		}
		if (available && (relay_control_missing(c, p->rescue_age) & p->rescue_child)) {
			unsigned i = __builtin_ctz(available);
			available &= available - 1U;
			wire[RELAY_CONTROL_OFF_OWNERS + i] = p->rescue_helper;
			relay_put_be16(wire + RELAY_CONTROL_OFF_CHILDREN + 2 * i, p->rescue_child);
			if (available && p->rescue_second < RC_MAX) {
				i = __builtin_ctz(available);
				available &= available - 1U;
				wire[RELAY_CONTROL_OFF_OWNERS + i] = p->rescue_second;
				relay_put_be16(wire + RELAY_CONTROL_OFF_CHILDREN + 2 * i, p->rescue_child);
			}
		} else if (available && repair_slots) {
			unsigned i = __builtin_ctz(available), first = __builtin_ctz(repair_slots);
			available &= available - 1U;
			wire[RELAY_CONTROL_OFF_OWNERS + i] = wire[RELAY_CONTROL_OFF_OWNERS + first];
			relay_put_be16(
				wire + RELAY_CONTROL_OFF_CHILDREN + 2 * i,
				relay_get_be16(wire + RELAY_CONTROL_OFF_CHILDREN + 2 * first)
			);
		}
		while (available) {
			unsigned i = __builtin_ctz(available);
			available &= available - 1U;
			wire[RELAY_CONTROL_OFF_OWNERS + i] = RELAY_OWNER_IDLE;
		}
		uint16_t failed = (c->missing[0] & p->fresh_survey) | c->missing[1] | c->missing[2] | c->missing_extra[0]
						| c->missing_extra[1];
		failed &= c->members & ~c->survey;
		unsigned surveys = c->survey != 0;
		while (failed && surveys < 2) {
			unsigned child = __builtin_ctz((unsigned)failed);
			failed &= failed - 1U;
			c->survey |= RC_BIT(child);
			surveys++;
		}

		return;
	}

	relay_coord_finish_static_frozen(c, p, wire);
}

void relay_coord_read_grants(struct relay_control *c, const uint8_t *wire)
{
	for (unsigned i = 0; i < c->repair_count; i++) {
		c->grants[i].owner = wire[RELAY_CONTROL_OFF_OWNERS + i];
		c->grants[i].children = relay_get_be16(wire + RELAY_CONTROL_OFF_CHILDREN + 2U * i);
	}
}

void relay_coord_commit_grants(struct relay_coord *rc, const struct relay_control *c,
	const struct rc_grant_plan *p)
{
	if (p->survey) rc->survey_next = p->survey_next;
	if ((c->flags & RELAY_CONTROL_MAINTENANCE) && (unsigned)p->maintenance < RC_MAX) {
		rc->maintenance_ms[p->maintenance] = p->now_ms;
		rc->maintenance_next = (p->maintenance + 1U) % RC_MAX;
	}
	for (unsigned slot = 0; p->reporter >= 0 && (unsigned)p->reporter < RC_MAX && slot < c->repair_count; slot++) {
		if (c->grants[slot].owner == p->reporter && !c->grants[slot].children) {
			rc->report_ms[p->reporter] = p->now_ms;
			rc->report_next = (p->reporter + 1U) % RC_MAX;
			break;
		}
	}
	/* Grants authorize a child, not a frame. Every still-missing record in
	 * that child's cache had this opportunity, including younger records than
	 * the planner's oldest choice. Record only actual frozen reservations,
	 * independently per child, so persistent drops rotate across helpers. */
	for (unsigned age = 0; age < relay_control_cache_frames(c); age++) {
		uint32_t frame = c->frame - age;
		struct rc_watch *w = &rc->watch[frame % (rc->cache_frames ? rc->cache_frames : 3U)];
		if (w->frame != frame || w->session != c->session || w->epoch != c->epoch || w->members != c->members) {
			continue;
		}
		for (unsigned slot = 0; slot < c->repair_count; slot++) {
			const struct relay_grant *g = &c->grants[slot];
			if (g->owner >= RC_MAX) {
				continue;
			}
			uint16_t children = g->children & relay_control_missing(c, age);
			while (children) {
				unsigned child = __builtin_ctz((unsigned)children);
				children &= children - 1U;
				if (rc_narrow_pool(c)) {
					if (!slot && !(w->rescue_tried[child] & RC_BIT(g->owner))) {
						w->r0_only[child] |= RC_BIT(g->owner);
					}
					if (slot) {
						w->r0_only[child] &= ~RC_BIT(g->owner);
					}
				}
				w->rescue_tried[child] |= RC_BIT(g->owner);
			}
		}
	}
	struct rc_watch *next = &rc->watch[(c->frame + 1U) % (rc->cache_frames ? rc->cache_frames : 3U)];
	*next = (struct rc_watch){.frame = c->frame + 1U,
		.session = c->session, .epoch = c->epoch, .members = c->members, .survey = c->survey,
		.primary_valid = c->primary_valid, .backup_valid = c->backup_valid};
	memcpy(next->helpers, c->helpers, sizeof(next->helpers));
	for (unsigned child = 0; child < RC_MAX; child++)
		next->listeners[child] = (c->survey & RC_BIT(child)) ? c->members : p->next_listeners[child];
}

/* Convenience adapters for serialized pure-policy callers. The receiver's
 * concurrent threads capture their own snapshots in bounded locked rows. */
static void rc_copy_learn(struct rc_learn_snapshot *s, const struct relay_coord *rc)
{
	memcpy(s->peer, rc->peer, sizeof(s->peer));
	memcpy(s->choice, rc->choice, sizeof(s->choice));
	for (unsigned i = 0; i < RC_MAX; i++) {
		s->t[i].direct_permille = rc->t[i].direct_permille;
		s->t[i].rssi = rc->t[i].rssi;
	}
	s->learn_members = rc->learn_members;
}
static void rc_copy_plan(struct rc_plan_snapshot *s, const struct relay_coord *rc)
{
	for (unsigned i = 0; i < RC_MAX; i++) {
		relay_plan_copy_row(&s->learn, rc, i);
	}
	s->learn.learn_members = rc->learn_members;
	memcpy(s->watch, rc->watch, sizeof(s->watch));
	memcpy(s->receipt, rc->receipt, sizeof(s->receipt));
	memcpy(s->maintenance_ms, rc->maintenance_ms, sizeof(s->maintenance_ms));
	memcpy(s->report_ms, rc->report_ms, sizeof(s->report_ms));
	s->maintenance_next = rc->maintenance_next;
	s->report_next = rc->report_next;
	s->survey_next = rc->survey_next;
	s->cache_frames = rc->cache_frames;
}
void relay_coord_learn_tick(struct relay_coord *rc, uint32_t now)
{
	for (unsigned h = 0; h < RC_MAX; h++) {
		for (unsigned c = 0; c < RC_MAX; c++) {
			relay_coord_expire_peer(rc, h, c, now);
		}
	}
	struct rc_learn_snapshot s;
	rc_copy_learn(&s, rc);
	relay_learn_snapshot_tick(&s, now);
	memcpy(rc->choice, s.choice, sizeof(rc->choice));
}
void relay_coord_plan_watch(struct relay_coord *rc, struct relay_control *c)
{
	struct rc_plan_snapshot s;
	rc_copy_plan(&s, rc);
	relay_plan_snapshot_watch(&s, c);
	rc->learn_members = s.learn.learn_members;
}
void relay_coord_plan_grants(struct relay_coord *rc, struct relay_control *c,
	struct rc_grant_plan *p, uint32_t now)
{
	struct rc_plan_snapshot s;
	rc_copy_plan(&s, rc);
	relay_plan_snapshot_grants(&s, c, p, now, false);
}
