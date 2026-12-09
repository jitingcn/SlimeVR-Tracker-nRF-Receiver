/* One PING/PONG in R0-R1 for the member waiting longest past min_age, if
 * no repair holds them. Rotation breaks ties. */
static void reference_maintenance(struct relay_coord *rc, struct relay_control *c, uint32_t now_ms,
	uint32_t min_age)
{
	if (RELAY_REPAIR_SLOTS < 2U || c->grants[0].owner != RELAY_OWNER_IDLE
		|| c->grants[1].owner != RELAY_OWNER_IDLE) {
		return;
	}
	int owner = -1;
	uint32_t oldest = 0;
	for (unsigned n = 0; n < RC_MAX; n++) {
		uint8_t id = (rc->maintenance_next + n) % RC_MAX;
		uint32_t age = now_ms - rc->maintenance_ms[id];
		if ((c->members & RC_BIT(id)) && age >= min_age && (owner < 0 || age > oldest)) {
			owner = id;
			oldest = age;
		}
	}
	if (owner < 0) {
		return;
	}
	c->maintenance_owner = owner;
	c->flags |= RELAY_CONTROL_MAINTENANCE;
	c->grants[0] = c->grants[1] = (struct relay_grant){.owner = RELAY_OWNER_MAINTENANCE};
	rc->maintenance_ms[owner] = now_ms;
	rc->maintenance_next = (owner + 1U) % RC_MAX;
}

void reference_build_grants(struct relay_coord *rc, struct relay_control *c, uint32_t now_ms, const struct rc_grant_plan *plan)
{
	for (unsigned i = 0; i < RELAY_REPAIR_MAX; i++) {
		c->grants[i] = (struct relay_grant){.owner = RELAY_OWNER_IDLE};
	}
	c->maintenance_owner = RELAY_OWNER_IDLE;
	c->flags &= ~RELAY_CONTROL_MAINTENANCE;
#if RELAY_REPAIR_SLOTS <= 3
	for (unsigned age = 0; age < 3; age++) {
		const struct rc_receipt *r = &rc->receipt[(c->frame - age) % 3];
		if (rc->watch[(c->frame - age) % 3].frame == c->frame - age && r->frame == c->frame - age) {
			c->missing[age] &= ~r->received;
		}
	}
	if (!c->repair_count) {
		return;
	}
	bool emergency = (c->missing[2] & plan->emergency_child) != 0;
	uint8_t full_count = c->repair_count;
	if (emergency) {
		c->repair_count--;
	}
#endif

	/* Commands and layouts must reach a member even when repairs fill every frame. */
	reference_maintenance(rc, c, now_ms, RC_MAINTENANCE_URGENT_MS);
	uint8_t count[RELAY_REPAIR_MAX] = {0};
	/* Oldest deadline first; group children sharing a helper into its grant. */
#if RELAY_REPAIR_SLOTS <= 3
	for (int age = RELAY_CACHE_FRAMES - 1; age >= 0; age--) {
		for (unsigned copy = 0; copy < 2; copy++) {
#else
	for (unsigned copy = 0; copy < 2; copy++) {
		for (int age = RELAY_CACHE_FRAMES - 1; age >= 0; age--) {
#endif
			uint32_t frame = c->frame - age;
			struct rc_watch *w = &rc->watch[frame % RELAY_CACHE_FRAMES];
			if (w->frame != frame) {
				continue;
			}
			struct rc_receipt *r = &rc->receipt[frame % RELAY_CACHE_FRAMES];
			if (r->frame == frame) {
				c->missing[age] &= ~r->received;
			}
			uint16_t missing = c->missing[age] & (copy ? w->backup_valid : w->primary_valid);
			for (uint8_t child = 0; child < RC_MAX; child++) {
				if (!(missing & (1U << child))) {
					continue;
				}
				unsigned choice = copy;
				if (age > 0 && !(c->frame & 1U) && (w->primary_valid & RC_BIT(child))
					&& (w->backup_valid & RC_BIT(child))) {
					choice ^= 1U;
				}
				uint8_t helper = (w->helpers[child] >> (choice * 4U)) & 15U;
				if (age > 0 && copy == 0 && plan->rescue_age == age && plan->rescue_child == (1U << child)
					&& (w->rescue_tried[child] & (1U << helper))
					&& !(w->rescue_tried[child] & (1U << plan->rescue_helper))) {
					helper = plan->rescue_helper;
				}
				unsigned slot, idle = c->repair_count;
				for (slot = 0; slot < c->repair_count; slot++) {
					if (c->grants[slot].owner == helper && count[slot] < RELAY_MAX_CHILDREN) {
						break;
					}
					if (idle == c->repair_count && c->grants[slot].owner == RELAY_OWNER_IDLE) {
						idle = slot;
					}
				}
				if (slot == c->repair_count) {
					if (idle == c->repair_count) {
						continue;
					}
					slot = idle;
					c->grants[slot].owner = helper;
				}
				c->grants[slot].children |= 1U << child;
				count[slot]++;
			}
		}
	}
	reference_maintenance(rc, c, now_ms, RC_MAINTENANCE_MS);
	c->survey = 0;
	uint16_t hearable = 0;
	unsigned member_count = (unsigned)__builtin_popcount((unsigned)c->members);
	for (unsigned id = 0; id < RC_MAX; id++) {
		int slot = relay_member_slot(c->members, (uint8_t)id);
		if (slot >= 0 && (slot >= 2 || (unsigned)slot + 2U < member_count)) {
			hearable |= RC_BIT(id);
		}
	}
	unsigned hcount = (unsigned)__builtin_popcount((unsigned)hearable);
	unsigned survey_period = hcount ? RC_SURVEY_TARGET_REVISIT_FRAMES / hcount : RC_SURVEY_MAX_PERIOD_FRAMES;
	if (survey_period > RC_SURVEY_MAX_PERIOD_FRAMES) survey_period = RC_SURVEY_MAX_PERIOD_FRAMES;
	if (survey_period < RC_SURVEY_MIN_PERIOD_FRAMES) survey_period = RC_SURVEY_MIN_PERIOD_FRAMES;
	if (hearable && c->frame % survey_period == 0) {
		for (unsigned n = 0; n < RC_MAX; n++) {
			uint8_t child = (rc->survey_next + n) % RC_MAX;
			if (hearable & RC_BIT(child)) {
				c->survey |= RC_BIT(child);
				rc->survey_next = (child + 1U) % RC_MAX;
				break;
			}
		}
	} else {
		int best = -1;
		for (unsigned offset = 0; offset < RC_MAX; offset++) {
			unsigned child = (rc->survey_next + offset) % RC_MAX;
			if (!(hearable & RC_BIT(child)) || (!rc->t[child].direct_permille && !(c->expected & RC_BIT(child)))
				|| rc->t[child].direct_permille >= RC_REACTIVE_SURVEY_PERMILLE) {
				continue;
			}
			if (best < 0 || rc->t[child].direct_permille < rc->t[best].direct_permille)
				best = child;
		}
		if (best >= 0) {
			c->survey = RC_BIT(best);
			if (!rc->t[best].direct_permille) {
				rc->survey_next = (best + 1U) % RC_MAX;
			}
		}
	}
	uint16_t failed = c->missing[0] & plan->fresh_survey;
	for (unsigned age = 1; age < RELAY_CACHE_FRAMES; age++) {
		failed |= c->missing[age];
	}
	for (uint8_t child = 0; child < RC_MAX && relay_mask_count(c->survey) < 2; child++) {
		if (failed & c->members & RC_BIT(child)) c->survey |= RC_BIT(child);
	}
	/* Reports use only capacity left after repairs and maintenance. */
	int reporter = -1;
	uint32_t oldest = 0;
	for (unsigned n = 0; n < RC_MAX; n++) {
		uint8_t h = (rc->report_next + n) % RC_MAX;
		uint32_t age = now_ms - rc->report_ms[h];
		if ((c->members & RC_BIT(h)) && age >= 1000U && (reporter < 0 || age > oldest)) {
			reporter = h;
			oldest = age;
		}
	}
	for (unsigned slot = 0; reporter >= 0 && slot < c->repair_count; slot++) {
		if (c->grants[slot].owner == RELAY_OWNER_IDLE) {
			c->grants[slot].owner = reporter;
			rc->report_ms[reporter] = now_ms;
			rc->report_next = (reporter + 1U) % RC_MAX;
			break;
		}
	}
	/* A planned survey copy has priority over the spare retry only. */
	bool rescued = false;
	if (c->missing[plan->rescue_age] & plan->rescue_child) {
		for (unsigned slot = 0; slot < c->repair_count; slot++) {
			if (c->grants[slot].owner == RELAY_OWNER_IDLE) {
				c->grants[slot] = (struct relay_grant){plan->rescue_helper, plan->rescue_child};
				rescued = true;
				if (plan->rescue_second < RC_MAX) {
					for (unsigned extra = slot + 1; extra < c->repair_count; extra++) {
						if (c->grants[extra].owner != RELAY_OWNER_IDLE) continue;
						c->grants[extra] = (struct relay_grant){plan->rescue_second, plan->rescue_child};
						break;
					}
				}
				break;
			}
		}
	}
	/* A spare slot retries the earliest repair after all original work. */
	int retry = -1;
	for (unsigned slot = 0; !rescued && slot < c->repair_count; slot++) {
		if (retry < 0 && c->grants[slot].children) retry = slot;
		if (retry >= 0 && c->grants[slot].owner == RELAY_OWNER_IDLE) {
			c->grants[slot] = c->grants[retry];
			break;
		}
	}
#if RELAY_REPAIR_SLOTS <= 3
	if (!emergency && c->repair_count == 3 && !(c->flags & RELAY_CONTROL_MAINTENANCE)) {
		struct relay_grant original[3];
		memcpy(original, c->grants, sizeof(original));
		for (unsigned slot = 0; slot < 3; slot++) {
			c->grants[slot] = original[(slot + c->frame) % 3];
		}
	}
#endif
#if RELAY_REPAIR_SLOTS <= 3
	c->repair_count = full_count;
	if (emergency && !(full_count <= 2 && (c->flags & RELAY_CONTROL_MAINTENANCE))) {
		c->grants[full_count - 1] = (struct relay_grant){
			plan->emergency_helper,
			plan->emergency_coverage & (c->missing[0] | c->missing[1] | c->missing[2])
		};
	}
#endif
	for (unsigned age = 0; age < 3; age++) {
		unsigned frame = c->frame - age;
		struct rc_watch *w = &rc->watch[frame % 3];
		if (w->frame != frame || w->session != c->session || w->epoch != c->epoch || w->members != c->members) {
			continue;
		}
		for (unsigned child = 0; child < RC_MAX; child++) {
			if (!(c->missing[age] & RC_BIT(child))) {
				continue;
			}
			for (unsigned slot = 0; slot < c->repair_count; slot++) {
				unsigned helper = c->grants[slot].owner;
				if (helper < RC_MAX && (c->grants[slot].children & RC_BIT(child))) {
#if RELAY_REPAIR_SLOTS <= 3
					if (!slot && !(w->rescue_tried[child] & RC_BIT(helper))) {
						w->r0_only[child] |= RC_BIT(helper);
					}
					if (slot) {
						w->r0_only[child] &= ~RC_BIT(helper);
					}
#endif
					w->rescue_tried[child] |= RC_BIT(helper);
				}
			}
		}
	}
	struct rc_watch *next = &rc->watch[(c->frame + 1U) % RELAY_CACHE_FRAMES];
	*next = (struct rc_watch){
	    .frame = c->frame + 1U, .session = c->session, .epoch = c->epoch,
	    .members = c->members, .survey = c->survey, .primary_valid = c->primary_valid, .backup_valid = c->backup_valid};
	memcpy(next->helpers, c->helpers, sizeof(next->helpers));
	for (unsigned child = 0; child < RC_MAX; child++) {
		next->listeners[child] = plan->next_listeners[child];
		if (c->survey & RC_BIT(child)) next->listeners[child] = c->members;
	}
}
