"""Peer-relay support for receiver fixtures that extract esb.c functions.

The receive paths, ACK handler and TDMA recalculation consult the relay
coordinator and test hooks. Fixtures paste relay_section(esb) after their
tracker_slots/check_packet_sequence definitions (or relay_declarations(esb)
when they extract no function that needs the helpers) and compile with
-I <src/connection>. The pure coordinator is pulled in as a translation-unit
include so fixtures need no extra link inputs. It runs unmodified; with no
capable trackers it never assigns a head or forwarding slot, so direct-only
fixtures see stock behaviour.
"""
import re
from pathlib import Path

from c_extract import extract_block
from relay_config import select_relay

SYNC_REPORT_INCLUDE = f'#include "{Path(__file__).resolve().with_name("relay_sync.h").as_posix()}"'


def _function(esb, name):
    return extract_block(esb, r"^static\s+(?:__attribute__\(\(noinline\)\)\s+)?[\w \t*]+\b"
                         + re.escape(name) + r"\s*\([^;{}]*\)\s*\{")


def relay_declarations(esb, member_diagnostics=True):
    """Coordinator, published layout, test-hook state and RX statistics."""
    esb = select_relay(esb)
    state = re.findall(r"^static (?:struct relay_coord relay_coord|enum relay_mode relay_user_mode|"
                       r"int64_t relay_(?:query|ota_hold)_until|(?:int64_t|uint(?:8|16|32)_t) relay_block_(?:id|percent|mask|deadline))\b[^\n]*;",
                       esb, re.MULTILINE)
    if len(state) != 8:
        raise ValueError(f"relay state declarations changed: {state}")
    ota_lease = re.search(r"^static bool relay_ota_protecting;", esb, re.M)
    if ota_lease:
        state.append(ota_lease.group())
    stats = re.search(r"^static struct \{\n\tuint32_t arrivals;.*?\} relay_rx_stats;", esb,
                      re.MULTILINE | re.DOTALL)
    if not stats:
        raise ValueError("relay_rx_stats not found")
    diag = re.search(r"^static struct \{\n\tuint8_t data\[RELAY_DIAG_LEN\];.*?\} relay_diag\[MAX_TRACKERS\];", esb,
                     re.MULTILINE | re.DOTALL)
    if not diag:
        raise ValueError("relay_diag not found")
    publication = re.search(r"^struct tdma_publication \{.*?^\} tdma_staged;", esb, re.MULTILINE | re.DOTALL)
    if not publication:
        raise ValueError("tdma_publication/tdma_staged not found")
    runtime_start = esb.index("static struct relay_runtime_settings relay_settings =")
    runtime_end = esb.index("struct tdma_publication {", runtime_start)
    runtime = esb[runtime_start:runtime_end]
    # Settings persistence is exercised separately; staged/ACK fixtures use
    # the actual runtime geometry and announcement helpers without NVS mocks.
    load_start = runtime.index("static void relay_settings_load(")
    runtime = runtime[:load_start]
    defaults = "\n".join(("#ifndef TEST_REMOTE_HID_STAGE", "#define rcv_cmd_hid_stage_started() ((void)0)", "#endif", "#define CONFIG_RELAY_MAX_TRACKERS 16", "#define CONFIG_RELAY_MAX_REPAIRS 1", "#define CONFIG_RELAY_REPAIR_FLOOR 0",
                          "#define CONFIG_RELAY_SLOT_TICKS 16", "#define CONFIG_RELAY_TPS_MIN 100",
                          "#define CONFIG_RELAY_TPS_MAX 120"))
    diagnostics = []
    if member_diagnostics:
        diagnostics.append(extract_block(esb, r"^struct relay_member_diagnostics\s*\{", semicolon=True))
        diagnostics.append(re.search(r"^static struct relay_member_diagnostics relay_member_diag;", esb, re.M).group())
    # The publication-to-tdma_staged slice already contains control diagnostics.
    return "\n".join(['#include "relay_coord.c"', '#include "relay_demand.h"', defaults, runtime, *state, *diagnostics, stats.group(0), diag.group(0),
                      publication.group(0), "static atomic_t radio_operation_busy;",
                      "static atomic_t channel_change_pending;",
                      "static int64_t channel_change_timeout;",
                      "#if defined(CONFIG_TDMA_DIAGNOSTICS)\nstatic uint32_t tdma_stats_generation[MAX_TRACKERS];\n#endif",
                      "#define relay_hid_packet hid_write_packet_n\n#define relay_defer_capture relay_coord_capture",
                      SYNC_REPORT_INCLUDE,
                      "static struct { uint32_t CYCCNT; } fixture_dwt;",
                      "#define DWT (&fixture_dwt)",
                      "static inline void relay_rx_measure(uint32_t start) { (void)start; }",
                      _function(esb, "esb_relay_profile_active_locked"),
                      _function(esb, "tdma_staged_due_locked"),
                      _function(esb, "relay_coord_init_once"),
                      "__attribute__((constructor)) static void relay_fixture_init(void)"
                      " { relay_coord_init_once(); relay_control_ready = true;"
                      " (void)relay_control_diag; (void)relay_member_diag; }", ""])

RELAY_ADMISSION = ("relay_layout_stageable", "relay_roster_eligible")


def relay_query_helpers(esb, membership=False):
    """Production query capture; isolated PING fixtures need its real state."""
    esb = select_relay(esb)
    state = []
    if not membership:
        names = ("tdma_shadow_last_seen_ms", "tdma_shadow_live_evidence_mask",
                 "tdma_shadow_desired_mask", "relay_query_protected_mask",
                 "relay_query_recovery_started_ms", "relay_query_recovering",
                 "relay_query_suspending")
        state.append(re.search(r"^#define TDMA_SHADOW_LEAVE_GRACE_MS\b[^\n]*", esb, re.M).group())
        for name in names:
            declaration = re.search(r"^static (?:atomic_t|uint32_t|bool) " + name
                                    + r"\b[^;]*;", esb, re.M).group()
            state.append(declaration.replace("ATOMIC_INIT(0)", "0"))
        state.extend(_function(esb, name) for name in RELAY_ADMISSION)
        if "static bool relay_ping_capable(" in esb:
            state.append(_function(esb, "relay_ping_capable"))
    if "static void relay_query_capture_locked(" in esb:
        state.append("static inline bool esb_relay_ota_held_locked(int64_t now);" if membership
                     else _function(esb, "esb_relay_ota_held_locked"))
        capture = [_function(esb, "relay_query_capture_locked")]
    else:
        capture = []
    return "\n".join((*state, _function(esb, "relay_query_can_resume"),
                      _function(esb, "relay_query_update_locked"), *capture,
                      _function(esb, "relay_query_begin"), ""))



STAGING_RECALC = ("tdma_staged_pong_mask", "tdma_defer_wom_locked", "tdma_staging_supported_locked",
                  "tdma_apply_locked", "tdma_apply_finish") + RELAY_ADMISSION


def staging_helpers(esb, recalc=False):
    """Staged layout publication (needs tracker_slots, tdma_pack_config and
    tdma_membership_wake; with recalc, everything tdma_recalculate uses)."""
    wire_members = _function(esb, "tdma_wire_members") if "tdma_wire_members(" in esb else ""
    if recalc:
        return "\n\n".join(_function(esb, name) for name in ("esb_relay_ota_held_locked", "tdma_advertised_config") + STAGING_RECALC) + "\n"
    # ACK-only fixtures count membership wakes without running the ESB thread.
    return "\n".join((wire_members, _function(esb, "tdma_pack_config"), _function(esb, "tdma_staged_pong_mask"),
                      "static unsigned tdma_membership_wake_gives;",
                      "#define k_sem_give(sem) ((void)(sem), tdma_membership_wake_gives++)",
                      "#define tdma_membership_wake tdma_membership_wake_gives",
                      _function(esb, "tdma_advertised_config"),
                      "#undef k_sem_give", "#undef tdma_membership_wake", ""))


def relay_helpers(esb, stats=True):
    """The production relay RX helpers (need tracker_slots and check_packet_sequence).
    stats=False when the fixture already extracted packet_stats_count."""
    # Fixtures extract only the receive paths they test; unused helpers are fine.
    interval = re.search(r"^#define TPS_CALCULATION_INTERVAL_MS .*$", esb, re.MULTILINE).group(0)
    return "#pragma GCC diagnostic push\n#pragma GCC diagnostic ignored \"-Wunused-function\"\n" + \
        f"#ifndef TPS_CALCULATION_INTERVAL_MS\n{interval}\n#endif\n" * stats + "\n\n".join(_function(esb, name) for name in
                       ("packet_stats_refresh", "packet_stats_count") * stats + ("relay_multi_blocked", "relay_block_would_drop", "relay_block_drop", "relay_host_stats_publish", "relay_sequence_check", "relay_take_caps",
                        "esb_receive_relay_diag")) + "\n#pragma GCC diagnostic pop\n"


def relay_section(esb, stats=True, member_diagnostics=True):
    return relay_declarations(esb, member_diagnostics) + relay_helpers(esb, stats)
