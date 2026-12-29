"""Peer-relay support for receiver fixtures using relay-selected ESB sources.

The receive paths, ACK handler and TDMA recalculation consult the relay
coordinator and test hooks. Fixtures paste relay_section(esb) after their
tracker_slots/check_packet_sequence definitions (or relay_declarations(esb)
when they extract no function that needs the helpers) and compile with
-I <src/connection>. The pure coordinator is pulled in as a translation-unit
include so fixtures need no extra link inputs. It runs unmodified; with no
capable trackers it never assigns a head or forwarding slot, so direct-only
fixtures see stock behaviour.
"""
from pathlib import Path

from c_extract import extract_declaration, extract_define, extract_function, extract_struct

SYNC_REPORT_INCLUDE = f'#include "{Path(__file__).resolve().with_name("relay_sync.h").as_posix()}"'


def relay_runtime(esb):
    """Runtime layout and announcements without settings persistence."""
    names = ("relay_settings", "relay_applied_settings", "relay_settings_generation",
             "relay_receiver_geometry", "relay_geometry_active", "relay_timeline_active",
             "relay_demand_state")
    return "\n".join((*(extract_declaration(esb, name) for name in names),
                      extract_function(esb, "relay_frame_repairs"),
                      extract_function(esb, "relay_frame_announce"), ""))


def diagnostic_declarations(esb):
    """Arrival histograms and timestamp state for the selected radio profile."""
    constants = ("RX_PHASE_MIN_TICKS", "RX_PHASE_BUCKETS", "RX_RSSI_MAX_DBM", "RX_RSSI_BUCKETS")
    return "\n".join((
        "#if defined(CONFIG_TDMA_DIAGNOSTICS)",
        *(extract_define(esb, name) for name in constants),
        extract_struct(esb, "tdma_stats"),
        extract_struct(esb, "tracker_diag"),
        extract_declaration(esb, "tracker_diags"),
        extract_declaration(esb, "tdma_timestamp_lock", optional=True),
        "#endif", "",
    ))


def relay_declarations(esb):
    """Coordinator, published layout, test-hook state and RX statistics."""
    defaults = "\n".join((
        "#ifndef TEST_REMOTE_HID_STAGE", "#define rcv_cmd_hid_stage_started() ((void)0)", "#endif",
        "#define CONFIG_RELAY_MAX_TRACKERS 16", "#define CONFIG_RELAY_MAX_REPAIRS 1",
        "#define CONFIG_RELAY_REPAIR_FLOOR 0", "#define CONFIG_RELAY_SLOT_TICKS 16",
        "#define CONFIG_RELAY_TPS_MIN 100", "#define CONFIG_RELAY_TPS_MAX 120",
    ))
    state = ("relay_coord", "relay_query_until", "relay_ota_hold_until", "relay_user_mode",
             "relay_block_id", "relay_block_percent", "relay_block_mask", "relay_block_deadline")
    publication = ("relay_profile", "relay_control_ready", "relay_origin", "relay_frame_anchor",
                   "relay_epoch", "relay_pairing_revision", "relay_session", "relay_grants",
                   "relay_control_diag", "relay_layout_generation", "relay_direct_start",
                   "relay_direct_pose", "tdma_staged")
    return "\n".join(['#include "relay_coord.c"', '#include "relay_demand.h"', defaults,
                      relay_runtime(esb),
                      *(extract_declaration(esb, name) for name in state),
                      extract_declaration(esb, "relay_ota_protecting", optional=True),
                      extract_struct(esb, "relay_member_diagnostics"),
                      extract_declaration(esb, "relay_member_diag"),
                      extract_declaration(esb, "relay_rx_stats"),
                      extract_declaration(esb, "relay_diag"),
                      extract_struct(esb, "tdma_publication"),
                      extract_struct(esb, "relay_control_diagnostics"),
                      *(extract_declaration(esb, name) for name in publication),
                      extract_declaration(esb, "radio_operation_busy"),
                      extract_declaration(esb, "channel_change_pending"),
                      extract_declaration(esb, "channel_change_timeout"),
                      "#if defined(CONFIG_TDMA_DIAGNOSTICS)",
                      extract_declaration(esb, "tdma_stats_generation"),
                      "#endif",
                      "#define relay_hid_packet hid_write_packet_n\n#define relay_defer_capture relay_coord_capture",
                      SYNC_REPORT_INCLUDE,
                      "static struct { uint32_t CYCCNT; } fixture_dwt;",
                      "#define DWT (&fixture_dwt)",
                      "static inline void relay_rx_measure(uint32_t start) { (void)start; }",
                      extract_function(esb, "esb_relay_profile_active_locked"),
                      extract_function(esb, "tdma_staged_due_locked"),
                      extract_function(esb, "relay_coord_init_once"),
                      "__attribute__((constructor)) static void relay_fixture_init(void)"
                      " { relay_coord_init_once(); relay_control_ready = true;"
                      " (void)relay_control_diag; (void)relay_member_diag; }", ""])

RELAY_ADMISSION = ("relay_layout_stageable", "relay_roster_eligible")


def relay_query_helpers(esb, membership=False):
    """Production query capture; isolated PING fixtures need its real state."""
    state = []
    if not membership:
        names = ("tdma_shadow_last_seen_ms", "tdma_shadow_live_evidence_mask",
                 "tdma_shadow_desired_mask", "relay_query_protected_mask",
                 "relay_query_recovery_started_ms", "relay_query_recovering",
                 "relay_query_suspending")
        state.append(extract_define(esb, "TDMA_SHADOW_LEAVE_GRACE_MS"))
        for name in names:
            declaration = extract_declaration(esb, name)
            state.append(declaration.replace("ATOMIC_INIT(0)", "0"))
        state.extend(extract_function(esb, name) for name in RELAY_ADMISSION)
        state.append(extract_function(esb, "relay_ping_capable", optional=True))
    capture = extract_function(esb, "relay_query_capture_locked", optional=True)
    if capture:
        state.append("static inline bool esb_relay_ota_held_locked(int64_t now);" if membership
                     else extract_function(esb, "esb_relay_ota_held_locked"))
    return "\n".join((*state, extract_function(esb, "relay_query_can_resume"),
                      extract_function(esb, "relay_query_update_locked"), capture,
                      extract_function(esb, "relay_query_begin"), ""))



STAGING_RECALC = ("tdma_staged_pong_mask", "tdma_defer_wom_locked", "tdma_staging_supported_locked",
                  "tdma_apply_locked", "tdma_apply_finish") + RELAY_ADMISSION


def staging_helpers(esb, recalc=False):
    """Staged layout publication (needs tracker_slots, tdma_pack_config and
    tdma_membership_wake; with recalc, everything tdma_recalculate uses)."""
    if recalc:
        names = ("esb_relay_ota_held_locked", "tdma_advertised_config") + STAGING_RECALC
        return "\n\n".join(extract_function(esb, name) for name in names) + "\n"
    # ACK-only fixtures count membership wakes without running the ESB thread.
    return "\n".join((extract_function(esb, "tdma_wire_members", optional=True),
                      extract_function(esb, "tdma_pack_config"),
                      extract_function(esb, "tdma_staged_pong_mask"),
                      "static unsigned tdma_membership_wake_gives;",
                      "#define k_sem_give(sem) ((void)(sem), tdma_membership_wake_gives++)",
                      "#define tdma_membership_wake tdma_membership_wake_gives",
                      extract_function(esb, "tdma_advertised_config"),
                      "#undef k_sem_give", "#undef tdma_membership_wake", ""))


def relay_helpers(esb, stats=True):
    """The production relay RX helpers (need tracker_slots and check_packet_sequence).
    stats=False when the fixture already extracted packet_stats_count."""
    # Fixtures extract only the receive paths they test; unused helpers are fine.
    helpers = ["#pragma GCC diagnostic push", '#pragma GCC diagnostic ignored "-Wunused-function"']
    if stats:
        helpers.extend(("#ifndef TPS_CALCULATION_INTERVAL_MS",
                        extract_define(esb, "TPS_CALCULATION_INTERVAL_MS"), "#endif",
                        extract_function(esb, "packet_stats_refresh"),
                        extract_function(esb, "packet_stats_count")))
    helpers.extend(extract_function(esb, name) for name in (
        "relay_multi_blocked", "relay_block_would_drop", "relay_block_drop",
        "relay_host_stats_publish", "relay_sequence_check", "relay_take_caps",
        "esb_receive_relay_diag"))
    return "\n".join((*helpers, "#pragma GCC diagnostic pop", ""))


def relay_section(esb, stats=True):
    return relay_declarations(esb) + relay_helpers(esb, stats)
