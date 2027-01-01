/*
 *   This program is free software; you can redistribute it and/or modify
 *   it under the terms of the GNU General Public License as published by
 *   the Free Software Foundation; either version 2 of the License.
 *
 *   This program is distributed in the hope that it will be useful,
 *   but WITHOUT ANY WARRANTY; without even the implied warranty of
 *   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *   GNU General Public License for more details.
 *
 *   You should have received a copy of the GNU General Public License
 *   along with this program; if not, write to the Free Software
 *   Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA 02111-1307, USA.
 *
 *   Copyright (C) 2020 embedd.ch 
 *   Copyright (C) 2020 Felix Fietkau <nbd@nbd.name> 
 *   Copyright (C) 2020 John Crispin <john@phrozen.org> 
 */

#include <stdlib.h>

#include "usteer.h"
#include "node.h"
#include "event.h"

static bool
below_assoc_threshold(struct usteer_node *node_cur, struct usteer_node *node_new)
{
	int n_assoc_cur = node_cur->n_assoc;
	int n_assoc_new = node_new->n_assoc;
	bool ref_5g = node_cur->freq > 4000;
	bool node_5g = node_new->freq > 4000;

	if (!config.load_balancing_threshold)
		return false;

	if (ref_5g && !node_5g)
		n_assoc_new += config.band_steering_threshold;
	else if (!ref_5g && node_5g)
		n_assoc_cur += config.band_steering_threshold;

	n_assoc_new += config.load_balancing_threshold;

	return n_assoc_new <= n_assoc_cur;
}

static bool
better_signal_strength(int signal_cur, int signal_new)
{
	const bool is_better = signal_new - signal_cur
				> (int) config.signal_diff_threshold;

	if (!config.signal_diff_threshold)
		return false;

	return is_better;
}

static bool
below_load_threshold(struct usteer_node *node)
{
	return node->n_assoc >= config.load_kick_min_clients &&
	       node->load > config.load_kick_threshold;
}

static bool
has_better_load(struct usteer_node *node_cur, struct usteer_node *node_new)
{
	return !below_load_threshold(node_cur) && below_load_threshold(node_new);
}

bool
usteer_policy_node_below_max_assoc(struct usteer_node *node)
{
	return !node->max_assoc || node->n_assoc < node->max_assoc;
}

static bool
over_min_signal(struct usteer_node *node, int signal)
{
	if (config.min_snr && signal < usteer_snr_to_signal(node, config.min_snr))
		return false;

	if (config.roam_trigger_snr && signal < usteer_snr_to_signal(node, config.roam_trigger_snr))
		return false;
	
	return true;
}

static uint32_t
is_better_candidate(struct sta_info *si_cur, struct sta_info *si_new)
{
	struct usteer_node *current_node = si_cur->node;
	struct usteer_node *new_node = si_new->node;
	int current_signal = si_cur->signal;
	int new_signal = si_new->signal;
	uint32_t reasons = 0;

	if (!usteer_policy_node_below_max_assoc(new_node))
		return 0;

	if (!over_min_signal(new_node, new_signal))
		return 0;

	if (below_assoc_threshold(current_node, new_node) &&
	    !below_assoc_threshold(new_node, current_node))
		reasons |= (1 << UEV_SELECT_REASON_NUM_ASSOC);

	if (better_signal_strength(current_signal, new_signal))
		reasons |= (1 << UEV_SELECT_REASON_SIGNAL);

	if (has_better_load(current_node, new_node) &&
		!has_better_load(new_node, current_node))
		reasons |= (1 << UEV_SELECT_REASON_LOAD);

	return reasons;
}

static struct sta_info *
find_better_candidate(struct sta_info *si_ref, struct uevent *ev, uint32_t required_criteria, uint64_t max_age)
{
	struct sta_info *si, *candidate = NULL;
	struct sta *sta = si_ref->sta;
	uint32_t reasons;

	list_for_each_entry(si, &sta->nodes, list) {
		if (si == si_ref)
			continue;

		if (current_time - si->seen > config.seen_policy_timeout)
			continue;

		if (strcmp(si->node->ssid, si_ref->node->ssid) != 0)
			continue;

		if (max_age && max_age < current_time - si->seen)
			continue;

		reasons = is_better_candidate(si_ref, si);
		if (!reasons)
			continue;

		if (!(reasons & required_criteria))
			continue;

		if (ev) {
			ev->si_other = si;
			ev->select_reasons = reasons;
		}

		if (!candidate || si->signal > candidate->signal)
			candidate = si;
	}

	return candidate;
}

int
usteer_snr_to_signal(struct usteer_node *node, int snr)
{
	int noise = -95;

	if (snr < 0)
		return snr;

	if (node->noise)
		noise = node->noise;

	return noise + snr;
}

bool
usteer_check_request(struct sta_info *si, enum usteer_event_type type)
{
	struct uevent ev = {
		.si_cur = si,
	};
	int min_signal;
	bool ret = true;

	if (type == EVENT_TYPE_PROBE && !config.probe_steering)
		goto out;

	if (type == EVENT_TYPE_AUTH)
		goto out;

	if (type == EVENT_TYPE_ASSOC) {
		/* Check if assoc request has lower signal than min_signal.
		 * If this is the case, block assoc even when assoc steering is enabled.
		 *
		 * Otherwise, the client potentially ends up in a assoc - kick loop.
		 */
		if (config.min_snr && si->signal < usteer_snr_to_signal(si->node, config.min_snr)) {
			ev.reason = UEV_REASON_LOW_SIGNAL;
			ev.threshold.cur = si->signal;
			ev.threshold.ref = usteer_snr_to_signal(si->node, config.min_snr);
			ret = false;
			goto out;
		} else if (!config.assoc_steering) {
			goto out;
		}
	}

	min_signal = usteer_snr_to_signal(si->node, config.min_connect_snr);
	if (si->signal < min_signal) {
		ev.reason = UEV_REASON_LOW_SIGNAL;
		ev.threshold.cur = si->signal;
		ev.threshold.ref = min_signal;
		ret = false;
		goto out;
	}

	if (current_time - si->created < config.initial_connect_delay) {
		ev.reason = UEV_REASON_CONNECT_DELAY;
		ev.threshold.cur = current_time - si->created;
		ev.threshold.ref = config.initial_connect_delay;
		ret = false;
		goto out;
	}

	if (!find_better_candidate(si, &ev, UEV_SELECT_REASON_ALL, 0))
		goto out;

	ev.reason = UEV_REASON_BETTER_CANDIDATE;
	ev.node_cur = si->node;
	ret = false;

out:
	switch (type) {
	case EVENT_TYPE_PROBE:
		ev.type = ret ? UEV_PROBE_REQ_ACCEPT : UEV_PROBE_REQ_DENY;
		break;
	case EVENT_TYPE_ASSOC:
		ev.type = ret ? UEV_ASSOC_REQ_ACCEPT : UEV_ASSOC_REQ_DENY;
		break;
	case EVENT_TYPE_AUTH:
		ev.type = ret ? UEV_AUTH_REQ_ACCEPT : UEV_AUTH_REQ_DENY;
		break;
	default:
		break;
	}

	if (!ret && si->stats[type].blocked_cur >= config.max_retry_band) {
		ev.reason = UEV_REASON_RETRY_EXCEEDED;
		ev.threshold.cur = si->stats[type].blocked_cur;
		ev.threshold.ref = config.max_retry_band;
	}
	usteer_event(&ev);

	return ret;
}

static bool
is_more_kickable(struct sta_info *si_cur, struct sta_info *si_new)
{
	if (!si_cur)
		return true;

	if (si_new->kick_count > si_cur->kick_count)
		return false;

	return si_cur->signal > si_new->signal;
}

static const char *
usteer_roam_state_name(enum roam_trigger_state state)
{
	switch (state) {
	case ROAM_TRIGGER_IDLE:
		return "idle";
	case ROAM_TRIGGER_SCAN:
		return "scan";
	case ROAM_TRIGGER_SCAN_DONE:
		return "scan done";
	}

	return "?";
}

static void
usteer_roam_set_state(struct sta_info *si, enum roam_trigger_state state,
		      struct uevent *ev)
{
	/* NOP in case we remain idle */
	if (si->roam_state == state && si->roam_state == ROAM_TRIGGER_IDLE) {
		si->roam_tries = 0;
		return;
	}

	if (si->roam_state != state)
		STA_LOG(si, "roam state %s -> %s, signal %d dBm",
			usteer_roam_state_name(si->roam_state),
			usteer_roam_state_name(state), si->signal);

	si->roam_event = current_time;

	if (si->roam_state == state) {
		si->roam_tries++;
	} else {
		si->roam_tries = 0;
	}

	si->roam_state = state;
	usteer_event(ev);
}

static void
usteer_roam_sm_start_scan(struct sta_info *si, struct uevent *ev)
{
	/* Start scanning in case we are not timeout-constrained or timeout has expired */
	if (!config.roam_scan_timeout ||
	    current_time > si->roam_scan_timeout_start + config.roam_scan_timeout) {
		usteer_roam_set_state(si, ROAM_TRIGGER_SCAN, ev);
		return;
	}

	/* We are currently in scan timeout / cooldown.
	 * Check if we are in ROAM_TRIGGER_IDLE state. Enter this state if not.
	 */
	if (si->roam_state == ROAM_TRIGGER_IDLE)
		return;

	/* Enter idle state */
	usteer_roam_set_state(si, ROAM_TRIGGER_IDLE, ev);
}

/* Whether a Beacon report of the station is newer than since. RCPI 255
 * means the station did not measure the node (802.11-2024 9.4.2.37). */
static bool
usteer_roam_measurement_valid(struct usteer_measurement_report *mr,
			      uint64_t since)
{
	return mr->beacon && mr->timestamp >= since && mr->rcpi != 255;
}

static struct usteer_measurement_report *
usteer_roam_measurement(struct sta_info *si, struct usteer_node *node,
			uint64_t since)
{
	struct usteer_measurement_report *mr;

	list_for_each_entry(mr, &si->sta->measurements, sta_list) {
		if (mr->node != node)
			continue;

		if (!usteer_roam_measurement_valid(mr, since))
			return NULL;

		return mr;
	}

	return NULL;
}

/* RCPI is 2 * (dBm + 110) (802.11-2024 9.4.2.37), but stations send
 * 255 + dBm in Beacon reports as well, with an RSNI of 0, as Apple ones do,
 * but also with one of 255: the RSNI does not tell them apart. The two
 * readings of an RCPI lie at least 18 dB apart. Read a station's Beacon
 * report the way that puts its measurement of its own node nearer the signal
 * that node hears from it. */
static bool
usteer_roam_rcpi_offset(struct sta_info *si, struct usteer_measurement_report *cur)
{
	int std = cur->rcpi / 2 - 110;
	int offset = cur->rcpi - 255;

	return abs(offset - si->signal) < abs(std - si->signal);
}

static int
usteer_roam_rcpi_signal(struct usteer_measurement_report *mr, bool offset)
{
	if (offset)
		return mr->rcpi - 255;

	return mr->rcpi / 2 - 110;
}

/* A node is heard from the station only where the station transmits: on a
 * channel it scans passively, such as a DFS channel, the node never hears it.
 * What the station measures of the Beacons covers every channel it was asked
 * for, its current one included, so compare those measurements with each
 * other and not with the signal a node hears from the station. *reported
 * tells whether the station measured another node of the SSID since then. */
static struct usteer_node *
find_better_measured_node(struct sta_info *si_ref, struct uevent *ev,
			  struct usteer_measurement_report *cur, uint64_t since,
			  bool *reported)
{
	bool offset = usteer_roam_rcpi_offset(si_ref, cur);
	int cur_signal = usteer_roam_rcpi_signal(cur, offset);
	struct usteer_measurement_report *mr;
	struct usteer_node *node, *candidate = NULL;
	int signal, best = 0;

	*reported = false;

	list_for_each_entry(mr, &si_ref->sta->measurements, sta_list) {
		node = mr->node;
		if (node == si_ref->node)
			continue;

		if (!usteer_roam_measurement_valid(mr, since))
			continue;

		if (strcmp(node->ssid, si_ref->node->ssid) != 0)
			continue;

		*reported = true;

		if (!usteer_policy_node_below_max_assoc(node))
			continue;

		signal = usteer_roam_rcpi_signal(mr, offset);
		if (!over_min_signal(node, signal))
			continue;

		if (!better_signal_strength(cur_signal, signal))
			continue;

		if (candidate && signal <= best)
			continue;

		candidate = node;
		best = signal;
	}

	if (!candidate)
		return NULL;

	MSG(VERBOSE, "station " MAC_ADDR_FMT " measures %s at %d dBm, %s at %d dBm\n",
	    MAC_ADDR_DATA(si_ref->sta->addr), usteer_node_name(candidate), best,
	    usteer_node_name(si_ref->node), cur_signal);

	if (ev) {
		ev->node_other = candidate;
		ev->select_reasons = (1 << UEV_SELECT_REASON_SIGNAL);
		ev->threshold.cur = cur_signal;
		ev->threshold.ref = best;
	}

	return candidate;
}

static struct usteer_node *
usteer_roam_sm_found_better_node(struct sta_info *si, struct uevent *ev, enum roam_trigger_state next_state)
{
	uint64_t max_age = 2 * config.roam_scan_interval;
	struct usteer_measurement_report *mr;
	struct sta_info *candidate;
	struct usteer_node *node = NULL;
	bool reported = false;

	if (max_age > current_time - si->roam_scan_start)
		max_age = current_time - si->roam_scan_start;

	/* Where the station's Beacon report names its node and another one,
	 * the report decides. */
	mr = usteer_roam_measurement(si, si->node, current_time - max_age);
	if (mr)
		node = find_better_measured_node(si, ev, mr, current_time - max_age,
						 &reported);

	if (!reported) {
		candidate = find_better_candidate(si, ev, (1 << UEV_SELECT_REASON_SIGNAL), max_age);
		if (candidate)
			node = candidate->node;
	}

	if (node)
		usteer_roam_set_state(si, next_state, ev);

	return node;
}

static bool
usteer_roam_trigger_sm(struct usteer_local_node *ln, struct sta_info *si)
{
	struct usteer_node *candidate;
	uint32_t disassoc_timer;
	uint32_t validity_period;
	struct uevent ev = {
		.si_cur = si,
	};

	switch (si->roam_state) {
	case ROAM_TRIGGER_SCAN:
		if (!si->roam_tries) {
			si->roam_scan_start = current_time;
		}

		/* Check if we've found a better node regardless of the scan-interval */
		if (usteer_roam_sm_found_better_node(si, &ev, ROAM_TRIGGER_SCAN_DONE))
			break;

		/* Only scan every scan-interval */
		if (current_time - si->roam_event < config.roam_scan_interval)
			break;

		/* Check if no node was found within roam_scan_tries tries */
		if (config.roam_scan_tries && si->roam_tries >= config.roam_scan_tries) {
			if (!config.roam_scan_timeout) {
				usteer_roam_set_state(si, ROAM_TRIGGER_SCAN_DONE, &ev);
			} else {
				/* Set timeout until roam_scans are paused */
				si->roam_scan_timeout_start = current_time;
				usteer_roam_set_state(si, ROAM_TRIGGER_IDLE, &ev);
			}
			break;
		}

		/* Send beacon-request to client */
		usteer_ubus_trigger_client_scan(si);
		usteer_roam_sm_start_scan(si, &ev);
		break;

	case ROAM_TRIGGER_IDLE:
		usteer_roam_sm_start_scan(si, &ev);
		break;

	case ROAM_TRIGGER_SCAN_DONE:
		/* Roaming time over, switch back to ROAM_TRIGGER_IDLE */
		if (si->roam_transition_start && current_time - si->roam_transition_start > config.roam_kick_delay) {
			si->roam_transition_start = 0;
			usteer_roam_set_state(si, ROAM_TRIGGER_IDLE, &ev);
			break;
		}

		candidate = usteer_roam_sm_found_better_node(si, &ev, ROAM_TRIGGER_SCAN_DONE);
		/* Kick back in case no better node is found */
		if (!candidate) {
			usteer_roam_set_state(si, ROAM_TRIGGER_IDLE, &ev);
			break;
		}

		if (!candidate->rrm_nr)
			MSG(VERBOSE, "Candidates node rrm nr not returned from hostapd. Neighbor list empty!");

		if (!si->roam_transition_start)
			si->roam_transition_start = current_time;
		si->roam_transition_request_validity_end = current_time + 10000;
		si->roam_request_time = current_time;
		si->roam_request_counted = false;
		validity_period = 10000 / usteer_local_node_get_beacon_interval(ln); /* ~ 10 seconds */
		if (si->sta->aggressiveness >= 2) {
			if (!si->kick_time)
				si->kick_time = current_time + config.roam_kick_delay;
			if (si->sta->aggressiveness >= 3)
				disassoc_timer = (si->kick_time - current_time) / usteer_local_node_get_beacon_interval(ln);
			else
				disassoc_timer = 0;
			usteer_ubus_bss_transition_request(si, 1, true, disassoc_timer, true, validity_period, candidate);
			/* Countdown end */
			if (disassoc_timer < validity_period) {
				si->roam_transition_start = 0;
				usteer_roam_set_state(si, ROAM_TRIGGER_IDLE, &ev);
			}
		} else {
			usteer_ubus_bss_transition_request(si, 1, false, 0, true, validity_period, candidate);
			/* One request and no countdown: the next one starts anew */
			si->roam_transition_start = 0;
			usteer_roam_set_state(si, ROAM_TRIGGER_IDLE, &ev);
		}
		break;
	}

	return false;
}

/* Whether the last answer of the station was to a request for its fall: it
 * came within the validity of that request, 10 seconds */
static bool
usteer_roam_fall_answered(struct sta_info *si)
{
	uint64_t answer = si->bss_transition_response.timestamp;

	return si->roam_drop_time && answer >= si->roam_drop_time &&
	       answer - si->roam_drop_time < 10000;
}

/* Why a station may not be asked to roam now, or NULL; fall for the request
 * for a fall */
static const char *
usteer_policy_roam_block(struct sta_info *si, uint32_t min_connected, bool fall)
{
	/* Only trigger for connected STAs */
	if (si->connected != STA_CONNECTED)
		return "not connected";

	/* Skip a station that has since connected to another node */
	if (usteer_sta_info_moved(si))
		return "connected to another node since";

	/* Only trigger for STA with active roaming */
	if (!si->sta->aggressiveness)
		return "aggressiveness 0";

	/* Skip on pending kick */
	if (si->kick_time && si->kick_time <= current_time)
		return "kick pending";

	/* Skip if in validity period */
	if (current_time < si->roam_transition_request_validity_end)
		return "request still valid";

	/* Skip on rejected transition. A request for a fall waits only after
	 * another one of its kind was turned down: a station that had turned
	 * down a request to go back to 5 GHz was not asked when its signal
	 * fell from -63 to -86 dBm 40 seconds later, and associated anew. */
	if (si->bss_transition_response.status_code &&
	    current_time - si->bss_transition_response.timestamp < config.steer_reject_timeout &&
	    (!fall || usteer_roam_fall_answered(si)))
		return "rejected within steer_reject_timeout";

	/* Skip if transition accepted */
	if (!si->bss_transition_response.status_code && current_time - si->bss_transition_response.timestamp < config.roam_kick_delay)
		return "accepted within roam_kick_delay";

	/* Skip on previous kick attempt */
	if (current_time - si->roam_kick < config.roam_trigger_interval)
		return "kicked within roam_trigger_interval";

	/* Skip if connection is established shorter than min_connected */
	if (current_time - si->connected_since < min_connected)
		return "connected too shortly";

	return NULL;
}

static bool
usteer_policy_can_roam(struct sta_info *si, uint32_t min_connected)
{
	return !usteer_policy_roam_block(si, min_connected, false);
}

bool usteer_policy_can_perform_roam(struct sta_info *si)
{
	return usteer_policy_can_roam(si, config.roam_trigger_interval);
}

static bool
usteer_local_node_roam_sm_active(struct sta_info *si, int min_signal)
{
	if (!usteer_policy_can_perform_roam(si))
		return false;

	/* Signal has to be below scan / roam threshold */
	if (si->signal >= min_signal)
		return false;

	return true;
}

/* The strongest signal of a connected station within the last interval */
static int
usteer_sta_info_signal_peak(struct sta_info *si, uint32_t interval)
{
	int peak = NO_SIGNAL;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(si->signal_history); i++) {
		if (!si->signal_history[i].time ||
		    current_time - si->signal_history[i].time > interval)
			continue;

		if (peak == NO_SIGNAL || si->signal_history[i].signal > peak)
			peak = si->signal_history[i].signal;
	}

	return peak;
}

/* A station whose signal falls fast below roam_trigger_snr is moving away
 * from its node, and may lose the link before the scans are over. */
static bool
usteer_roam_signal_dropped(struct sta_info *si, int *peak)
{
	if (!config.roam_drop_threshold || !config.roam_trigger_snr ||
	    !si->bss_transition)
		return false;

	/* One request per fall */
	if (current_time - si->roam_drop_time < config.roam_drop_interval)
		return false;

	if (si->signal >= usteer_snr_to_signal(si->node, config.roam_trigger_snr))
		return false;

	*peak = usteer_sta_info_signal_peak(si, config.roam_drop_interval);
	if (*peak == NO_SIGNAL ||
	    *peak - si->signal < (int) config.roam_drop_threshold)
		return false;

	/* A station that just arrived may be passing through: wait one
	 * roam_drop_interval, not roam_trigger_interval */
	return !usteer_policy_roam_block(si, config.roam_drop_interval, true);
}

/* Name at once, without disassociation imminent, every node, each with its
 * preference, and let the station choose from its own scan while it still
 * hears them */
static void
usteer_roam_name_every_node(struct usteer_local_node *ln, struct sta_info *si,
			    int peak)
{
	uint32_t validity_period;

	MSG(VERBOSE, "station " MAC_ADDR_FMT " signal fell from %d to %d dBm within %u ms\n",
	    MAC_ADDR_DATA(si->sta->addr), peak, si->signal, config.roam_drop_interval);

	si->roam_drop_time = current_time;
	si->roam_transition_request_validity_end = current_time + 10000;
	validity_period = 10000 / usteer_local_node_get_beacon_interval(ln);
	usteer_ubus_bss_transition_request_fall(si, 1, true, validity_period);
}

/* RCPI from which a Beacon report reads differently the standard way and
 * as 255 + dBm: the standard reading of 145 is -37.5 dBm, the other -110 */
#define USTEER_RCPI_AMBIGUOUS 145

/* A station on 2.4 GHz is asked for a Beacon report every
 * band_return_interval. If it measures a 5 GHz node of its SSID at
 * band_return_snr or more, it gets a request naming that node, the
 * strongest one if several, once per report. A request for a fall may have
 * sent it to the 2.4 GHz of its own host, and nothing else brings it back to
 * 5 GHz while its signal stays above roam_scan_snr: one stayed four minutes
 * at -66 to -75 dBm with the 5 GHz of the other host at -49 dBm.
 * A station hears a node stronger than the node hears it, and the roaming
 * state machine of the 5 GHz node goes by what that node hears. So what the
 * station measures of a 5 GHz node counts less that difference, as its own
 * node shows it: a station called to a 5 GHz node that hears it below
 * roam_scan_snr is sent back from there, and called again from here.
 * A station that leaves USTEER_BAND_RETURN_MAX_MISSES of these requests in
 * a row unanswered gets neither them nor the Beacon requests any more until
 * it connects anew: one answered every Beacon request and never a BSS
 * transition request, and got both every minute. */
static void
usteer_local_node_band_return(struct usteer_local_node *ln, struct sta_info *si)
{
	struct usteer_measurement_report *cur = NULL, *mr;
	struct usteer_node *node, *best = NULL;
	int signal, best_signal = 0, asym = 0;
	uint32_t validity_period;
	bool offset = false, scanned;

	if (!config.band_return_snr || !config.band_return_interval)
		return;

	if (si->node->freq > 4000 || !si->bss_transition ||
	    !usteer_sta_supports_beacon_measurement_mode(si, BEACON_MEASUREMENT_ACTIVE))
		return;

	if (!usteer_policy_can_roam(si, config.roam_drop_interval))
		return;

	/* The last request of this connection, once its validity is over:
	 * answered or not */
	if (si->band_return_time && si->band_return_time >= si->connected_since &&
	    !si->band_return_counted) {
		si->band_return_counted = true;
		if (si->bss_transition_response.timestamp >= si->band_return_time) {
			si->band_return_misses = 0;
		} else if (++si->band_return_misses >= USTEER_BAND_RETURN_MAX_MISSES) {
			MSG(VERBOSE, "station " MAC_ADDR_FMT " left %u requests for 5 GHz unanswered, no more until it connects anew\n",
			    MAC_ADDR_DATA(si->sta->addr), si->band_return_misses);
		}
	}

	if (si->band_return_misses >= USTEER_BAND_RETURN_MAX_MISSES)
		return;

	/* What it measured in an earlier connection does not count */
	scanned = si->band_return_scan && si->band_return_scan >= si->connected_since;

	if (scanned && si->band_return_time < si->band_return_scan) {
		/* Its measurement of its own node in the same report tells how
		 * it reads RCPI; a Link Measurement Report may have replaced it,
		 * then only an RCPI with one reading counts */
		cur = usteer_roam_measurement(si, si->node, si->band_return_scan);
		if (cur) {
			offset = usteer_roam_rcpi_offset(si, cur);
			/* How much stronger the station hears its node than the
			 * node hears it */
			asym = usteer_roam_rcpi_signal(cur, offset) - si->signal;
			if (asym < 0)
				asym = 0;
		}

		list_for_each_entry(mr, &si->sta->measurements, sta_list) {
			node = mr->node;
			if (node == si->node || node->freq < 4000)
				continue;

			if (!usteer_roam_measurement_valid(mr, si->band_return_scan))
				continue;

			if (!cur && mr->rcpi >= USTEER_RCPI_AMBIGUOUS)
				continue;

			if (strcmp(node->ssid, si->node->ssid) != 0)
				continue;

			if (!usteer_policy_node_below_max_assoc(node))
				continue;

			signal = usteer_roam_rcpi_signal(mr, offset);
			if (signal - asym < usteer_snr_to_signal(node, config.band_return_snr))
				continue;

			if (best && signal <= best_signal)
				continue;

			best = node;
			best_signal = signal;
		}
	}

	if (best) {
		MSG(VERBOSE, "station " MAC_ADDR_FMT " on 2.4 GHz at %d dBm measures %s at %d dBm\n",
		    MAC_ADDR_DATA(si->sta->addr), si->signal, usteer_node_name(best),
		    best_signal);
		si->band_return_time = current_time;
		si->band_return_counted = false;
		validity_period = 10000 / usteer_local_node_get_beacon_interval(ln);
		usteer_ubus_bss_transition_request(si, 1, false, 0, true,
						   validity_period, best);
		si->roam_transition_request_validity_end = current_time + 10000;
		return;
	}

	if (scanned &&
	    current_time - si->band_return_scan < config.band_return_interval)
		return;

	si->band_return_scan = current_time;
	usteer_ubus_trigger_client_scan(si);
}

/* Whether a station turned down, or left unanswered, roam_reject_limit BSS
 * transition requests of the roaming state machine in a row within its
 * connection. Each request counts once its answer is in or its validity is
 * over; one it accepts starts the count anew. steer_reject_timeout only
 * spaces the requests out: one station on 5 GHz at -80 dBm, heard at -70 on
 * 2.4 GHz, turned down 31 requests for the 2.4 GHz within nine hours and
 * stayed. */
static bool
usteer_roam_rejected_enough(struct sta_info *si)
{
	bool answered;

	if (!config.roam_reject_limit)
		return false;

	if (si->roam_request_time && si->roam_request_time >= si->connected_since &&
	    !si->roam_request_counted) {
		answered = si->bss_transition_response.timestamp >= si->roam_request_time;
		if (!answered && current_time < si->roam_transition_request_validity_end)
			return si->roam_rejects >= config.roam_reject_limit;

		si->roam_request_counted = true;
		if (answered && !si->bss_transition_response.status_code) {
			si->roam_rejects = 0;
		} else if (++si->roam_rejects == config.roam_reject_limit) {
			MSG(VERBOSE, "station " MAC_ADDR_FMT " turned down %u requests in a row, no more until it connects anew\n",
			    MAC_ADDR_DATA(si->sta->addr), si->roam_rejects);
		}
	}

	return si->roam_rejects >= config.roam_reject_limit;
}

static uint32_t
usteer_roam_hash(uint32_t hash, uint64_t val)
{
	int i;

	for (i = 0; i < 8; i++) {
		hash ^= (val >> (8 * i)) & 0xff;
		hash *= 16777619;
	}

	return hash;
}

#define USTEER_ROAM_LOG_LEN	1400

/* What roam_check goes by for a connected station of log_mac_list: its
 * signal and the thresholds, why it may not be asked to roam, the requests
 * and answers so far, what the other nodes hear of it and what it measured
 * of them. Logged when any but a signal changes, or its signal by 3 dB. */
static void
usteer_roam_log(struct sta_info *si, int min_signal)
{
	struct usteer_measurement_report *mr;
	struct sta_info *other;
	const char *block;
	uint32_t hash = 2166136261u;
	char buf[USTEER_ROAM_LOG_LEN];
	int len, peak;

	if (!si->sta->logged || si->connected != STA_CONNECTED)
		return;

	block = usteer_policy_roam_block(si, config.roam_trigger_interval, false);
	hash = usteer_roam_hash(hash, si->roam_state);
	hash = usteer_roam_hash(hash, (uintptr_t) block);
	hash = usteer_roam_hash(hash, si->roam_drop_time);
	hash = usteer_roam_hash(hash, si->bss_transition_response.timestamp);
	hash = usteer_roam_hash(hash, si->band_return_scan);
	hash = usteer_roam_hash(hash, si->band_return_time);
	hash = usteer_roam_hash(hash, si->roam_rejects);

	list_for_each_entry(other, &si->sta->nodes, list) {
		if (other == si)
			continue;
		hash = usteer_roam_hash(hash, (uintptr_t) other->node);
		hash = usteer_roam_hash(hash, other->signal);
		hash = usteer_roam_hash(hash, other->connected);
	}

	list_for_each_entry(mr, &si->sta->measurements, sta_list) {
		hash = usteer_roam_hash(hash, (uintptr_t) mr->node);
		hash = usteer_roam_hash(hash, mr->timestamp);
	}

	if (hash == si->dbg.roam_hash &&
	    abs(si->signal - si->dbg.roam_signal) < 3)
		return;

	si->dbg.roam_hash = hash;
	si->dbg.roam_signal = si->signal;

	peak = usteer_sta_info_signal_peak(si, config.roam_drop_interval);
	len = snprintf(buf, sizeof(buf),
		       "roam signal %d dBm, peak %d in %u ms, scan below %d, "
		       "trigger %d, state %s try %u, %s",
		       si->signal, peak, config.roam_drop_interval, min_signal,
		       config.roam_trigger_snr ?
		       usteer_snr_to_signal(si->node, config.roam_trigger_snr) : 0,
		       usteer_roam_state_name(si->roam_state), si->roam_tries,
		       block ? block : "may roam");

	if (si->roam_drop_time && si->roam_drop_time >= si->connected_since)
		len += snprintf(buf + len, sizeof(buf) - len,
				"; fall request %llu ms ago",
				(unsigned long long) (current_time - si->roam_drop_time));

	if (si->bss_transition_response.timestamp)
		len += snprintf(buf + len, sizeof(buf) - len,
				"; answer %u %llu ms ago",
				si->bss_transition_response.status_code,
				(unsigned long long) (current_time - si->bss_transition_response.timestamp));

	if (si->roam_rejects)
		len += snprintf(buf + len, sizeof(buf) - len,
				"; turned down %u in a row", si->roam_rejects);

	if (si->band_return_scan && si->band_return_scan >= si->connected_since)
		len += snprintf(buf + len, sizeof(buf) - len,
				"; band scan %llu ms ago",
				(unsigned long long) (current_time - si->band_return_scan));

	len += snprintf(buf + len, sizeof(buf) - len, "; heard:");
	list_for_each_entry(other, &si->sta->nodes, list) {
		if (other == si || len >= (int) sizeof(buf))
			continue;

		len += snprintf(buf + len, sizeof(buf) - len,
				" %s %d dBm %llu ms",
				usteer_node_name(other->node), other->signal,
				(unsigned long long) (current_time - other->seen));
		if (other->connected != STA_CONNECTED || len >= (int) sizeof(buf))
			continue;

		/* Since when, if its host tells: this decides whether the
		 * station has moved there */
		if (other->connected_since)
			len += snprintf(buf + len, sizeof(buf) - len,
					" connected for %llu ms",
					(unsigned long long) (current_time - other->connected_since));
		else
			len += snprintf(buf + len, sizeof(buf) - len, " connected");
	}

	if (len < (int) sizeof(buf))
		len += snprintf(buf + len, sizeof(buf) - len, "; measured:");
	list_for_each_entry(mr, &si->sta->measurements, sta_list) {
		if (len >= (int) sizeof(buf))
			break;

		len += snprintf(buf + len, sizeof(buf) - len,
				" %s rcpi %u rsni %u %s %llu ms",
				usteer_node_name(mr->node), mr->rcpi, mr->rsni,
				mr->beacon ? "beacon" : "link",
				(unsigned long long) (current_time - mr->timestamp));
	}

	usteer_log_text(si->sta->addr, si->node, buf);
}

static void
usteer_local_node_roam_check(struct usteer_local_node *ln, struct uevent *ev)
{
	struct sta_info *si;
	int min_signal;
	int peak;

	if (config.roam_scan_snr)
		min_signal = config.roam_scan_snr;
	else if (config.roam_trigger_snr)
		min_signal = config.roam_trigger_snr;
	else
		return;

	usteer_update_time();
	min_signal = usteer_snr_to_signal(&ln->node, min_signal);

	list_for_each_entry(si, &ln->node.sta_info, node_list) {
		usteer_roam_log(si, min_signal);

		if (usteer_roam_signal_dropped(si, &peak)) {
			usteer_roam_name_every_node(ln, si, peak);
			continue;
		}

		if (!usteer_local_node_roam_sm_active(si, min_signal)) {
			usteer_roam_set_state(si, ROAM_TRIGGER_IDLE, ev);
			usteer_local_node_band_return(ln, si);
			continue;
		}

		if (usteer_roam_rejected_enough(si)) {
			usteer_roam_set_state(si, ROAM_TRIGGER_IDLE, ev);
			continue;
		}

		/*
		 * If the state machine kicked a client, other clients should wait
		 * until the next turn
		 */
		if (usteer_roam_trigger_sm(ln, si))
			return;
	}
}

static void
usteer_local_node_snr_kick(struct usteer_local_node *ln)
{
	unsigned int min_count = DIV_ROUND_UP(config.min_snr_kick_delay, config.local_sta_update);
	struct uevent ev = {
		.node_local = &ln->node,
	};
	struct sta_info *si;
	int min_signal;

	if (!config.min_snr)
		return;

	min_signal = usteer_snr_to_signal(&ln->node, config.min_snr);
	ev.threshold.ref = min_signal;

	list_for_each_entry(si, &ln->node.sta_info, node_list) {
		if (si->connected != STA_CONNECTED)
			continue;

		if (si->signal >= min_signal) {
			si->below_min_snr = 0;
			continue;
		} else {
			si->below_min_snr++;
		}

		if (si->below_min_snr <= min_count)
			continue;

		ev.type = UEV_SIGNAL_KICK;
		ev.threshold.cur = si->signal;
		ev.count = si->kick_count;
		usteer_event(&ev);

		usteer_ubus_kick_client(si, KICK_REASON_UNSPECIFIED);
		return;
	}
}

static void
usteer_local_node_load_kick(struct usteer_local_node *ln)
{
	struct usteer_node *node = &ln->node;
	struct sta_info *kick1 = NULL, *kick2 = NULL;
	struct sta_info *candidate = NULL;
	struct sta_info *si;
	struct uevent ev = {
		.node_local = &ln->node,
	};
	unsigned int min_count = DIV_ROUND_UP(config.load_kick_delay, config.local_sta_update);

	if (!config.load_kick_enabled || !config.load_kick_threshold ||
	    !config.load_kick_delay)
		return;

	if (node->load < config.load_kick_threshold) {
		if (!ln->load_thr_count)
			return;

		ln->load_thr_count = 0;
		ev.type = UEV_LOAD_KICK_RESET;
		ev.threshold.cur = node->load;
		ev.threshold.ref = config.load_kick_threshold;
		goto out;
	}

	if (++ln->load_thr_count <= min_count) {
		if (ln->load_thr_count > 1)
			return;

		ev.type = UEV_LOAD_KICK_TRIGGER;
		ev.threshold.cur = node->load;
		ev.threshold.ref = config.load_kick_threshold;
		goto out;
	}

	ln->load_thr_count = 0;
	if (node->n_assoc < config.load_kick_min_clients) {
		ev.type = UEV_LOAD_KICK_MIN_CLIENTS;
		ev.threshold.cur = node->n_assoc;
		ev.threshold.ref = config.load_kick_min_clients;
		goto out;
	}

	list_for_each_entry(si, &ln->node.sta_info, node_list) {
		struct sta_info *tmp;

		if (si->connected != STA_CONNECTED)
			continue;

		if (is_more_kickable(kick1, si))
			kick1 = si;

		tmp = find_better_candidate(si, NULL, (1 << UEV_SELECT_REASON_LOAD), 0);
		if (!tmp)
			continue;

		if (is_more_kickable(kick2, si)) {
			kick2 = si;
			candidate = tmp;
		}
	}

	if (!kick1) {
		ev.type = UEV_LOAD_KICK_NO_CLIENT;
		goto out;
	}

	if (kick2)
		kick1 = kick2;

	kick1->kick_count++;

	ev.type = UEV_LOAD_KICK_CLIENT;
	ev.si_cur = kick1;
	ev.si_other = candidate;
	ev.count = kick1->kick_count;

	usteer_ubus_kick_client(kick1, config.load_kick_reason_code);

out:
	usteer_event(&ev);
}

static void
usteer_local_node_perform_kick(struct usteer_local_node *ln)
{
	struct sta_info *si;

	list_for_each_entry(si, &ln->node.sta_info, node_list) {
		if (!si->kick_time || si->kick_time > current_time)
			continue;

		usteer_ubus_kick_client(si, KICK_REASON_BSS_TRANSITION);
	}
}

void
usteer_local_node_kick(struct usteer_local_node *ln)
{
	struct uevent ev = {
		.node_local = &ln->node,
	};

	usteer_local_node_perform_kick(ln);

	usteer_local_node_snr_kick(ln);
	usteer_local_node_load_kick(ln);
	usteer_local_node_roam_check(ln, &ev);
}
