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

#define _GNU_SOURCE

#include <sys/types.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <netinet/in.h>
#include <net/if.h>
#include <arpa/inet.h>
#include <ifaddrs.h>
#include <errno.h>
#include <stdlib.h>
#include <unistd.h>

#include <libubox/vlist.h>
#include <libubox/avl-cmp.h>
#include <libubox/usock.h>
#include "usteer.h"
#include "remote.h"
#include "node.h"

static uint32_t local_id;
static struct uloop_fd remote_fd;
static struct uloop_timeout remote_timer;
static struct uloop_timeout reload_timer;

static struct blob_buf buf;
static uint32_t msg_seq;
static uint32_t update_count;
/* How many updates to go to the next hello. None before the socket is open. */
static uint32_t hello_wait = 1;

/* What IP and UDP add to a message */
#define APMSG_V4_OVERHEAD	(20 + 8)
#define APMSG_V6_OVERHEAD	(40 + 8)

/* For how many updates a station goes out that was just heard or has just
 * left, and every how many updates any other that is not connected does */
#define APMSG_STA_REPEAT	3
#define APMSG_STA_TURN		10

/* Every how many updates a host without a host_list announces itself */
#define APMSG_HELLO_TURN	10

struct interface {
	struct vlist_node node;
	int ifindex;
};

static void
interfaces_update_cb(struct vlist_tree *tree,
		     struct vlist_node *node_new,
		     struct vlist_node *node_old);

static int remote_host_cmp(const void *k1, const void *k2, void *ptr)
{
	unsigned long v1 = (unsigned long) k1;
	unsigned long v2 = (unsigned long) k2;

	return (v2 > v1) - (v2 < v1);
}

static VLIST_TREE(interfaces, avl_strcmp, interfaces_update_cb, true, true);
LIST_HEAD(remote_nodes);
AVL_TREE(remote_hosts, remote_host_cmp, false, NULL);

static const char *
interface_name(struct interface *iface)
{
	return iface->node.avl.key;
}

static void
interface_check(struct interface *iface)
{
	iface->ifindex = if_nametoindex(interface_name(iface));
	uloop_timeout_set(&reload_timer, 1);
}

static void
interface_init(struct interface *iface)
{
	interface_check(iface);
}

static void
interface_free(struct interface *iface)
{
	avl_delete(&interfaces.avl, &iface->node.avl);
	free(iface);
}

static void
interfaces_update_cb(struct vlist_tree *tree,
		     struct vlist_node *node_new,
		     struct vlist_node *node_old)
{
	struct interface *iface;

	if (node_new && node_old) {
		iface = container_of(node_new, struct interface, node);
		free(iface);
		iface = container_of(node_old, struct interface, node);
		interface_check(iface);
	} else if (node_old) {
		iface = container_of(node_old, struct interface, node);
		interface_free(iface);
	} else {
		iface = container_of(node_new, struct interface, node);
		interface_init(iface);
	}
}

void usteer_interface_add(const char *name)
{
	struct interface *iface;
	char *name_buf;

	iface = calloc_a(sizeof(*iface), &name_buf, strlen(name) + 1);
	strcpy(name_buf, name);
	vlist_add(&interfaces, &iface->node, name_buf);
}

void config_set_interfaces(struct blob_attr *data)
{
	struct blob_attr *cur;
	int rem;

	if (!data)
		return;

	if (!blobmsg_check_attr_list(data, BLOBMSG_TYPE_STRING))
		return;

	vlist_update(&interfaces);
	blobmsg_for_each_attr(cur, data, rem) {
		usteer_interface_add(blobmsg_data(cur));
	}
	vlist_flush(&interfaces);
}

void config_get_interfaces(struct blob_buf *buf)
{
	struct interface *iface;
	void *c;

	c = blobmsg_open_array(buf, "interfaces");
	vlist_for_each_element(&interfaces, iface, node) {
		blobmsg_add_string(buf, NULL, interface_name(iface));
	}
	blobmsg_close_array(buf, c);
}

static void
interface_add_station(struct usteer_remote_node *node, struct blob_attr *data)
{
	struct sta *sta;
	struct sta_info *si, *local_si;
	struct apmsg_sta msg;
	struct usteer_node *local_node;
	bool create;
	bool connect_change;

	if (!parse_apmsg_sta(&msg, data)) {
		MSG(DEBUG, "Cannot parse station in message\n");
		return;
	}

	if (msg.timeout <= 0) {
		MSG(DEBUG, "Refuse to add an already expired station entry\n");
		return;
	}

	sta = usteer_sta_get(msg.addr, true);
	if (!sta)
		return;

	si = usteer_sta_info_get(sta, &node->node, &create);
	if (!si)
		return;

	connect_change = si->connected != msg.connected;
	si->connected = msg.connected;
	si->signal = msg.signal;
	si->seen = current_time - msg.seen;
	si->last_connected = msg.last_connected == APMSG_STA_NEVER_CONNECTED ?
			     0 : current_time - msg.last_connected;

	/* When the station connected there, on the clock of this host: 0 if
	 * the other host does not tell, the lowest time for a connection
	 * older than this clock. */
	si->connected_since = 0;
	if (si->connected == STA_CONNECTED && msg.connected_time >= 0)
		si->connected_since = current_time > (uint64_t) msg.connected_time ?
				      current_time - msg.connected_time : 1;

	si->bss_transition_known = si->connected == STA_CONNECTED &&
				   msg.bss_transition >= 0;
	si->bss_transition = si->bss_transition_known && msg.bss_transition;

	/* What the other host makes of a station of log_mac_list: a new
	 * connection or its end, a signal 3 dB off, or one heard anew */
	if (sta->logged &&
	    (create || connect_change ||
	     abs(si->signal - si->dbg.remote_signal) >= 3 ||
	     (si->connected != STA_CONNECTED &&
	      si->seen > si->dbg.remote_seen + 1000))) {
		char last[40];

		if (msg.last_connected == APMSG_STA_NEVER_CONNECTED)
			snprintf(last, sizeof(last), "never connected");
		else
			snprintf(last, sizeof(last), "last connected %d ms ago",
				 msg.last_connected);

		STA_LOG(si, "remote %s, signal %d dBm, seen %d ms ago, %s, connected for %d ms",
			si->connected == STA_CONNECTED ? "connected" :
			si->connected == STA_DISCONNECTED ? "disconnected" :
			"not connected", si->signal, msg.seen,
			last, msg.connected_time);
		si->dbg.remote_signal = si->signal;
		si->dbg.remote_seen = si->seen;
	}

	/* Check if client roamed to this foreign node */
	if ((connect_change || create) && si->connected == STA_CONNECTED) {
		for_each_local_node(local_node) {
			local_si = usteer_sta_info_get(sta, local_node, NULL);
			if (!local_si)
				continue;

			if (current_time - local_si->last_connected < config.roam_process_timeout) {
				node->node.roam_events.target++;
				/* The local node is where it roamed from */
				local_node->roam_events.source++;
				break;
			}
		}
	}

	usteer_sta_info_update_timeout(si, msg.timeout);
}

static void
remote_node_free(struct usteer_remote_node *node)
{
	list_del(&node->list);
	list_del(&node->host_list);
	usteer_sta_node_cleanup(&node->node);
	usteer_measurement_report_node_cleanup(&node->node);
	free(node);
}

static void
remote_host_free(struct usteer_remote_host *host)
{
	avl_delete(&remote_hosts, &host->avl);
	free(host->host_info);
	free(host->addr);
	free(host);
}

static struct usteer_remote_host *
interface_get_host(const char *addr, unsigned long id)
{
	struct usteer_remote_host *host;

	host = avl_find_element(&remote_hosts, (void *)id, host, avl);
	if (host)
		goto out;

	host = calloc(1, sizeof(*host));
	host->avl.key = (void *)id;
	INIT_LIST_HEAD(&host->nodes);
	avl_insert(&remote_hosts, &host->avl);

out:
	if (host->addr && !strcmp(host->addr, addr))
		return host;

	free(host->addr);
	host->addr = strdup(addr);

	return host;
}

static struct usteer_remote_node *
interface_get_node(struct usteer_remote_host *host, const char *name)
{
	struct usteer_remote_node *node;
	int addr_len = strlen(host->addr);
	char *buf;

	list_for_each_entry(node, &host->nodes, host_list)
		if (!strcmp(node->name, name))
			return node;

	node = calloc_a(sizeof(*node), &buf, addr_len + 1 + strlen(name) + 1);
	node->node.type = NODE_TYPE_REMOTE;
	node->node.created = current_time;

	sprintf(buf, "%s#%s", host->addr, name);
	node->node.avl.key = buf;
	node->name = buf + addr_len + 1;
	node->host = host;
	INIT_LIST_HEAD(&node->node.sta_info);
	INIT_LIST_HEAD(&node->node.measurements);

	list_add_tail(&node->list, &remote_nodes);
	list_add_tail(&node->host_list, &host->nodes);

	return node;
}

static void
interface_add_node(struct usteer_remote_host *host, struct blob_attr *data)
{
	struct usteer_remote_node *node;
	struct apmsg_node msg;
	struct blob_attr *cur;
	int rem;

	if (!parse_apmsg_node(&msg, data)) {
		MSG(DEBUG, "Cannot parse node in message\n");
		return;
	}

	node = interface_get_node(host, msg.name);
	node->check = 0;
	node->node.freq = msg.freq;
	node->node.channel = msg.channel;
	node->node.op_class = msg.op_class;
	node->node.n_assoc = msg.n_assoc;
	node->node.max_assoc = msg.max_assoc;
	node->node.noise = msg.noise;
	node->node.load = msg.load;

	memcpy(node->node.bssid, msg.bssid, sizeof(node->node.bssid));

	snprintf(node->node.ssid, sizeof(node->node.ssid), "%s", msg.ssid);
	usteer_node_set_blob(&node->node.rrm_nr, msg.rrm_nr);
	usteer_node_set_blob(&node->node.node_info, msg.node_info);

	blob_for_each_attr(cur, msg.stations, rem)
		interface_add_station(node, cur);
}

static void
interface_recv_msg(struct interface *iface, char *addr_str, void *buf, int len)
{
	struct usteer_remote_host *host;
	struct blob_attr *data = buf;
	struct apmsg msg;
	struct blob_attr *cur;
	int rem;

	if (config.local_mode)
		return;

	if (blob_pad_len(data) != len) {
		MSG(DEBUG, "Invalid message length (header: %d, real: %d)\n", blob_pad_len(data), len);
		return;
	}

	if (!parse_apmsg(&msg, data)) {
		MSG(DEBUG, "Missing fields in message\n");
		return;
	}

	if (msg.id == local_id)
		return;

	MSG(NETWORK, "Received message on %s (id=%08x->%08x seq=%d len=%d)\n",
		interface_name(iface), msg.id, local_id, msg.seq, len);

	host = interface_get_host(addr_str, msg.id);
	host->ifindex = iface->ifindex;
	host->broadcast = msg.broadcast;
	host->check = 0;
	usteer_node_set_blob(&host->host_info, msg.host_info);

	blob_for_each_attr(cur, msg.nodes, rem)
		interface_add_node(host, cur);
}

void config_set_host_list(struct blob_attr *data)
{
	struct blob_attr *cur;
	struct in6_addr addr;
	const char *str;
	int rem;

	free(config.host_list);
	config.host_list = NULL;

	if (!data || !blobmsg_len(data))
		return;

	config.host_list = blob_memdup(data);

	blobmsg_for_each_attr(cur, config.host_list, rem) {
		str = blobmsg_type(cur) == BLOBMSG_TYPE_STRING ?
		      blobmsg_get_string(cur) : NULL;
		if (!str || (inet_pton(AF_INET, str, &addr) != 1 &&
			     inet_pton(AF_INET6, str, &addr) != 1))
			MSG(INFO, "host_list: ignoring %s, not an IP address\n",
			    str ? str : "an entry that is no string");
	}
}

void config_get_host_list(struct blob_buf *buf)
{
	if (config.host_list)
		blobmsg_add_blob(buf, config.host_list);
}

/* The remote protocol carries no authentication: with a host_list, accept
 * messages only from the addresses on it. An entry that is not an address
 * of this family matches nothing. */
static bool
interface_host_allowed(int af, const void *addr)
{
	struct in6_addr entry;
	struct blob_attr *cur;
	size_t len;
	int rem;

	if (!config.host_list)
		return true;

	len = af == AF_INET ? sizeof(struct in_addr) : sizeof(struct in6_addr);
	blobmsg_for_each_attr(cur, config.host_list, rem) {
		if (blobmsg_type(cur) != BLOBMSG_TYPE_STRING)
			continue;

		if (inet_pton(af, blobmsg_get_string(cur), &entry) != 1)
			continue;

		if (!memcmp(&entry, addr, len))
			return true;
	}

	return false;
}

static struct interface *
interface_find_by_ifindex(int index)
{
	struct interface *iface;

	vlist_for_each_element(&interfaces, iface, node) {
		if (iface->ifindex == index)
			return iface;
	}

	return NULL;
}

static void
interface_recv_v4(struct uloop_fd *u, unsigned int events)
{
	static char buf[APMGR_BUFLEN];
	static char cmsg_buf[( CMSG_SPACE(sizeof(struct in_pktinfo)) + sizeof(int)) + 1];
	static struct sockaddr_in sin;
	char addr_str[INET_ADDRSTRLEN];
	static struct iovec iov = {
		.iov_base = buf,
		.iov_len = sizeof(buf)
	};
	static struct msghdr msg = {
		.msg_name = &sin,
		.msg_namelen = sizeof(sin),
		.msg_iov = &iov,
		.msg_iovlen = 1,
		.msg_control = cmsg_buf,
		.msg_controllen = sizeof(cmsg_buf),
	};
	struct cmsghdr *cmsg;
	int len;

	do {
		struct in_pktinfo *pkti = NULL;
		struct interface *iface;

		len = recvmsg(u->fd, &msg, 0);
		if (len < 0) {
			switch (errno) {
			case EAGAIN:
				return;
			case EINTR:
				continue;
			default:
				perror("recvmsg");
				uloop_fd_delete(u);
				return;
			}
		}

		for (cmsg = CMSG_FIRSTHDR(&msg); cmsg; cmsg = CMSG_NXTHDR(&msg, cmsg)) {
			if (cmsg->cmsg_type != IP_PKTINFO)
				continue;

			pkti = (struct in_pktinfo *) CMSG_DATA(cmsg);
		}

		if (!pkti) {
			MSG(DEBUG, "Received packet without ifindex\n");
			continue;
		}

		iface = interface_find_by_ifindex(pkti->ipi_ifindex);
		if (!iface) {
			MSG(DEBUG, "Received packet from unconfigured interface %d\n", pkti->ipi_ifindex);
			continue;
		}

		inet_ntop(AF_INET, &sin.sin_addr, addr_str, sizeof(addr_str));
		if (!interface_host_allowed(AF_INET, &sin.sin_addr)) {
			MSG(DEBUG, "Received packet from %s, not in host_list\n", addr_str);
			continue;
		}

		interface_recv_msg(iface, addr_str, buf, len);
	} while (1);
}


static void interface_recv_v6(struct uloop_fd *u, unsigned int events){
	static char buf[APMGR_BUFLEN];
	static char cmsg_buf[( CMSG_SPACE(sizeof(struct in6_pktinfo)) + sizeof(int)) + 1];
	static struct sockaddr_in6 sin;
	static struct iovec iov = {
		.iov_base = buf,
		.iov_len = sizeof(buf)
	};
	static struct msghdr msg = {
		.msg_name = &sin,
		.msg_namelen = sizeof(sin),
		.msg_iov = &iov,
		.msg_iovlen = 1,
		.msg_control = cmsg_buf,
		.msg_controllen = sizeof(cmsg_buf),
	};
	struct cmsghdr *cmsg;
	char addr_str[INET6_ADDRSTRLEN];
	int len;

	do {
		struct in6_pktinfo *pkti = NULL;
		struct interface *iface;

		len = recvmsg(u->fd, &msg, 0);
		if (len < 0) {
			switch (errno) {
			case EAGAIN:
				return;
			case EINTR:
				continue;
			default:
				perror("recvmsg");
				uloop_fd_delete(u);
				return;
			}
		}

		for (cmsg = CMSG_FIRSTHDR(&msg); cmsg; cmsg = CMSG_NXTHDR(&msg, cmsg)) {
			if (cmsg->cmsg_type != IPV6_PKTINFO)
				continue;

			pkti = (struct in6_pktinfo *) CMSG_DATA(cmsg);
		}

		if (!pkti) {
			MSG(DEBUG, "Received packet without ifindex\n");
			continue;
		}

		iface = interface_find_by_ifindex(pkti->ipi6_ifindex);
		if (!iface) {
			MSG(DEBUG, "Received packet from unconfigured interface %d\n", pkti->ipi6_ifindex);
			continue;
		}

		inet_ntop(AF_INET6, &sin.sin6_addr, addr_str, sizeof(addr_str));
		if (sin.sin6_addr.s6_addr[0] == 0) {
			/* IPv4 mapped address. Ignore. */
			continue;
		}

		if (!interface_host_allowed(AF_INET6, &sin.sin6_addr)) {
			MSG(DEBUG, "Received packet from %s, not in host_list\n", addr_str);
			continue;
		}

		interface_recv_msg(iface, addr_str, buf, len);
	} while (1);
}

static int
interface_sendmsg_v4(int ifindex, struct in_addr addr, int flags, struct blob_attr *data)
{
	static size_t cmsg_data[( CMSG_SPACE(sizeof(struct in_pktinfo)) / sizeof(size_t)) + 1];
	static struct sockaddr_in a;
	static struct iovec iov;
	static struct msghdr m = {
		.msg_name = (struct sockaddr *) &a,
		.msg_namelen = sizeof(a),
		.msg_iov = &iov,
		.msg_iovlen = 1,
		.msg_control = cmsg_data,
		.msg_controllen = CMSG_LEN(sizeof(struct in_pktinfo)),
	};
	struct in_pktinfo *pkti;
	struct cmsghdr *cmsg;

	a.sin_family = AF_INET;
	a.sin_port = htons(APMGR_PORT);
	a.sin_addr = addr;

	memset(cmsg_data, 0, sizeof(cmsg_data));
	cmsg = CMSG_FIRSTHDR(&m);
	cmsg->cmsg_len = m.msg_controllen;
	cmsg->cmsg_level = IPPROTO_IP;
	cmsg->cmsg_type = IP_PKTINFO;

	pkti = (struct in_pktinfo *) CMSG_DATA(cmsg);
	pkti->ipi_ifindex = ifindex;

	iov.iov_base = data;
	iov.iov_len = blob_pad_len(data);

	return sendmsg(remote_fd.fd, &m, flags);
}

static void interface_send_msg_v4(struct interface *iface, struct blob_attr *data)
{
	struct in_addr addr = { .s_addr = htonl(INADDR_BROADCAST) };

	if (interface_sendmsg_v4(iface->ifindex, addr, 0, data) < 0)
		perror("sendmsg");
}


static void interface_send_msg_v6(struct interface *iface, struct blob_attr *data) {
	static struct sockaddr_in6 groupSock = {};

	groupSock.sin6_family = AF_INET6;
	inet_pton(AF_INET6, APMGR_V6_MCAST_GROUP, &groupSock.sin6_addr);
	groupSock.sin6_port = htons(APMGR_PORT);

	setsockopt(remote_fd.fd, IPPROTO_IPV6, IPV6_MULTICAST_IF, &iface->ifindex, sizeof(iface->ifindex));

	if (sendto(remote_fd.fd, data, blob_pad_len(data), 0, (const struct sockaddr *)&groupSock, sizeof(groupSock)) < 0)
		perror("sendmsg");
}

static void interface_send_msg(struct interface *iface, struct blob_attr *data){
	if (config.ipv6) {
		interface_send_msg_v6(iface, data);
	} else {
		interface_send_msg_v4(iface, data);
	}
}

static void interface_send_msg_all(struct blob_attr *data)
{
	struct interface *iface;

	vlist_for_each_element(&interfaces, iface, node)
		interface_send_msg(iface, data);
}

/* Whether an address is one of this host. Its addresses are read again after
 * a second. */
static bool
interface_addr_local(int af, const void *addr)
{
	static struct ifaddrs *addrs;
	static uint64_t addrs_time;
	struct ifaddrs *cur;
	const void *local;

	if (!addrs || current_time - addrs_time >= 1000) {
		if (addrs)
			freeifaddrs(addrs);

		if (getifaddrs(&addrs))
			addrs = NULL;

		addrs_time = current_time;
	}

	for (cur = addrs; cur; cur = cur->ifa_next) {
		if (!cur->ifa_addr || cur->ifa_addr->sa_family != af)
			continue;

		if (af == AF_INET)
			local = &((struct sockaddr_in *) cur->ifa_addr)->sin_addr;
		else
			local = &((struct sockaddr_in6 *) cur->ifa_addr)->sin6_addr;

		if (!memcmp(local, addr, af == AF_INET ? sizeof(struct in_addr) :
						     sizeof(struct in6_addr)))
			return true;
	}

	return false;
}

static void
interface_send_msg_to(struct blob_attr *data, const struct sockaddr *addr, socklen_t len)
{
	if (sendto(remote_fd.fd, data, blob_pad_len(data), 0, addr, len) < 0)
		MSG(DEBUG, "Failed to send message to a host: %s\n",
		    strerror(errno));
}

/*
 * With a host_list the messages are for those hosts alone, so send them to
 * their addresses. As a broadcast they also go to every station of the
 * network, which has no use for them. The list may name this host as well:
 * all the hosts can then have the same one.
 */
static void interface_send_msg_hosts(struct blob_attr *data)
{
	struct sockaddr_in6 a6 = {
		.sin6_family = AF_INET6,
		.sin6_port = htons(APMGR_PORT),
	};
	struct sockaddr_in a4 = {
		.sin_family = AF_INET,
		.sin_port = htons(APMGR_PORT),
	};
	int af = config.ipv6 ? AF_INET6 : AF_INET;
	void *addr = config.ipv6 ? (void *) &a6.sin6_addr : (void *) &a4.sin_addr;
	struct interface *iface;
	struct blob_attr *cur;
	int rem;

	blobmsg_for_each_attr(cur, config.host_list, rem) {
		if (blobmsg_type(cur) != BLOBMSG_TYPE_STRING ||
		    inet_pton(af, blobmsg_get_string(cur), addr) != 1 ||
		    interface_addr_local(af, addr))
			continue;

		if (!config.ipv6) {
			interface_send_msg_to(data, (struct sockaddr *) &a4, sizeof(a4));
			continue;
		}

		if (!IN6_IS_ADDR_LINKLOCAL(&a6.sin6_addr)) {
			a6.sin6_scope_id = 0;
			interface_send_msg_to(data, (struct sockaddr *) &a6, sizeof(a6));
			continue;
		}

		/* A link-local address is of one interface: try them all */
		vlist_for_each_element(&interfaces, iface, node) {
			a6.sin6_scope_id = iface->ifindex;
			interface_send_msg_to(data, (struct sockaddr *) &a6, sizeof(a6));
		}
	}
}

/* Whether one of the interfaces has no IPv4 address. The messages that leave
 * there carry an address of another interface, and OpenWrt does not answer
 * the ARP requests for it that come in on this one (arp_ignore). */
static bool interface_addr_missing(void)
{
	struct interface *iface;
	struct ifreq ifr;

	vlist_for_each_element(&interfaces, iface, node) {
		memset(&ifr, 0, sizeof(ifr));
		snprintf(ifr.ifr_name, sizeof(ifr.ifr_name), "%s", interface_name(iface));
		if (ioctl(remote_fd.fd, SIOCGIFADDR, &ifr) < 0 && errno == EADDRNOTAVAIL)
			return true;
	}

	return false;
}

/*
 * Without a host_list the messages go to the hosts this one has heard from,
 * at the address and on the interface their last message came from. They get
 * no further than the broadcast they replace did: never through a gateway,
 * and a host is reached there even if it is of another subnet.
 */
static void interface_send_msg_known(struct blob_attr *data)
{
	struct sockaddr_in6 a6 = {
		.sin6_family = AF_INET6,
		.sin6_port = htons(APMGR_PORT),
	};
	struct usteer_remote_host *host;
	struct in_addr a4;

	/* A broadcast for one host gets to all the others as well */
	avl_for_each_element(&remote_hosts, host, avl) {
		if (!host->broadcast)
			continue;

		interface_send_msg_all(data);
		return;
	}

	avl_for_each_element(&remote_hosts, host, avl) {
		if (config.ipv6) {
			if (inet_pton(AF_INET6, host->addr, &a6.sin6_addr) != 1)
				continue;

			a6.sin6_scope_id = host->ifindex;
			interface_send_msg_to(data, (struct sockaddr *) &a6, sizeof(a6));
			continue;
		}

		if (inet_pton(AF_INET, host->addr, &a4) != 1)
			continue;

		if (interface_sendmsg_v4(host->ifindex, a4, MSG_DONTROUTE, data) < 0)
			MSG(DEBUG, "Failed to send message to %s: %s\n",
			    host->addr, strerror(errno));
	}
}

/* How long ago the station was last connected, for the other hosts. One
 * that never was has no time to count from: the time since 0 on the clock
 * of this host says nothing to them. */
static int usteer_sta_info_last_connected(struct sta_info *si)
{
	uint64_t ago;

	if (si->connected)
		return 0;

	if (!si->last_connected)
		return APMSG_STA_NEVER_CONNECTED;

	ago = current_time - si->last_connected;

	return ago < APMSG_STA_NEVER_CONNECTED ? ago : APMSG_STA_NEVER_CONNECTED - 1;
}

static void usteer_send_sta_info(struct sta_info *sta)
{
	int seen = current_time - sta->seen;
	int last_connected = usteer_sta_info_last_connected(sta);
	void *c;

	c = blob_nest_start(&buf, 0);
	blob_put(&buf, APMSG_STA_ADDR, sta->sta->addr, 6);
	blob_put_int8(&buf, APMSG_STA_CONNECTED, !!sta->connected);
	blob_put_int32(&buf, APMSG_STA_SIGNAL, sta->signal);
	blob_put_int32(&buf, APMSG_STA_SEEN, seen);
	blob_put_int32(&buf, APMSG_STA_LAST_CONNECTED, last_connected);
	blob_put_int32(&buf, APMSG_STA_TIMEOUT, config.local_sta_timeout - seen);
	/* Anyone can associate with the address of a station, so leave the time out
	 * until the key handshake is through: another host may remove the station
	 * on it (moved_sta_timeout) */
	if (sta->connected == STA_CONNECTED && sta->authorized && sta->connected_since) {
		uint64_t connected_time = current_time - sta->connected_since;

		blob_put_int32(&buf, APMSG_STA_CONNECTED_TIME,
			       connected_time < INT32_MAX ? connected_time : INT32_MAX);
	}
	if (sta->connected == STA_CONNECTED)
		blob_put_int8(&buf, APMSG_STA_BSS_TRANSITION, sta->bss_transition);
	blob_nest_end(&buf, c);
}

/* Open a node in the message, up to its stations */
static void usteer_send_node_start(struct usteer_node *node, void **c, void **s)
{
	void *r;

	*c = blob_nest_start(&buf, 0);

	blob_put_string(&buf, APMSG_NODE_NAME, usteer_node_name(node));
	blob_put_string(&buf, APMSG_NODE_SSID, node->ssid);
	blob_put_int32(&buf, APMSG_NODE_FREQ, node->freq);
	blob_put_int32(&buf, APMSG_NODE_NOISE, node->noise);
	blob_put_int32(&buf, APMSG_NODE_LOAD, node->load);
	blob_put_int32(&buf, APMSG_NODE_N_ASSOC, node->n_assoc);
	blob_put_int32(&buf, APMSG_NODE_MAX_ASSOC, node->max_assoc);
	blob_put_int32(&buf, APMSG_NODE_OP_CLASS, node->op_class);
	blob_put_int32(&buf, APMSG_NODE_CHANNEL, node->channel);
	blob_put(&buf, APMSG_NODE_BSSID, node->bssid, sizeof(node->bssid));
	if (node->rrm_nr) {
		r = blob_nest_start(&buf, APMSG_NODE_RRM_NR);
		blobmsg_add_field(&buf, BLOBMSG_TYPE_ARRAY, "",
				  blobmsg_data(node->rrm_nr),
				  blobmsg_data_len(node->rrm_nr));
		blob_nest_end(&buf, r);
	}

	if (node->node_info)
		blob_put(&buf, APMSG_NODE_NODE_INFO,
			 blob_data(node->node_info),
			 blob_len(node->node_info));

	*s = blob_nest_start(&buf, APMSG_NODE_STATIONS);
}

static void usteer_send_node_end(void *c, void *s)
{
	blob_nest_end(&buf, s);
	blob_nest_end(&buf, c);
}

static void
usteer_check_timeout(void)
{
	struct usteer_remote_node *node, *tmp;
	struct usteer_remote_host *host, *htmp;
	int timeout = config.remote_node_timeout;

	list_for_each_entry_safe(node, tmp, &remote_nodes, list) {
		if (config.local_mode || node->check++ > timeout)
			remote_node_free(node);
	}

	/* A host may have no nodes, and still want to know of the others */
	avl_for_each_element_safe(&remote_hosts, host, avl, htmp) {
		if ((config.local_mode || host->check++ > timeout) &&
		    list_empty(&host->nodes))
			remote_host_free(host);
	}
}

static void *
usteer_update_init(void)
{
	blob_buf_init(&buf, 0);
	blob_put_int32(&buf, APMSG_ID, local_id);
	blob_put_int32(&buf, APMSG_SEQ, ++msg_seq);
	if (host_info_blob)
		blob_put(&buf, APMSG_HOST_INFO,
			 blob_data(host_info_blob),
			 blob_len(host_info_blob));
	if (!config.ipv6 && interface_addr_missing())
		blob_put_int8(&buf, APMSG_BROADCAST, 1);

	return blob_nest_start(&buf, APMSG_NODES);
}

static void
usteer_update_send(void *c)
{
	blob_nest_end(&buf, c);

	if (config.host_list)
		interface_send_msg_hosts(buf.head);
	else
		interface_send_msg_known(buf.head);
}

/*
 * Tell the network that this host is there: a message without nodes, the one
 * thing that goes out as a broadcast. The hosts that get it send their
 * updates to this one from then on, and that is how it finds them in turn.
 * After that the updates keep them known to each other. It goes out again
 * for the hosts that lost sight of this one.
 */
static void
usteer_send_hello(void)
{
	void *c;

	if (hello_wait) {
		hello_wait--;
		return;
	}

	hello_wait = APMSG_HELLO_TURN - 1;

	c = usteer_update_init();
	blob_nest_end(&buf, c);
	interface_send_msg_all(buf.head);
}

void
usteer_send_sta_update(struct sta_info *si)
{
	void *c, *n, *s;

	if (config.local_mode)
		return;

	c = usteer_update_init();
	usteer_send_node_start(si->node, &n, &s);
	usteer_send_sta_info(si);
	usteer_send_node_end(n, s);
	usteer_update_send(c);
}

/*
 * Whether a station goes in this update. A connected one always does. What
 * the other hosts have of one that is not connected holds until the node
 * hears the station again: they keep its entry, with the time it was heard
 * and the time it runs out. So it goes out with the updates that follow the
 * node hearing it, or losing it, and after that only takes its turn, for
 * the hosts that missed those or have just started.
 */
static bool
usteer_sta_info_update_due(struct sta_info *si)
{
	uint64_t recent = (uint64_t) APMSG_STA_REPEAT * config.remote_update_interval;

	if (si->connected != STA_NOT_CONNECTED)
		return true;

	if (current_time - si->seen < recent ||
	    current_time - si->last_connected < recent)
		return true;

	return !((si->sta->addr[5] + update_count) % APMSG_STA_TURN);
}

/* The length of the message as it stands, were it closed now */
static unsigned int
usteer_update_len(void)
{
	return (char *) blob_next(buf.head) - (char *) buf.buf;
}

/* The longest message that leaves every interface in one IP packet */
static unsigned int
usteer_update_max_len(void)
{
	struct interface *iface;
	struct ifreq ifr;
	int mtu = 0;

	vlist_for_each_element(&interfaces, iface, node) {
		memset(&ifr, 0, sizeof(ifr));
		snprintf(ifr.ifr_name, sizeof(ifr.ifr_name), "%s", interface_name(iface));
		if (ioctl(remote_fd.fd, SIOCGIFMTU, &ifr) < 0)
			continue;

		if (!mtu || ifr.ifr_mtu < mtu)
			mtu = ifr.ifr_mtu;
	}

	if (!mtu)
		mtu = 1500;

	/* The least a host has to take, and the most an IP packet holds */
	if (mtu < (config.ipv6 ? 1280 : 576))
		mtu = config.ipv6 ? 1280 : 576;
	if (mtu > 0xffff)
		mtu = 0xffff;

	return mtu - (config.ipv6 ? APMSG_V6_OVERHEAD : APMSG_V4_OVERHEAD);
}

/*
 * Send the local nodes with their stations. A message that grows beyond the
 * MTU leaves as IP fragments, and beyond what UDP takes it does not leave at
 * all.
 * So what does not fit goes in a message of its own. A node that is split
 * comes again in each of them: the other hosts take what a message says of a
 * node as it is, and only add its stations to the ones they know.
 */
static void
usteer_send_update(void)
{
	unsigned int max_len = usteer_update_max_len();
	struct usteer_node *node;
	struct sta_info *sta;
	int n_nodes = 0;
	void *c, *n, *s;

	update_count++;
	c = usteer_update_init();
	for_each_local_node(node) {
		sta = list_first_entry(&node->sta_info, struct sta_info, node_list);

		while (1) {
			unsigned int node_len = blob_raw_len(buf.head);
			int n_sta = 0;

			usteer_send_node_start(node, &n, &s);
			for (; &sta->node_list != &node->sta_info;
			     sta = list_entry(sta->node_list.next, struct sta_info, node_list)) {
				unsigned int sta_len = blob_raw_len(buf.head);

				if (!usteer_sta_info_update_due(sta))
					continue;

				usteer_send_sta_info(sta);

				/* No room for it: take it back. A message
				 * holds one station at least. */
				if (usteer_update_len() > max_len && (n_nodes || n_sta)) {
					blob_set_raw_len(buf.head, sta_len);
					break;
				}

				n_sta++;
			}
			usteer_send_node_end(n, s);

			if (&sta->node_list == &node->sta_info &&
			    (usteer_update_len() <= max_len || !n_nodes)) {
				n_nodes++;
				break;
			}

			/* The message is full. Leave the node to the next one
			 * if none of its stations got in. */
			if (!n_sta)
				blob_set_raw_len(buf.head, node_len);

			usteer_update_send(c);
			c = usteer_update_init();
			n_nodes = 0;
		}
	}
	usteer_update_send(c);
}

static void
usteer_send_update_timer(struct uloop_timeout *t)
{
	usteer_update_time();
	uloop_timeout_set(t, config.remote_update_interval);

	if (!config.local_mode) {
		if (!config.host_list)
			usteer_send_hello();

		/* A host without nodes has to keep the others aware of it */
		if (config.host_list ?
		    !avl_is_empty(&local_nodes) || host_info_blob :
		    !avl_is_empty(&remote_hosts))
			usteer_send_update();
	}

	usteer_check_timeout();
}

static int
usteer_init_local_id(void)
{
	FILE *f;

	f = fopen("/dev/urandom", "r");
	if (!f) {
		perror("fopen(/dev/urandom)");
		return -1;
	}

	if (fread(&local_id, sizeof(local_id), 1, f) < 1) {
		fclose(f);
		return -1;
	}

	fclose(f);
	return 0;
}

static int usteer_create_v4_socket() {
	int yes = 1;
	int fd;

	fd = usock(USOCK_UDP | USOCK_SERVER | USOCK_NONBLOCK |
		   USOCK_NUMERIC | USOCK_IPV4ONLY,
		   "0.0.0.0", APMGR_PORT_STR);
	if (fd < 0) {
		perror("usock");
		return - 1;
	}

	if (setsockopt(fd, IPPROTO_IP, IP_PKTINFO, &yes, sizeof(yes)) < 0)
		perror("setsockopt(IP_PKTINFO)");

	if (setsockopt(fd, SOL_SOCKET, SO_BROADCAST, &yes, sizeof(yes)) < 0)
		perror("setsockopt(SO_BROADCAST)");

	return fd;
}


static int usteer_create_v6_socket() {
	struct interface *iface;
	struct ipv6_mreq group;
	int yes = 1;
	int fd;

	fd = usock(USOCK_UDP | USOCK_SERVER | USOCK_NONBLOCK |
		   USOCK_NUMERIC | USOCK_IPV6ONLY,
		   "::", APMGR_PORT_STR);
	if (fd < 0) {
		perror("usock");
		return fd;
	}

	if (!inet_pton(AF_INET6, APMGR_V6_MCAST_GROUP, &group.ipv6mr_multiaddr.s6_addr))
		perror("inet_pton(AF_INET6)");

	/* Membership has to be added for every interface we listen on. */
	vlist_for_each_element(&interfaces, iface, node) {
		group.ipv6mr_interface = iface->ifindex;
		if(setsockopt(fd, IPPROTO_IPV6, IPV6_ADD_MEMBERSHIP, (char *)&group, sizeof group) < 0)
			perror("setsockopt(IPV6_ADD_MEMBERSHIP)");
	}

	if (setsockopt(fd, IPPROTO_IPV6, IPV6_RECVPKTINFO, &yes, sizeof(yes)) < 0)
		perror("setsockopt(IPV6_RECVPKTINFO)");

	if (setsockopt(fd, SOL_SOCKET, SO_BROADCAST, &yes, sizeof(yes)) < 0)
		perror("setsockopt(SO_BROADCAST)");

	return fd;
}

static void usteer_reload_timer(struct uloop_timeout *t) {
	/* Remove uloop descriptor */
	if (remote_fd.fd && remote_fd.registered) {
		uloop_fd_delete(&remote_fd);
		close(remote_fd.fd);
	}

	if (config.ipv6) {
		remote_fd.fd = usteer_create_v6_socket();
		remote_fd.cb = interface_recv_v6;
	} else {
		remote_fd.fd = usteer_create_v4_socket();
		remote_fd.cb = interface_recv_v4;
	}

	if (remote_fd.fd < 0)
		return;

	uloop_fd_add(&remote_fd, ULOOP_READ);

	/* The interfaces may be others now */
	hello_wait = 0;
}

int usteer_interface_init(void)
{
	/* One id for as long as usteer runs. With a new one the other hosts
	 * take this host for another one, next to the one they know, until
	 * that times out. */
	if (!local_id && usteer_init_local_id())
		return -1;

	remote_timer.cb = usteer_send_update_timer;
	remote_timer.cb(&remote_timer);

	reload_timer.cb = usteer_reload_timer;
	reload_timer.cb(&reload_timer);

	return 0;
}
