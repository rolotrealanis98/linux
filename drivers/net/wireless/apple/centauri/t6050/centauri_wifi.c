// SPDX-License-Identifier: GPL-2.0-only

#include <linux/bitfield.h>
#include <linux/debugfs.h>
#include <linux/etherdevice.h>
#include <linux/ethtool.h>
#include <linux/hex.h>
#include <linux/ieee80211.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/rtnetlink.h>
#include <linux/seq_file.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>
#include <net/cfg80211.h>
#include <net/genetlink.h>
#include <net/ndisc.h>
#include <net/neighbour.h>
#include <net/regulatory.h>
#include <net/sock.h>
#include "centauri_t6050.h"
#include "centauri_awdl.h"

#define CR_BASE 0x100000
#define TR_BASE 0x400000
#define RING_SPAN 0x20000
#define TX_BUFFER 0x600000
#define BUFFER_SIZE 2048
#define REPLY_SIZE (BUFFER_SIZE - 24)
/* The band plan: 2.4 GHz 1-14, 5 GHz 36-64, 100-144 and 149-177, 6 GHz 1-233. */
#define CEN_CHANNELS (14 + 28 + 59)

#define DATA_RX_BUFFER SZ_16M
#define DATA_TX_BUFFER (SZ_16M + SZ_8M)
#define DATA_RX_SLOTS 2048
#define DATA_TX_SLOTS 2048
/*
 * Frames waiting for a ring slot, and frames the firmware holds until it
 * reports them sent. Both queues are first-in first-out and shared by every
 * flow, so what does not fit waits in the qdisc instead, where it is
 * scheduled per flow. 512 frames are about 25 ms at ~240 Mbit/s; the ring
 * itself holds 2047 (about 100 ms).
 */
#define DATA_TX_QUEUE_LIMIT 128
#define DATA_TX_INFLIGHT_MAX 512
/*
 * TCP sizes its bursts, its small-queue budget and (BBR) the extra
 * congestion window it allows for them at 1 ms of its pacing rate (shift
 * 10). Aggregation on a shared Wi-Fi channel wants more: mac80211 sets 8 ms
 * (shift 7) on every socket it transmits for, and so does this driver.
 */
#define DATA_TX_PACING_SHIFT 7
/*
 * The MSI vectors data_ring_open() gives the data rings: TX ring 25 and its
 * completion ring 76 signal on one, the RX rings 12, 14 and 15 on the other.
 */
#define DATA_TX_VECTOR 3
#define DATA_RX_VECTOR 8

static_assert(DATA_TX_BUFFER >=
	      CEN_ALPHA_SCRATCH_OFFSET + CEN_ALPHA_SCRATCH_SIZE);
static_assert(DATA_RX_BUFFER >=
	      CEN_ALPHA_SCRATCH_OFFSET + CEN_ALPHA_SCRATCH_SIZE);
static_assert(DATA_RX_BUFFER + DATA_RX_SLOTS * 4096 <= DATA_TX_BUFFER);
static_assert(DATA_TX_BUFFER + DATA_TX_SLOTS * BUFFER_SIZE <=
	      CEN_ALPHA_WINDOW_SIZE);

static bool host_setup = true;
module_param(host_setup, bool, 0644);
MODULE_PARM_DESC(host_setup,
		 "Before a join, tell the firmware the host is awake (command 6) and apply the reference TX defaults (commands 43 and 52); 1 = on (default)");

/* A command reply is separate from the uncorrelated disconnect event. */
struct centauri_wifi_disconnect_receipt {
	bool seen, stopping_skip, submitted, replied, waited;
	u16 status;
	u32 reply_command;
	int command_error, error;
};

/*
 * One data direction's frames since start, for the power save guard. A window
 * counted under another ps_gen (gen) starts over.
 */
struct centauri_wifi_ps_window {
	unsigned long start;
	unsigned int frames, gen;
};

/*
 * ACI probe (AirDrop research, contrib/omarchy-mac/airdrop): a root-only
 * debugfs file that sends one firmware command on interface 1 (AWDL),
 * 2 (NAN) or 4 (soft AP), or a read-only query on interface 0, and returns
 * the reply.
 * Off by default; root can switch it on at run time through
 * /sys/module/apple_centauri_t6050/parameters/aci_debug.
 */
static bool aci_debug;
module_param(aci_debug, bool, 0644);
MODULE_PARM_DESC(aci_debug,
		 "Allow the debugfs aci firmware command probe (AWDL/NAN/AP interfaces) and log events to aci_events; 0 = off (default)");

/*
 * aci_debug, airdrop-9 experiment 1 arm E: before the probe configures
 * interface 1, open an RX completion ring bound to it, as macOS does for
 * every interface at power-on (AppleWLANDataRxSubmissionQueue::
 * attachCompletionRings; the ring-open trailer's second byte is the
 * interface's hardware index, 1 for AWDL). It shares the RX free-buffer
 * ring 12 with the station. Its frames are counted, the first ones logged,
 * and the buffers given back; nothing goes up the stack.
 */
static bool awdl_rx_ring;
module_param(awdl_rx_ring, bool, 0644);
MODULE_PARM_DESC(awdl_rx_ring,
		 "aci_debug only: open an RX completion ring for the AWDL interface before the probe configures it; 0 = off (default)");
#define AWDL_RX_CR 18
#define AWDL_RX_VECTOR 210
#define AWDL_RX_OFFSET 0x260000
#define AWDL_RX_BIT 6

/*
 * awdl: AWDL (AirDrop's radio link) as the network device awdl0.
 *   0  off (default): no AWDL; the control API refuses every command.
 *   1  (or more) on: the generic netlink family "centauri_awdl" starts and
 *      stops it (root); awdl0 exists while it runs. It receives (the RX
 *      completion ring bound to interface 1), sends multicast (AWDL's own
 *      TX completion ring and multicast TX ring, macOS's attachMCIPCRing)
 *      and unicast (the first frame to a peer opens a firmware link to it,
 *      AwdlOpenLink, then a TX ring bound to the peer's address).
 * With aci_debug the ACI probe can drive it as before (configure creates
 * awdl0, start puts the carrier on, stop removes it). The old levels 2 and
 * 3 mean 1.
 */
static int awdl;
module_param(awdl, int, 0644);
MODULE_PARM_DESC(awdl,
		 "AWDL (AirDrop) as awdl0, driven by the centauri_awdl generic netlink family: 0 = off (default), 1 = on");
#define AWDL_RX 1
#define AWDL_TX_MC 1
#define AWDL_TX_UC 1
/*
 * awdl_sync (awdl only): 1 (default) = join the peers' AWDL tree as macOS's
 * host election does (see centauri_awdl.h): once AWDL runs, the parent is
 * the tree's master when it is heard, else the peer closest to it; the
 * firmware is told to follow it (0xfe00 + 0xff05) and told again when the
 * parent or master changes, or when the AW events still do not name that
 * master after AWDL_SYNC_RETRY. Without it Apple peers do not take our
 * unicast (airdrop-11). 0 = off: the firmware elects by itself, and with
 * its default metric it stays its own master.
 */
static int awdl_sync = 1;
module_param(awdl_sync, int, 0644);
MODULE_PARM_DESC(awdl_sync,
		 "awdl only: 1 = follow the peers' AWDL tree (host election, as macOS; default); 0 = off");
/*
 * awdl_neigh (awdl only): 1 (default) = keep a permanent IPv6 neighbour on
 * awdl0 for every peer heard in the last AWDL_NEIGH_AGE, at its link-local
 * address fe80::<EUI-64 of its MAC>, as macOS installs a static route and a
 * permanent NDP entry for each AWDL peer. Apple peers do not answer our
 * neighbour solicitations on AWDL (airdrop-13); without the entry nothing
 * reaches them. 0 = off (userspace keeps them).
 */
static bool awdl_neigh = true;
module_param(awdl_neigh, bool, 0644);
MODULE_PARM_DESC(awdl_neigh,
		 "awdl only: 1 = permanent IPv6 neighbours on awdl0 for the AWDL peers heard (as macOS; default); 0 = off");
#define AWDL_NEIGH_AGE (120 * HZ)
#define AWDL_NEIGHS 16
static uint awdl_self_metric = 65;
module_param(awdl_self_metric, uint, 0644);
MODULE_PARM_DESC(awdl_self_metric,
		 "awdl_sync: our own election metric (macOS's default: 65)");
/*
 * awdl_seq: the AWDL channel sequence (centauri_awdl.h, airdrop-19).
 * 2 (default) = AWDL_SEQ_IDLE, AWDL_SEQ_BUSY while awdl0 moves at least
 * AWDL_SEQ_BUSY_RATE, until AWDL_SEQ_HOLD after it stopped (macOS widens
 * its sequence for a transfer the same way); 1 = AWDL_SEQ_IDLE only;
 * 3 = AWDL_SEQ_BUSY only (tests); 0 = channel 6 only (the firmware's
 * default sequence at start, as before). Other values act as 2. A change
 * applies at once while AWDL runs; the social channel map our frames
 * carry follows at the next start.
 */
static int awdl_seq = 2;
module_param(awdl_seq, int, 0644);
MODULE_PARM_DESC(awdl_seq,
		 "awdl only: AWDL channel sequence: 2 = 6 + 149/80 MHz, widened to 149 while data moves (default); 1 = 6 + 149 only; 3 = widened only; 0 = channel 6 only (the firmware's default)");
/*
 * AirPlay sink (airplay-21; the control API's SET_ROLE / START with
 * AIRPLAY): awdl_airplay_dps is what the data path state's flags get on
 * top of AWDL_DPS_FLAGS while it is on (centauri_awdl.h; read at each
 * SET_ROLE). awdl_follow: 1 (default) = while it is on, run the channel
 * sequence of the peer that sends to us (awdl_follow_slots()), as a macOS
 * sink follows its source, unless awdl_airplay_dps asks the source to
 * follow ours (AWDL_DPS_FOLLOW_ME); 2 = whether AirPlay is on or not
 * (tests); 0 = never. awdl_follow_relink: also give the firmware the
 * peer's new sequence (AwdlOpenLink again) when it changes while followed.
 */
static uint awdl_airplay_dps = AWDL_DPS_AIRPLAY_SINK | AWDL_DPS_AIRPLAY_SOLO;
module_param(awdl_airplay_dps, uint, 0644);
MODULE_PARM_DESC(awdl_airplay_dps,
		 "AWDL AirPlay sink: data path state flags added while AirPlay is on (default 0x0440: sink, solo mode; 0x0080 asks the source to follow our sequence)");
static int awdl_follow = 1;
module_param(awdl_follow, int, 0644);
MODULE_PARM_DESC(awdl_follow,
		 "AWDL: 1 = while AirPlay is on, run the channel sequence of the peer sending to us (default); 2 = always; 0 = never");
static bool awdl_follow_relink;
module_param(awdl_follow_relink, bool, 0644);
MODULE_PARM_DESC(awdl_follow_relink,
		 "AWDL: give the firmware a followed peer's new channel sequence (AwdlOpenLink again); 0 = off (default)");
/* A peer is followed while heard and for this long after its last unicast */
#define AWDL_FOLLOW_HEARD (3 * HZ)
#define AWDL_FOLLOW_RX (30 * HZ)
#define AWDL_SEQ_BUSY_RATE 1000000
#define AWDL_SEQ_HOLD (3 * HZ)
#define AWDL_SEQ_PERIOD (HZ / 2)
#define AWDL_SEQ_RETRY (10 * HZ)
#define AWDL_SEQ_TRIES 3
/*
 * Variants of the peer link, for A/B on the attended boot (all 0 = as
 * airdrop-10). awdl_link_dps: add macOS's 0xff0c data path state TLV to
 * AwdlOpenLink (what macOS sends for an HE peer). awdl_link_swap: swap
 * payload bytes 8 and 9 (duplicate and step count of the channel
 * sequence; their order is inferred). awdl_ring_ac: the access category
 * a peer's TX ring is bound to (0 BE, 1 BK, 2 VI, 3 VO; TID 0, 2, 4, 6);
 * the multicast ring is VO.
 */
static bool awdl_link_dps;
module_param(awdl_link_dps, bool, 0644);
MODULE_PARM_DESC(awdl_link_dps,
		 "awdl >= 3: add the 0xff0c data path state TLV to AwdlOpenLink, as macOS for an HE peer; 0 = off (default)");
static bool awdl_link_swap;
module_param(awdl_link_swap, bool, 0644);
MODULE_PARM_DESC(awdl_link_swap,
		 "awdl >= 3: swap the duplicate and step counts in AwdlOpenLink's channel sequence; 0 = off (default)");
static int awdl_ring_ac;
module_param(awdl_ring_ac, int, 0644);
MODULE_PARM_DESC(awdl_ring_ac,
		 "awdl >= 3: access category of a peer's TX ring: 0 = BE (default), 1 = BK, 2 = VI, 3 = VO");
#define AWDL_SYNC_FIRST (HZ / 2)
#define AWDL_SYNC_PERIOD (HZ / 2)
#define AWDL_SYNC_FRESH HZ
#define AWDL_SYNC_KEEP (10 * HZ)
#define AWDL_SYNC_AGE (HZ / 4)
#define AWDL_SYNC_GAP (2 * HZ)
#define AWDL_SYNC_RETRY (5 * HZ)
/*
 * The same choice is programmed at most this often in a row while the
 * firmware follows another tree (it keeps to a master it hears better: a
 * weak one with a higher metric is refused), then once a minute, until it
 * is seen in ours.
 */
#define AWDL_SYNC_TRIES 4
#define AWDL_SYNC_SLOW (60 * HZ)
/*
 * AWDL's TX completion ring: the data-tx pool's next ring after the
 * station's 76, bound to interface 1. Its interrupt is the station's TX
 * vector (macOS gives it its own MSI; Linux polls both from rx_napi).
 */
#define AWDL_TX_CR 77
#define AWDL_TX_CR_VECTOR 193
#define AWDL_TX_CR_OFFSET 0x280000
#define AWDL_TX_CR_BIT 7
/*
 * AWDL's TX transfer rings, from the data-tx pool after the station's 25:
 * 26 is the multicast ring, 27-33 one per peer (macOS opens one per peer
 * and access category; these carry everything as best effort). Each has
 * the station's 2048 descriptors but only AWDL_TR_BUFFERS buffers: a slot
 * uses buffer slot % AWDL_TR_BUFFERS, and at most that many are in flight.
 */
#define AWDL_TR_FIRST 26
#define AWDL_TR_COUNT 8
#define AWDL_TR_MC 0
#define AWDL_TR_SLOTS DATA_TX_SLOTS
#define AWDL_TR_BUFFERS 256
#define AWDL_TR_OFFSET 0x560000
#define AWDL_TR_SPAN 0x10000
#define AWDL_TR_BIT(i) (8 + (i))
/* Failed AWDL TX completions logged whole, per awdl0 */
#define AWDL_TX_FAILED_LOG 16
/* A full ring that completes nothing for this long drops instead of waiting */
#define AWDL_TX_STALL (2 * HZ)
#define AWDL_TX_BUFFER (DATA_TX_BUFFER + DATA_TX_SLOTS * BUFFER_SIZE)
static_assert(AWDL_TX_CR_OFFSET >= AWDL_RX_OFFSET + DATA_RX_SLOTS * 32);
static_assert(AWDL_TX_CR_OFFSET + DATA_TX_SLOTS * 32 <= TR_BASE);
static_assert(AWDL_TR_OFFSET >= 0x540000 + DATA_TX_SLOTS * 32);
static_assert(AWDL_TR_OFFSET + AWDL_TR_COUNT * AWDL_TR_SPAN <= TX_BUFFER);
static_assert(AWDL_TR_SLOTS * 32 <= AWDL_TR_SPAN);
static_assert(AWDL_TX_BUFFER + AWDL_TR_COUNT * AWDL_TR_BUFFERS * BUFFER_SIZE <=
	      CEN_ALPHA_WINDOW_SIZE);
static_assert(AWDL_TR_BIT(AWDL_TR_COUNT - 1) < 32);

/*
 * A peer seen in AWDL action frames on the management ring (wifi->lock): the
 * air TLVs an AwdlOpenLink to it carries.
 */
#define AWDL_PEERS 8
struct awdl_peer {
	u8 mac[ETH_ALEN];
	unsigned long seen;
	u32 frames;
	s8 rssi;
	u8 seq_len;
	bool has_edr, has_vht;
	u8 seq[AWDL_SEQUENCE_MAX];
	u8 edr[AWDL_EDR_SIZE];
	u8 vht[AWDL_VHT_IE_SIZE];
	/* The last frame with sync parameters, and when it came */
	struct awdl_sync_info sync;
	unsigned long sync_seen;
	/* Air TLV types seen (bit n: type n < 32) */
	u32 tlv_types;
	/* Its data path state flags (air TLV 0x0c), when it sent them */
	bool has_dps;
	u16 dps_flags;
};

/*
 * A firmware link to a peer, for unicast TX ring i (1-7). Under data_tx_lock;
 * awdl_work moves it on. NEED: a frame or debugfs asked for it; OPENING:
 * AwdlOpenLink sent; UP: the firmware reported it open (or said nothing for
 * AWDL_LINK_WAIT); READY: the peer's TX ring is open; FAILED: refused, again
 * after AWDL_LINK_RETRY; CLOSE: idle for AWDL_LINK_IDLE, or debugfs asked to
 * close it (its ring stays bound; frames meanwhile open it again); RECYCLE:
 * its ring is taken from the peer in @old (link closed, ring closed) for the
 * peer in @mac (zero: debugfs "free", the ring is only freed).
 */
enum { AWDL_LINK_NONE, AWDL_LINK_NEED, AWDL_LINK_OPENING, AWDL_LINK_UP,
       AWDL_LINK_READY, AWDL_LINK_FAILED, AWDL_LINK_CLOSE, AWDL_LINK_RECYCLE };
#define AWDL_LINK_PENDING 32
#define AWDL_LINK_WAIT (2 * HZ)
#define AWDL_LINK_RETRY (10 * HZ)
/*
 * Idle links are closed (AwdlCloseLink; the ring stays bound to the peer and
 * the next frame opens the link again), in step with the peer. macOS drops
 * a peer from its firmware's peer cache 3-4.5 s after it last sent to it
 * (the Studio's "deletePeerFromFWCache", 37 cases in airdrop-17), and adds
 * it again, with sequence numbers starting over, when it sends again. Each
 * firmware keeps its receive state for a peer in that entry:
 * - Ours kept across the peer's fresh entry drops the peer's unicast (still
 *   acknowledged) until its sequence numbers pass the old ones: minutes
 *   when only retries come (airdrop-17: SYNs and pings lost after a
 *   cancelled AirDrop while multicast arrived; a close made them arrive).
 * - Ours made fresh while the peer keeps its entry makes the peer drop ours
 *   the same way, for as long as the peer keeps sending.
 * So ours closes only once the peer has surely dropped its entry: nothing
 * from it for AWDL_LINK_RX_IDLE (more than its 4.5 s), and nothing to it for
 * AWDL_LINK_IDLE, as macOS's own rule.
 */
#define AWDL_LINK_IDLE (3 * HZ)
#define AWDL_LINK_RX_IDLE (6 * HZ)
/*
 * A peer's ring is taken for another peer only after it carried nothing for
 * this long and has no frame in flight. Apple peers take a new AWDL address
 * each time their AWDL starts (the Studio: every few minutes, airdrop-13),
 * and each address bound one of the 7 rings until the N1 restarted.
 */
#define AWDL_RING_IDLE (30 * HZ)
struct awdl_link {
	u8 state;
	u8 mac[ETH_ALEN];
	u8 old[ETH_ALEN];
	unsigned long at;
	/* Frames waiting for the link */
	struct sk_buff_head pending;
};

/* One AWDL TX transfer ring. Under data_tx_lock. */
struct awdl_tr {
	/* The peer it is bound to (ff:ff:ff:ff:ff:ff: multicast). */
	u8 mac[ETH_ALEN];
	u16 sequence;
	bool busy[AWDL_TR_BUFFERS];
	u16 length[AWDL_TR_BUFFERS];
	u32 submitted, completed, failed, dropped;
	/* The last frame posted, or the open */
	unsigned long used;
	/* Found full by awdl_xmit() since (0: not full), for its stall bound */
	unsigned long full_at;
};

/*
 * The ACI header: interface index at 0x0d (macOS 27.3 WLANACIAdapter: station 0, AWDL 1, NAN 2,
 * hotspot/soft AP 4 in ACIHotspotAdapter).
 */
#define ACI_HDR_IFIDX 0x0d
#define ACI_IF_STATION 0
#define ACI_IF_MAX 2
#define ACI_IF_AP 4
#define ACI_EVENT_LOG 32
#define ACI_EVENT_BYTES 64

struct aci_event_record {
	u32 id;
	u16 status, size;
	u8 header[24];
	u8 data[ACI_EVENT_BYTES];
};

/*
 * aci_debug: management-ring packets that name another interface (AWDL, NAN, AP
 * action frames from peers). After the 24-byte header come 0x60 bytes of RX
 * metadata, then the 802.11 frame.
 */
#define ACI_FRAME_LOG 64
#define ACI_FRAME_BYTES (0x60 + 96)

struct aci_frame_record {
	u16 size;
	u8 header[24];
	u8 data[ACI_FRAME_BYTES];
};

struct centauri_t6050_wifi {
	struct centauri_t6050 *control;
	struct cen_alpha_resources a;
	struct wiphy *wiphy;
	struct wireless_dev wdev;
	struct net_device *netdev;
	struct work_struct scan_work;
	struct work_struct connect_work;
	struct work_struct link_work;
	bool irq_ready;
	struct cfg80211_scan_request *scan_request;
	/* Serializes firmware commands and the control and event rings. */
	struct mutex lock;

	u16 main_head, command_head, sequence;
	u32 rx_seen[5];
	u16 rx_next[5], rx_head[5];
	u16 reply_sequence, reply_status, reply_capture;
	u32 reply_command, channels_seen, scans_done, beacons_seen;
	bool reply_valid, registered, configured;
	u8 *reply_buffer;
	size_t reply_capacity, reply_size;
	bool stopping, command_failed, stage_fault_logged;
	bool tx_paused, transport_paused, host_sleep_sent, transport_sleep_sent;
	bool regulatory_deferred;
	u8 country_deferred[3];
	bool host_events_fallback_logged;
	bool scan_abort, connect_abort;
	u8 scan_sequence;
	bool connecting, connected, connect_event, disconnect_event;
	bool disconnect_pending, connect_open;
	/* PM callbacks and the normal disconnect producer serialize on lock. */
	bool pm_prepared, pm_wowlan_armed;
	struct centauri_wifi_disconnect_receipt pm_disconnect;
	u16 connect_status, scan_status, disconnect_status;
	struct ieee80211_channel *connect_channel;
	u8 bssid[ETH_ALEN], connect_payload[1024], request_ie[256];
	u8 ssid[IEEE80211_MAX_SSID_LEN];
	size_t connect_size, request_ie_size, ssid_len;
	/*
	 * The data rings run outside wifi->lock, so that a frame never waits
	 * for a firmware command: frames go out from net_transmit() and come
	 * in from rx_napi, whose poll also takes the TX completions.
	 *
	 * Lock order: wifi->lock, then data_tx_lock or data_rx_lock. The two
	 * data locks never nest, and wifi->lock is never taken under either.
	 * data_tx_queue.lock nests inside data_tx_lock, which nests inside the
	 * stack's TX queue lock (net_transmit()). Hard interrupts take
	 * none of them; process context takes the data locks with bottom
	 * halves off.
	 *
	 * data_rx_lock: RX post ring 12, RX completion ring 15 and data_rx_*.
	 * data_tx_lock: TX ring 25, TX completion ring 76, data_tx_queue and
	 * the other data_tx_* fields.
	 */
	spinlock_t data_rx_lock, data_tx_lock;
	/*
	 * Set while no data path may touch the rings (see data_quiesce()).
	 * Written under wifi->lock.
	 */
	bool data_paused;
	/* rx_napi is enabled: the poll owns RX, not the link worker. */
	bool rx_napi_on;
	/*
	 * The Linux interrupts of DATA_TX_VECTOR and DATA_RX_VECTOR, or 0.
	 * Set before irq_ready and not changed after it.
	 */
	int data_irq[2];
	/* Ring 25 or 76 moved and the TX doorbell is still owed. */
	bool data_tx_doorbell;
	u32 data_rx_received, data_rx_reposted, data_rx_bad;
	struct sk_buff_head data_tx_queue;
	u16 data_tx_length[DATA_TX_SLOTS];
	bool data_tx_busy[DATA_TX_SLOTS];
	u32 data_tx_submitted, data_tx_completed, data_tx_failed;
	u32 data_tx_coalesced, data_tx_bad;
	u32 data_tx_capped, data_tx_cap_bypassed;
	unsigned long data_tx_completed_at;
	s8 station_signal;
	bool station_signal_valid;
	unsigned long station_signal_at, connected_at;
	struct net_device_stats station_start;
	u32 data_rings_open;
	bool data_failed;
	/* Sent once per firmware boot, before the first join (host_setup). */
	bool host_awake_sent;
	u8 tx_defaults_applied;
	struct ieee80211_supported_band bands[3];
	struct ieee80211_channel channels[CEN_CHANNELS];
	/* The station's HE and EHT capabilities per band: 2.4, 5 and 6 GHz. */
	struct ieee80211_sband_iftype_data iftype_data[3];
	/* The firmware's own reports, read at bring-up (system commands 19 and 8). */
	u8 hw_channels[REPLY_SIZE], system_caps[REPLY_SIZE];
	struct debugfs_blob_wrapper hw_channels_blob, system_caps_blob;
	/* The last interface status (system command 20), and what it says. */
	u8 link_status[REPLY_SIZE];
	struct debugfs_blob_wrapper link_status_blob;
	struct link_info {
		bool valid;
		u8 phy_mode;
		struct link_channel {
			u8 number, band, width;
		} channel;
		u8 mlo_links;
		struct link_channel mlo_channel[3];
	} link;
	bool link_logged;
	/* The ESS whose 6 GHz BSSes are not reported: see join_avoid_6ghz(). */
	bool avoid_valid;
	u8 avoid_ssid[IEEE80211_MAX_SSID_LEN];
	size_t avoid_ssid_len;
	unsigned long avoid_until;
	/* Drains the data RX ring into GRO and reaps the TX completions. */
	struct napi_struct rx_napi;
	/*
	 * Power save as cfg80211 last set it (command 7), and whether ps_work
	 * holds it off for a burst of traffic. Written under wifi->lock.
	 */
	bool ps_user, ps_suppressed;
	/* ps_note() saw a burst of traffic; ps_worker() takes it. */
	atomic_t ps_burst_requested;
	/*
	 * Changes, under wifi->lock, whenever cfg80211 changes power save or a
	 * connect ends: a hold ps_work started (ps_hold_gen), or frames a
	 * window counted, under another value are stale.
	 */
	unsigned int ps_gen, ps_hold_gen;
	/* Frames seen in the current window, under data_rx_lock and data_tx_lock. */
	struct centauri_wifi_ps_window ps_rx, ps_tx;
	/* The last sample of ps_work and the last time it found traffic. */
	unsigned long ps_frames, ps_sampled_at, ps_busy_at;
	struct delayed_work ps_work;
	/* ACI probe (aci_debug): the interface the next command goes to. */
	u8 command_ifidx;
	/* A command went to interface 1, 2 or 4: events may now be theirs. */
	bool aci_other_if;
	struct aci_event_record aci_events[ACI_EVENT_LOG];
	unsigned int aci_event_count;
	/* The last probe's result, for the next read of debugfs aci. */
	u8 aci_result[8 + REPLY_SIZE];
	size_t aci_result_size;
	struct aci_frame_record aci_frames[ACI_FRAME_LOG];
	unsigned int aci_frame_count;
	/*
	 * aci_debug, AWDL halt study (airdrop-9): when the probe started AWDL,
	 * whether this firmware run's halt was already logged, and the first
	 * data RX completion drain_data_rx() refused (it stops at it).
	 */
	unsigned long aci_awdl_started;
	bool aci_halt_logged;
	u8 data_rx_bad_entry[32];
	u32 data_rx_bad_first_tail;
	u32 awdl_rx_received, awdl_rx_bad;
	/* awdl: AWDL's TX rings (data_tx_lock) and their completion ring. */
	struct awdl_tr awdl_tr[AWDL_TR_COUNT];
	u32 awdl_tx_bad;
	/* Frames completed per firmware TX status; failures logged */
	u32 awdl_tx_status[256];
	u32 awdl_tx_failed_logged;
	/* awdl0's queue waits for a full ring's completions (data_tx_lock) */
	bool awdl_tx_stopped;
	/*
	 * awdl: awdl0. Created and removed under awdl_mutex, which comes
	 * before RTNL and wifi->lock; published under data_rx_lock, which
	 * the RX paths hold while they use it, and changed under wifi->lock
	 * too, so that a holder of either sees it alive.
	 */
	struct mutex awdl_mutex;
	struct net_device *awdl_dev;
	/* The firmware runs AWDL: the probe's start succeeded. wifi->lock. */
	bool awdl_started;
	struct delayed_work awdl_work;
	unsigned long awdl_flags;
	/* Frames for awdl0, under data_rx_lock until it is dropped. */
	struct sk_buff_head awdl_rx_frames;
	/* The last unicast frame from each recent peer (data_rx_lock), for AWDL_LINK_RX_IDLE */
	struct {
		u8 mac[ETH_ALEN];
		unsigned long at;
	} awdl_rx_from[2 * AWDL_PEERS];
	u32 awdl_rx_station_ring, awdl_rx_unframed;
	/* The last AciEventAvailabilityWindow on interface 1 (wifi->lock). */
	u8 awdl_aw[AWDL_AW_SIZE];
	u32 awdl_aw_count;
	/* awdl >= 3: peers (wifi->lock) and links (data_tx_lock) */
	struct awdl_peer awdl_peers[AWDL_PEERS];
	struct awdl_link awdl_link[AWDL_TR_COUNT];
	u32 awdl_link_events;
	/*
	 * awdl_sync (wifi->lock): the parent and master last given to the
	 * firmware, when, how often and with what result; a parent debugfs
	 * forced ("sync MAC"), or zero.
	 */
	u8 awdl_parent[ETH_ALEN], awdl_root[ETH_ALEN], awdl_forced[ETH_ALEN];
	unsigned long awdl_synced_at;
	u32 awdl_sync_count, awdl_sync_tries;
	int awdl_sync_ret;
	/* The last country cfg80211 named (wifi->lock), for the data path state */
	u8 awdl_country[2];
	/*
	 * awdl_seq (wifi->lock): the 0xff04 value AWDL started with (its
	 * sequence replaced at each change), the sequence the firmware runs
	 * (AWDL_SEQ_*), how often it changed, the last result and failure,
	 * and the awdl0 byte count, its time and the end of the busy hold.
	 */
	u8 awdl_sync_value[AWDL_SYNC_COPY];
	bool awdl_seq_ok;
	u8 awdl_ch5;
	u8 awdl_seq_mode;
	/* The slots the firmware runs (awdl_seq_cur) */
	u8 awdl_seq_cur[AWDL_SEQ_SLOTS];
	/*
	 * AirPlay sink (wifi->lock): on, the data path state flags sent, the
	 * template (fe02/fe03's value) AWDL started with, the peer whose
	 * sequence runs (AWDL_SEQ_FOLLOW) and its TLV then.
	 */
	bool awdl_airplay;
	u16 awdl_dps;
	u8 awdl_tpl[AWDL_TEMPLATE_SIZE];
	size_t awdl_tpl_len;
	u8 awdl_follow_mac[ETH_ALEN];
	u8 awdl_follow_seq[AWDL_SEQUENCE_MAX];
	u8 awdl_follow_len;
	u32 awdl_follow_changes;
	u32 awdl_seq_changes, awdl_seq_fails;
	int awdl_seq_ret;
	unsigned long awdl_seq_failed_at, awdl_seq_at, awdl_busy_until;
	u64 awdl_seq_bytes;
	/* awdl_neigh: the peers awdl0 keeps a neighbour for (awdl_mutex) */
	struct {
		u8 mac[ETH_ALEN];
		unsigned long seen;
	} awdl_neigh[AWDL_NEIGHS];
	bool awdl_neigh_failed;
};

/* awdl_flags */
#define AWDL_F_DESTROY 0

static int query_link_status(struct centauri_t6050_wifi *wifi);
static int data_ring_open_client(struct centauri_t6050_wifi *wifi,
				 unsigned int id, const u8 *client);
static void awdl_destroy(struct centauri_t6050_wifi *wifi, bool stop,
			 u8 reason);

static const u32 rx_buffer[5] = { 0, 0, 0x620000, 0x680000, 0x700000 };
static const u16 ring_size[5] = { 0, 64, 192, 96, 192 };
static const struct {
	enum nl80211_band band;
	u8 first, last, step;
} band_plan[] = {
	{ NL80211_BAND_2GHZ, 1, 14, 1 },    { NL80211_BAND_5GHZ, 36, 64, 4 },
	{ NL80211_BAND_5GHZ, 100, 144, 4 }, { NL80211_BAND_5GHZ, 149, 177, 4 },
	{ NL80211_BAND_6GHZ, 1, 233, 4 },
};
static struct ieee80211_rate rates[] = {
	{ .bitrate = 10 },  { .bitrate = 20 },	{ .bitrate = 55 },
	{ .bitrate = 110 }, { .bitrate = 60 },	{ .bitrate = 90 },
	{ .bitrate = 120 }, { .bitrate = 180 }, { .bitrate = 240 },
	{ .bitrate = 360 }, { .bitrate = 480 }, { .bitrate = 540 },
};

static const u32 akm_suites[] = { WLAN_AKM_SUITE_PSK, WLAN_AKM_SUITE_SAE };

static const u32 cipher_suites[] = {
	WLAN_CIPHER_SUITE_CCMP,
	WLAN_CIPHER_SUITE_AES_CMAC,
};

/* The firmware's band numbers: 0 is 2.4 GHz, 1 is 5 GHz, 2 is 6 GHz. */
static int firmware_band(enum nl80211_band band)
{
	switch (band) {
	case NL80211_BAND_2GHZ:
		return 0;
	case NL80211_BAND_5GHZ:
		return 1;
	case NL80211_BAND_6GHZ:
		return 2;
	default:
		return -EOPNOTSUPP;
	}
}

static u16 index_read(struct centauri_t6050_wifi *wifi, unsigned int array,
		      unsigned int index)
{
	return le16_to_cpu(READ_ONCE(*(
		__le16 *)(wifi->a.context + wifi->a.index[array] + 2 * index)));
}

static void index_write(struct centauri_t6050_wifi *wifi, unsigned int array,
			unsigned int index, u16 value)
{
	WRITE_ONCE(
		*(__le16 *)(wifi->a.context + wifi->a.index[array] + 2 * index),
		cpu_to_le16(value));
}

static void completions(struct centauri_t6050_wifi *wifi)
{
	unsigned int vector;

	for (vector = 0; vector <= 4; vector++)
		index_write(wifi, 2, vector, index_read(wifi, 0, vector));
	dma_wmb();
}

/* aci_debug: the host side of a firmware halt after the ACI probe used another interface */
static void aci_halt_log(struct centauri_t6050_wifi *wifi, u32 stage);
#define MAIN_RING_SLOTS 16 /* the context header's main TR size */
static int alpha_message(struct centauri_t6050_wifi *wifi, const void *message,
			 size_t size)
{
	u16 head = wifi->main_head;
	/*
	 * The main transfer ring has MAIN_RING_SLOTS entries. Each message
	 * waits for the firmware to take it, so the ring is empty here and a
	 * slot (and its 512-byte buffer) is free to reuse: past the 15th
	 * message (AWDL's rings) the producer index wraps.
	 */
	u16 slot = head % MAIN_RING_SLOTS, next = (head + 1) % MAIN_RING_SLOTS;
	u8 *descriptor;
	unsigned long deadline = jiffies + msecs_to_jiffies(2000);

	if (size > 512)
		return -ENOSPC;
	if (head >= MAIN_RING_SLOTS - 1 && index_read(wifi, 1, 0) != slot)
		return -EBUSY;
	memcpy(wifi->a.messages + (slot + 1) * 512, message, size);
	descriptor = wifi->a.context + wifi->a.mtr + 16 * slot;
	put_unaligned_le32(1 | (size << 8), descriptor);
	put_unaligned_le64(wifi->a.messages_dma + (slot + 1) * 512,
			   descriptor + 4);
	put_unaligned_le32(slot + 1, descriptor + 12);
	index_write(wifi, 3, 0, next);
	if (head)
		index_write(wifi, 3, 8, next);
	dma_wmb();
	wifi->main_head++;
	writel(1, wifi->a.bar + 0x1004);
	do {
		if (readl(wifi->a.bar + 8) != 2)
			return -EIO;
		if (head + 1 < MAIN_RING_SLOTS ?
			    index_read(wifi, 1, 0) >= head + 1 :
			    index_read(wifi, 1, 0) == next) {
			dma_rmb();
			completions(wifi);
			return 0;
		}
		usleep_range(100, 200);
	} while (time_before(jiffies, deadline));
	return -ETIMEDOUT;
}

static int open_pair(struct centauri_t6050_wifi *wifi, u16 id)
{
	u8 cr[0x2c] = { 2 }, tr[0x34] = { 1 };
	int ret;

	put_unaligned_le32(id | (id << 16), cr + 4);
	put_unaligned_le64(wifi->a.window_dma + CR_BASE + (id - 1) * RING_SPAN,
			   cr + 8);
	put_unaligned_le16(1024, cr + 0x10);
	put_unaligned_le16(0xffff, cr + 0x12);
	ret = alpha_message(wifi, cr, sizeof(cr));
	if (ret)
		return ret;
	put_unaligned_le32(id | (id << 16), tr + 4);
	put_unaligned_le64(wifi->a.window_dma + TR_BASE + (id - 1) * RING_SPAN,
			   tr + 8);
	put_unaligned_le64(~0ULL, tr + 0x10);
	put_unaligned_le16(ring_size[id], tr + 0x18);
	put_unaligned_le16(id, tr + 0x1a);
	put_unaligned_le16(id, tr + 0x1c);
	put_unaligned_le16(0x40, tr + 0x1e);
	put_unaligned_le16(2, tr + 0x24);
	return alpha_message(wifi, tr, sizeof(tr));
}

/* Whether a BSS of this SSID on channel is one of those not reported. */
static bool avoided(struct centauri_t6050_wifi *wifi,
		    const struct ieee80211_channel *channel, const u8 *ssid,
		    size_t ssid_len)
{
	if (!wifi->avoid_valid)
		return false;
	if (time_after(jiffies, wifi->avoid_until)) {
		wifi->avoid_valid = false;
		return false;
	}
	return channel->band == NL80211_BAND_6GHZ &&
	       ssid_len == wifi->avoid_ssid_len &&
	       !memcmp(ssid, wifi->avoid_ssid, ssid_len);
}

/*
 * The skip-th entry of the avoided network's 6 GHz BSSes that may go, and how
 * many there are. An entry may not go when its set holds @keep, or a BSS of
 * @cur_ssid: the network being joined or used, when that is not the avoided
 * one.
 */
struct avoid_find {
	struct centauri_t6050_wifi *wifi;
	const u8 *keep, *cur_ssid;
	size_t cur_ssid_len;
	unsigned int skip, count;
	u8 bssid[ETH_ALEN];
	struct ieee80211_channel *channel;
};

/* Whether @bss is one to keep. Under cfg80211's BSS lock. */
static bool avoid_keep_bss(const struct avoid_find *find,
			   struct cfg80211_bss *bss)
{
	const struct element *ssid;
	bool same;

	if (find->keep && ether_addr_equal(bss->bssid, find->keep))
		return true;
	if (!find->cur_ssid)
		return false;
	rcu_read_lock();
	ssid = ieee80211_bss_get_elem(bss, WLAN_EID_SSID);
	same = ssid && ssid->datalen == find->cur_ssid_len &&
	       !memcmp(ssid->data, find->cur_ssid, find->cur_ssid_len);
	rcu_read_unlock();
	return same;
}

/*
 * Whether @bss's set holds a BSS to keep: the beacon's own BSS and those of
 * its multiple-BSSID element, which cfg80211 unlinks together.
 */
static bool avoid_keep_set(const struct avoid_find *find,
			   struct cfg80211_bss *bss)
{
	struct cfg80211_bss *set = bss->transmitted_bss ?: bss, *member;

	if (avoid_keep_bss(find, set))
		return true;
	list_for_each_entry(member, &set->nontrans_list, nontrans_list)
		if (avoid_keep_bss(find, member))
			return true;
	return false;
}

/* Called for every BSS entry, under cfg80211's BSS lock. */
static void avoid_find_one(struct wiphy *wiphy, struct cfg80211_bss *bss,
			   void *data)
{
	struct avoid_find *find = data;
	const struct element *ssid;
	bool same;

	rcu_read_lock();
	ssid = ieee80211_bss_get_elem(bss, WLAN_EID_SSID);
	same = ssid && avoided(find->wifi, bss->channel, ssid->data,
			       ssid->datalen);
	rcu_read_unlock();
	if (!same || avoid_keep_set(find, bss))
		return;
	if (find->count++ == find->skip) {
		ether_addr_copy(find->bssid, bss->bssid);
		find->channel = bss->channel;
	}
}

/*
 * Unlink the avoided network's 6 GHz BSSes but @keep. cfg80211 keeps the
 * networks one beacon describes, its own and those of its multiple-BSSID
 * element, as one set, and unlinking any of them unlinks the set. So an
 * entry whose set holds @keep, or a BSS of the network being joined or used
 * (unless that is the avoided one), stays, and the others go with their
 * sets. The iterator may not unlink, so each pass looks up one entry and
 * unlinks it; one that cfg80211 does not return or unlink is passed over,
 * with one more walk to find the entry after it. Each entry the first walk
 * found gets one pass.
 *
 * This runs after every 6 GHz beacon while the window is open: one walk of
 * the whole BSS list under cfg80211's BSS lock, with bottom halves off, plus
 * one more walk for each entry it unlinks or passes over.
 */
static void avoid_unlink(struct centauri_t6050_wifi *wifi, const u8 *keep)
{
	struct avoid_find find = { .wifi = wifi, .keep = keep };
	struct cfg80211_bss *bss;
	unsigned int passes, count;

	if ((wifi->connecting || wifi->connected) && wifi->ssid_len &&
	    !(wifi->ssid_len == wifi->avoid_ssid_len &&
	      !memcmp(wifi->ssid, wifi->avoid_ssid, wifi->ssid_len))) {
		find.cur_ssid = wifi->ssid;
		find.cur_ssid_len = wifi->ssid_len;
	}
	cfg80211_bss_iter(wifi->wiphy, NULL, avoid_find_one, &find);
	for (passes = find.count; passes && find.skip < find.count; passes--) {
		count = find.count;
		bss = cfg80211_get_bss(wifi->wiphy, find.channel, find.bssid,
				       wifi->avoid_ssid, wifi->avoid_ssid_len,
				       IEEE80211_BSS_TYPE_ANY,
				       IEEE80211_PRIVACY_ANY);
		if (bss) {
			cfg80211_unlink_bss(wifi->wiphy, bss);
			cfg80211_put_bss(wifi->wiphy, bss);
		}
		find.count = 0;
		cfg80211_bss_iter(wifi->wiphy, NULL, avoid_find_one, &find);
		if (find.count < count)
			continue;
		/* Not unlinked: pass it over and look up the entry after it. */
		find.skip++;
		find.count = 0;
		cfg80211_bss_iter(wifi->wiphy, NULL, avoid_find_one, &find);
	}
}

static void report_beacon(struct centauri_t6050_wifi *wifi, const u8 *payload,
			  size_t size)
{
	const u8 *frame, *ie, *end;
	struct ieee80211_channel *channel;
	struct cfg80211_bss *bss;
	u16 frame_size;
	int number = 0, frequency, signal;
	enum nl80211_band band = NL80211_BAND_2GHZ;

	if (!wifi->registered || size < 0x60 + 36)
		return;

	frame_size = size - 0x60;
	frame = payload + 0x60;
	if (!ieee80211_is_beacon(*(__le16 *)frame) &&
	    !ieee80211_is_probe_resp(*(__le16 *)frame))
		return;
	end = frame + frame_size;
	for (ie = frame + 36; ie + 2 <= end && ie + 2 + ie[1] <= end;
	     ie += 2 + ie[1]) {
		if ((ie[0] == WLAN_EID_DS_PARAMS ||
		     ie[0] == WLAN_EID_HT_OPERATION) &&
		    ie[1]) {
			number = ie[2];
			band = number <= 14 ? NL80211_BAND_2GHZ :
					      NL80211_BAND_5GHZ;
		} else if (ie[0] == WLAN_EID_EXTENSION && ie[1] > 1 &&
			   ie[2] == WLAN_EID_EXT_HE_OPERATION &&
			   ie[1] - 1 >= sizeof(struct ieee80211_he_operation) &&
			   ie[1] >= ieee80211_he_oper_size(ie + 3)) {
			/* 6 GHz beacons carry neither: the HE operation names the channel. */
			const struct ieee80211_he_6ghz_oper *oper =
				ieee80211_he_6ghz_oper((const void *)(ie + 3));

			if (oper && !number) {
				number = oper->primary;
				band = NL80211_BAND_6GHZ;
			}
		}
	}
	if (!number)
		return;
	frequency = ieee80211_channel_to_frequency(number, band);
	channel = ieee80211_get_channel(wifi->wiphy, frequency);
	if (!channel || channel->flags & IEEE80211_CHAN_DISABLED)
		return;
	signal = max_t(s8, payload[0x16], payload[0x17]);
	if (signal >= 0 || signal < -127)
		signal = -95;
	bss = cfg80211_inform_bss_frame(wifi->wiphy, channel,
					(struct ieee80211_mgmt *)frame,
					frame_size, signal * 100, GFP_KERNEL);
	if (bss) {
		wifi->beacons_seen++;
		cfg80211_put_bss(wifi->wiphy, bss);
		if (channel->band == NL80211_BAND_6GHZ && wifi->avoid_valid)
			avoid_unlink(wifi, wifi->connecting || wifi->connected ?
						   wifi->bssid : NULL);
	}
}

static void post_receive(struct centauri_t6050_wifi *wifi, unsigned int ring,
			 u16 slot)
{
	u8 *descriptor =
		wifi->a.window + TR_BASE + (ring - 1) * RING_SPAN + slot * 16;
	u32 offset = rx_buffer[ring] + slot * BUFFER_SIZE;

	memset(wifi->a.window + offset, 0, BUFFER_SIZE);
	put_unaligned_le32(1 | (BUFFER_SIZE << 8), descriptor);
	put_unaligned_le64(wifi->a.window_dma + offset, descriptor + 4);
	put_unaligned_le32(slot + 1, descriptor + 12);
}

static bool data_rx_frame(const u8 *packet, unsigned int capacity,
			  unsigned int length, u32 footer, unsigned int *offset,
			  unsigned int *frame_length)
{
	unsigned int padding = (footer >> 12) & 15;

	if (!(footer & BIT(7)))
		return false;
	if (length < padding + ETH_HLEN || length > capacity)
		return false;
	if (footer & BIT(24)) {
		if (capacity < 4)
			return false;
		*offset = get_unaligned_le16(packet + 2);
	} else {
		*offset = padding;
	}
	*frame_length = length - padding;
	return *offset <= capacity && *frame_length <= capacity - *offset;
}

/*
 * Whether a data path may touch the rings of @bit in data_rings_open: the
 * transport is up and nothing is taking it down. Called with the ring's data
 * lock held, so that data_quiesce() waits for the caller. A data interrupt
 * does not wake the link worker, so when the firmware has stopped while
 * nothing took the transport down, wake it here to report the fault.
 */
static bool data_ready(struct centauri_t6050_wifi *wifi, unsigned int bit)
{
	if (READ_ONCE(wifi->data_paused) || READ_ONCE(wifi->stopping) ||
	    READ_ONCE(wifi->transport_paused) ||
	    READ_ONCE(wifi->host_sleep_sent) ||
	    !(READ_ONCE(wifi->data_rings_open) & BIT(bit)))
		return false;
	if (readl(wifi->a.bar + 8) == 2)
		return true;
	if (!READ_ONCE(wifi->command_failed))
		schedule_work(&wifi->link_work);
	return false;
}

/*
 * awdl: note a unicast frame from @mac, for the idle links (AWDL_LINK_RX_IDLE):
 * its entry, else an empty one or the one heard from longest ago. Caller
 * holds data_rx_lock.
 */
static void awdl_rx_note(struct centauri_t6050_wifi *wifi, const u8 *mac)
{
	unsigned int i, slot = 0;

	lockdep_assert_held(&wifi->data_rx_lock);
	for (i = 0; i < ARRAY_SIZE(wifi->awdl_rx_from); i++) {
		if (ether_addr_equal(wifi->awdl_rx_from[i].mac, mac)) {
			slot = i;
			break;
		}
		if (!wifi->awdl_rx_from[slot].at)
			continue;
		if (!wifi->awdl_rx_from[i].at ||
		    time_before(wifi->awdl_rx_from[i].at,
				wifi->awdl_rx_from[slot].at))
			slot = i;
	}
	ether_addr_copy(wifi->awdl_rx_from[slot].mac, mac);
	wifi->awdl_rx_from[slot].at = jiffies ?: 1;
}

/* awdl: when the last unicast frame from @mac came, or 0. Takes data_rx_lock. */
static unsigned long awdl_rx_last(struct centauri_t6050_wifi *wifi,
				  const u8 *mac)
{
	unsigned long at = 0;

	spin_lock_bh(&wifi->data_rx_lock);
	for (unsigned int i = 0; i < ARRAY_SIZE(wifi->awdl_rx_from); i++)
		if (ether_addr_equal(wifi->awdl_rx_from[i].mac, mac))
			at = wifi->awdl_rx_from[i].at;
	spin_unlock_bh(&wifi->data_rx_lock);
	return at;
}

/*
 * awdl: queue a frame of the AWDL interface for awdl0, in Ethernet form (the
 * firmware leaves AWDL's LLC/SNAP framing on, as on macOS). Caller holds
 * data_rx_lock; the frames go up once it is dropped.
 */
static void awdl_rx_queue(struct centauri_t6050_wifi *wifi, const u8 *frame,
			  unsigned int length)
{
	struct net_device *dev = wifi->awdl_dev;
	struct sk_buff *skb;
	int strip;

	lockdep_assert_held(&wifi->data_rx_lock);
	if (!dev)
		return;
	strip = awdl_rx_strip(frame, length);
	if (strip < 0) {
		wifi->awdl_rx_unframed++;
		dev->stats.rx_errors++;
		return;
	}
	if (!is_multicast_ether_addr(frame))
		awdl_rx_note(wifi, frame + ETH_ALEN);
	if (!netif_running(dev)) {
		dev->stats.rx_dropped++;
		return;
	}
	skb = netdev_alloc_skb_ip_align(dev, length - strip);
	if (!skb) {
		dev->stats.rx_dropped++;
		return;
	}
	skb_put_data(skb, frame, 2 * ETH_ALEN);
	skb_put_data(skb, frame + 2 * ETH_ALEN + strip,
		     length - 2 * ETH_ALEN - strip);
	skb->protocol = eth_type_trans(skb, dev);
	dev->stats.rx_packets++;
	dev->stats.rx_bytes += length - strip;
	__skb_queue_tail(&wifi->awdl_rx_frames, skb);
}

/*
 * Take up to @budget frames off the data RX completion ring and post their
 * buffers back. With @napi the frames go to @frames for GRO; without (the
 * interface is down) they are dropped. Caller holds data_rx_lock.
 */
static int data_rx_collect(struct centauri_t6050_wifi *wifi,
			   struct napi_struct *napi, int budget,
			   struct sk_buff_head *frames)
{
	u16 head, tail, post;
	int processed = 0;
	bool deliver;

	lockdep_assert_held(&wifi->data_rx_lock);
	if (budget <= 0 || !data_ready(wifi, 4))
		return 0;
	head = index_read(wifi, 0, 207);
	tail = index_read(wifi, 2, 207);
	post = index_read(wifi, 3, 12);
	if (head >= DATA_RX_SLOTS || tail >= DATA_RX_SLOTS ||
	    post >= DATA_RX_SLOTS) {
		wifi->data_rx_bad++;
		return 0;
	}
	deliver = napi && READ_ONCE(wifi->connected) &&
		  netif_running(wifi->netdev);
	dma_rmb();
	while (tail != head && processed < budget) {
		u8 *completion = wifi->a.window + 0x240000 + tail * 32;
		u32 header = get_unaligned_le32(completion);
		u32 info = get_unaligned_le32(completion + 4);
		u16 cookie = info & 0xffff, length = info >> 16;
		u16 next = (post + 1) % DATA_RX_SLOTS;
		u8 *packet, *descriptor;
		u32 buffer, footer;

		if ((header >> 16) != 12 || !cookie ||
		    cookie > (DATA_RX_SLOTS - 1) || length > 4096 ||
		    get_unaligned_le32(completion + 8)) {
			if (!wifi->data_rx_bad && READ_ONCE(aci_debug)) {
				memcpy(wifi->data_rx_bad_entry, completion, 32);
				wifi->data_rx_bad_first_tail = tail;
				dev_info(&wifi->control->pdev->dev,
					 "AWDL halt study: data RX completion %u refused: %32ph\n",
					 tail, completion);
			}
			wifi->data_rx_bad++;
			break;
		}

		if (next == index_read(wifi, 1, 12))
			break;
		buffer = DATA_RX_BUFFER + (cookie - 1) * 4096;
		packet = wifi->a.window + buffer;

		wifi->data_rx_received++;
		footer = get_unaligned_le32(completion + 12);
		if (wifi->awdl_dev &&
		    awdl_completion_ifidx(footer) == AWDL_HW_INDEX) {
			/* awdl: an AWDL frame on the station's ring */
			unsigned int offset, frame_length;

			wifi->awdl_rx_station_ring++;
			if (data_rx_frame(packet, 4096, length, footer, &offset,
					  &frame_length))
				awdl_rx_queue(wifi, packet + offset,
					      frame_length);
		} else if (deliver) {
			unsigned int offset, frame_length;
			struct sk_buff *skb = NULL;

			if (data_rx_frame(packet, 4096, length, footer, &offset,
					  &frame_length))
				skb = napi_alloc_skb(napi, frame_length);
			if (skb) {
				skb_put_data(skb, packet + offset,
					     frame_length);
				skb->protocol =
					eth_type_trans(skb, wifi->netdev);
				skb->ip_summed = CHECKSUM_NONE;
				wifi->netdev->stats.rx_packets++;
				wifi->netdev->stats.rx_bytes += frame_length;
				__skb_queue_tail(frames, skb);
			} else {
				wifi->netdev->stats.rx_dropped++;
			}
		} else {
			wifi->netdev->stats.rx_dropped++;
		}
		descriptor = wifi->a.window + 0x520000 + post * 16;
		put_unaligned_le32(1 | (4096 << 8), descriptor);
		put_unaligned_le64(wifi->a.window_dma + buffer, descriptor + 4);
		put_unaligned_le32(cookie, descriptor + 12);
		wifi->data_rx_reposted++;
		tail = (tail + 1) % DATA_RX_SLOTS;
		post = next;
		processed++;
	}
	if (processed) {
		dma_wmb();
		index_write(wifi, 2, 207, tail);
		index_write(wifi, 3, 12, post);
		dma_wmb();
		writel(1, wifi->a.bar + 0x1050);
	}
	return processed;
}

/*
 * Whether the data RX completion ring (or, with awdl_rx_ring, the AWDL one) holds frames; a
 * hint, without a lock.
 */
static bool data_rx_pending(struct centauri_t6050_wifi *wifi)
{
	u32 open = READ_ONCE(wifi->data_rings_open);

	return ((open & BIT(4)) &&
		(index_read(wifi, 0, 207) != index_read(wifi, 2, 207) ||
		 ((open & BIT(AWDL_RX_BIT)) &&
		  index_read(wifi, 0, AWDL_RX_VECTOR) !=
			  index_read(wifi, 2, AWDL_RX_VECTOR)))) ||
	       ((open & BIT(AWDL_TX_CR_BIT)) &&
		index_read(wifi, 0, AWDL_TX_CR_VECTOR) !=
			index_read(wifi, 2, AWDL_TX_CR_VECTOR));
}

/*
 * aci_debug, awdl_rx_ring or awdl: consume the AWDL RX completion ring, queue its frames for
 * awdl0 if there is one, give the buffers back to ring 12. Caller holds data_rx_lock: ring 12
 * is the station's RX free ring too (data_rx_collect()).
 */
static int drain_awdl_rx(struct centauri_t6050_wifi *wifi, int budget)
{
	u16 head, tail, post;
	int processed = 0;

	lockdep_assert_held(&wifi->data_rx_lock);
	if (budget <= 0 || !(READ_ONCE(wifi->data_rings_open) & BIT(4)) ||
	    !data_ready(wifi, AWDL_RX_BIT))
		return 0;
	head = index_read(wifi, 0, AWDL_RX_VECTOR);
	tail = index_read(wifi, 2, AWDL_RX_VECTOR);
	post = index_read(wifi, 3, 12);
	if (head >= DATA_RX_SLOTS || tail >= DATA_RX_SLOTS ||
	    post >= DATA_RX_SLOTS) {
		wifi->awdl_rx_bad++;
		return 0;
	}
	dma_rmb();
	while (tail != head && processed < budget) {
		u8 *completion = wifi->a.window + AWDL_RX_OFFSET + tail * 32;
		u32 header = get_unaligned_le32(completion);
		u32 info = get_unaligned_le32(completion + 4);
		u16 cookie = info & 0xffff, length = info >> 16;
		u16 next = (post + 1) % DATA_RX_SLOTS;
		u8 *descriptor;
		u32 buffer;

		if ((header >> 16) != 12 || !cookie ||
		    cookie > (DATA_RX_SLOTS - 1) || length > 4096) {
			if (!wifi->awdl_rx_bad)
				dev_info(&wifi->control->pdev->dev,
					 "AWDL RX completion %u refused: %32ph\n",
					 tail, completion);
			wifi->awdl_rx_bad++;
			break;
		}
		if (next == index_read(wifi, 1, 12))
			break;
		buffer = DATA_RX_BUFFER + (cookie - 1) * 4096;
		if (wifi->awdl_rx_received < 8)
			dev_info(&wifi->control->pdev->dev,
				 "AWDL RX %u: length %u completion %32ph data %32ph\n",
				 wifi->awdl_rx_received, length, completion,
				 wifi->a.window + buffer);
		wifi->awdl_rx_received++;
		if (wifi->awdl_dev) {
			u32 footer = get_unaligned_le32(completion + 12);
			unsigned int offset, frame_length;

			if (data_rx_frame(wifi->a.window + buffer, 4096, length,
					  footer, &offset, &frame_length))
				awdl_rx_queue(wifi,
					      wifi->a.window + buffer + offset,
					      frame_length);
			else
				wifi->awdl_dev->stats.rx_errors++;
		}
		descriptor = wifi->a.window + 0x520000 + post * 16;
		put_unaligned_le32(1 | (4096 << 8), descriptor);
		put_unaligned_le64(wifi->a.window_dma + buffer, descriptor + 4);
		put_unaligned_le32(cookie, descriptor + 12);
		tail = (tail + 1) % DATA_RX_SLOTS;
		post = next;
		processed++;
	}
	if (processed) {
		dma_wmb();
		index_write(wifi, 2, AWDL_RX_VECTOR, tail);
		index_write(wifi, 3, 12, post);
		dma_wmb();
		writel(1, wifi->a.bar + 0x1050);
	}
	return processed;
}

static bool data_tx_completion_span(u16 cookie, u16 wire_count, u8 flags,
				    unsigned int *first, u16 *count)
{
	bool counted = (flags & BIT(0)) || (flags & 0x0e) == 8;

	if (!cookie || cookie > DATA_TX_SLOTS || counted != !!wire_count ||
	    wire_count >= DATA_TX_SLOTS)
		return false;
	*count = counted ? wire_count : 1;
	*first = (cookie + DATA_TX_SLOTS - *count) % DATA_TX_SLOTS;
	return true;
}

/*
 * Whether a TX path may post frames now: not once a disconnect event is in,
 * even before the link worker takes the link down. The next connect clears
 * the event.
 */
static bool data_tx_open(struct centauri_t6050_wifi *wifi)
{
	return READ_ONCE(wifi->connected) && !READ_ONCE(wifi->stopping) &&
	       !READ_ONCE(wifi->tx_paused) &&
	       !READ_ONCE(wifi->command_failed) &&
	       !READ_ONCE(wifi->disconnect_event) &&
	       netif_running(wifi->netdev);
}

/*
 * Ring the TX doorbell if a ring moved since the last one. Caller holds
 * data_tx_lock and has seen the transport take it (data_ready()).
 */
static void data_tx_ring(struct centauri_t6050_wifi *wifi)
{
	lockdep_assert_held(&wifi->data_tx_lock);
	if (!wifi->data_tx_doorbell)
		return;
	wifi->data_tx_doorbell = false;
	dma_wmb();
	writel(1, wifi->a.bar + 0x1030);
}

/*
 * Ring a doorbell a TX batch still owes. One owed while the transport cannot
 * take it (a fault, a stop, a pause) is dropped. Caller holds data_tx_lock.
 */
static void data_tx_doorbell(struct centauri_t6050_wifi *wifi)
{
	if (wifi->data_tx_doorbell &&
	    (READ_ONCE(wifi->command_failed) || !data_ready(wifi, 5)))
		wifi->data_tx_doorbell = false;
	data_tx_ring(wifi);
}

/*
 * Reap the TX completions, then post the queued frames that fit. With @defer
 * the doorbell waits for the next run, which the stack promises when it says
 * more frames follow (netdev_xmit_more()). Caller holds data_tx_lock. Every
 * step is a memory or MMIO access; nothing here sleeps.
 */
static void data_tx_run(struct centauri_t6050_wifi *wifi, bool defer)
{
	u16 head, tail, post;
	unsigned int budget = DATA_TX_SLOTS;
	bool posted = false, completed = false;

	lockdep_assert_held(&wifi->data_tx_lock);
	if (READ_ONCE(wifi->command_failed) || !data_ready(wifi, 5))
		return;
	head = index_read(wifi, 0, 192);
	tail = index_read(wifi, 2, 192);
	post = index_read(wifi, 3, 25);
	if (head >= 2048 || tail >= 2048 || post >= DATA_TX_SLOTS)
		return;
	dma_rmb();
	while (tail != head && budget--) {
		u8 *entry = wifi->a.window + 0x200000 + tail * 32;
		u16 ring = get_unaligned_le32(entry) >> 16;
		u16 cookie = get_unaligned_le16(entry + 4);
		u16 count = get_unaligned_le16(entry + 9);
		u8 status = entry[12];

		if (ring == 25) {
			unsigned int first, i;

			if (!data_tx_completion_span(cookie, count, entry[1],
						     &first, &count)) {
				wifi->data_tx_bad++;
				break;
			}
			for (i = 0; i < count; i++)
				if (!wifi->data_tx_busy[(first + i) %
							DATA_TX_SLOTS])
					break;
			if (i != count) {
				wifi->data_tx_bad++;
				break;
			}
			if (count > 1)
				wifi->data_tx_coalesced++;
			wifi->data_tx_completed_at = jiffies;
			for (i = 0; i < count; i++) {
				unsigned int slot = (first + i) % DATA_TX_SLOTS;

				wifi->data_tx_completed++;
				if (fw_tx_status_ok(status)) {
					wifi->netdev->stats.tx_packets++;
					wifi->netdev->stats.tx_bytes +=
						wifi->data_tx_length[slot];
				} else {
					wifi->data_tx_failed++;
					wifi->netdev->stats.tx_errors++;
				}
				wifi->data_tx_busy[slot] = false;
			}
		}
		tail = (tail + 1) % 2048;
		completed = true;
	}
	if (completed)
		index_write(wifi, 2, 192, tail);
	budget = DATA_TX_SLOTS - 1;
	while (data_tx_open(wifi) && budget--) {
		u16 next = (post + 1) % DATA_TX_SLOTS;
		u32 buffer = DATA_TX_BUFFER + post * BUFFER_SIZE;
		u8 *descriptor = wifi->a.window + 0x540000 + post * 32;
		struct sk_buff *skb;
		u64 metadata = 6ULL << 27;
		u32 inflight = wifi->data_tx_submitted - wifi->data_tx_completed;

		if (wifi->data_tx_busy[post] || next == index_read(wifi, 1, 25))
			break;
		/*
		 * Keep at most DATA_TX_INFLIGHT_MAX frames with the firmware. A
		 * completion that never comes would hold its frame's place for
		 * good, so the cap gives way once no completion has arrived for
		 * half a second (beacon reports keep the link worker, and with
		 * it this path, running).
		 */
		if (inflight >= DATA_TX_INFLIGHT_MAX &&
		    !skb_queue_empty(&wifi->data_tx_queue)) {
			if (time_before(jiffies,
					wifi->data_tx_completed_at + HZ / 2)) {
				wifi->data_tx_capped++;
				break;
			}
			if (!wifi->data_tx_cap_bypassed++)
				dev_warn(&wifi->control->pdev->dev,
					 "Wi-Fi TX: no completion for %u in-flight frames; posting past the cap\n",
					 inflight);
		}
		skb = skb_dequeue(&wifi->data_tx_queue);
		if (!skb)
			break;

		if (skb_copy_bits(skb, 0, wifi->a.window + buffer, skb->len)) {
			wifi->netdev->stats.tx_dropped++;
			dev_kfree_skb_any(skb);
			continue;
		}
		memset(descriptor, 0, 32);
		put_unaligned_le32(3 | (skb->len << 8), descriptor);
		put_unaligned_le64(wifi->a.window_dma + buffer, descriptor + 4);
		put_unaligned_le16(post + 1, descriptor + 12);

		metadata |= 4ULL << 15;
		put_unaligned_le64(metadata, descriptor + 16);
		put_unaligned_le64(2000000, descriptor + 24);
		if (wifi->data_tx_submitted == wifi->data_tx_completed)
			wifi->data_tx_completed_at = jiffies;
		wifi->data_tx_length[post] = skb->len;
		wifi->data_tx_busy[post] = true;
		wifi->data_tx_submitted++;
		dev_consume_skb_any(skb);
		post = next;
		posted = true;
	}
	if (posted || completed) {
		dma_wmb();
		if (posted)
			index_write(wifi, 3, 25, post);
		wifi->data_tx_doorbell = true;
	}
	if (!defer)
		data_tx_ring(wifi);
	/* Under data_tx_lock, so net_transmit() cannot stop it after this. */
	if (data_tx_open(wifi) &&
	    skb_queue_len(&wifi->data_tx_queue) < DATA_TX_QUEUE_LIMIT)
		netif_wake_queue(wifi->netdev);
}

/*
 * awdl: reap AWDL's TX completion ring (77). Its entries name the transfer
 * ring they complete (26-33) and count frames as the station's do. Caller
 * holds data_tx_lock.
 */
static void awdl_tx_reap(struct centauri_t6050_wifi *wifi)
{
	unsigned int budget = DATA_TX_SLOTS;
	u16 head, tail;
	bool completed = false;

	lockdep_assert_held(&wifi->data_tx_lock);
	if (READ_ONCE(wifi->command_failed) || !data_ready(wifi, AWDL_TX_CR_BIT))
		return;
	head = index_read(wifi, 0, AWDL_TX_CR_VECTOR);
	tail = index_read(wifi, 2, AWDL_TX_CR_VECTOR);
	if (head >= DATA_TX_SLOTS || tail >= DATA_TX_SLOTS) {
		wifi->awdl_tx_bad++;
		return;
	}
	dma_rmb();
	while (tail != head && budget--) {
		u8 *entry = wifi->a.window + AWDL_TX_CR_OFFSET + tail * 32;
		u16 ring = get_unaligned_le32(entry) >> 16;
		u16 cookie = get_unaligned_le16(entry + 4);
		u16 count = get_unaligned_le16(entry + 9);
		u8 status = entry[12];
		unsigned int first, i;
		struct awdl_tr *tr;

		if (ring < AWDL_TR_FIRST || ring >= AWDL_TR_FIRST + AWDL_TR_COUNT ||
		    !data_tx_completion_span(cookie, count, entry[1], &first,
					     &count) ||
		    count > AWDL_TR_BUFFERS) {
			/* Logged, counted and passed: one bad entry must not stall the ring */
			if (!wifi->awdl_tx_bad++)
				dev_info(&wifi->control->pdev->dev,
					 "AWDL TX completion %u refused: %32ph\n",
					 tail, entry);
			tail = (tail + 1) % DATA_TX_SLOTS;
			completed = true;
			continue;
		}
		tr = &wifi->awdl_tr[ring - AWDL_TR_FIRST];
		tr->full_at = 0;
		for (i = 0; i < count; i++) {
			unsigned int buffer = (first + i) % AWDL_TR_BUFFERS;

			if (!tr->busy[buffer])
				continue;
			tr->busy[buffer] = false;
			tr->completed++;
			wifi->awdl_tx_status[status]++;
			if (!fw_tx_status_ok(status))
				tr->failed++;
		}
		/* The whole entry of the first failures, for the decode */
		if (!fw_tx_status_ok(status) &&
		    wifi->awdl_tx_failed_logged < AWDL_TX_FAILED_LOG) {
			wifi->awdl_tx_failed_logged++;
			dev_info(&wifi->control->pdev->dev,
				 "AWDL TX ring %u %pM: %u frame(s) failed, status %#04x (%s): %32ph\n",
				 ring, tr->mac, count, status,
				 fw_tx_status_name(status), entry);
		}
		tail = (tail + 1) % DATA_TX_SLOTS;
		completed = true;
	}
	if (completed) {
		struct net_device *dev = READ_ONCE(wifi->awdl_dev);

		dma_wmb();
		index_write(wifi, 2, AWDL_TX_CR_VECTOR, tail);
		dma_wmb();
		/* As data_tx_run(): the TX doorbell tells the firmware */
		writel(1, wifi->a.bar + 0x1030);
		/* A full ring stopped awdl0's queue: room again */
		if (wifi->awdl_tx_stopped && dev) {
			wifi->awdl_tx_stopped = false;
			netif_wake_queue(dev);
		}
	}
}

/* awdl: whether ring @i has no slot or buffer for one more frame. data_tx_lock. */
static bool awdl_tr_full(struct centauri_t6050_wifi *wifi, unsigned int i)
{
	unsigned int id = AWDL_TR_FIRST + i;
	u16 post = index_read(wifi, 3, id);

	if (post >= AWDL_TR_SLOTS || !data_ready(wifi, AWDL_TR_BIT(i)))
		return false;
	return wifi->awdl_tr[i].busy[post % AWDL_TR_BUFFERS] ||
	       (post + 1) % AWDL_TR_SLOTS == index_read(wifi, 1, id);
}

/*
 * awdl: post one Ethernet frame on AWDL TX ring @i, in AWDL's framing (the
 * 802.3 + LLC/SNAP + AWDL header macOS builds). Returns false when the ring
 * is not open or full. Caller holds data_tx_lock; the doorbell is rung.
 */
static bool awdl_tr_post(struct centauri_t6050_wifi *wifi, unsigned int i,
			 struct sk_buff *skb)
{
	struct awdl_tr *tr = &wifi->awdl_tr[i];
	unsigned int id = AWDL_TR_FIRST + i, buffer;
	u32 offset;
	unsigned int length = skb->len + AWDL_LLC_HLEN;
	u16 post, next;
	u8 *descriptor, *data;
	u8 eth[ETH_HLEN];

	lockdep_assert_held(&wifi->data_tx_lock);
	if (READ_ONCE(wifi->command_failed) || READ_ONCE(wifi->tx_paused) ||
	    !data_ready(wifi, AWDL_TR_BIT(i)) ||
	    !data_ready(wifi, AWDL_TX_CR_BIT) || skb->len < ETH_HLEN ||
	    length > BUFFER_SIZE)
		return false;
	post = index_read(wifi, 3, id);
	if (post >= AWDL_TR_SLOTS)
		return false;
	next = (post + 1) % AWDL_TR_SLOTS;
	buffer = post % AWDL_TR_BUFFERS;
	if (tr->busy[buffer] || next == index_read(wifi, 1, id))
		return false;
	offset = AWDL_TX_BUFFER + (i * AWDL_TR_BUFFERS + buffer) * BUFFER_SIZE;
	data = wifi->a.window + offset;
	if (skb_copy_bits(skb, 0, eth, ETH_HLEN) ||
	    skb_copy_bits(skb, ETH_HLEN, data + AWDL_FRAME_HLEN,
			  skb->len - ETH_HLEN))
		return false;
	awdl_tx_header(data, eth, skb->len, tr->sequence++);
	descriptor = wifi->a.window + AWDL_TR_OFFSET + i * AWDL_TR_SPAN +
		     post * 32;
	memset(descriptor, 0, 32);
	put_unaligned_le32(3 | (length << 8), descriptor);
	put_unaligned_le64(wifi->a.window_dma + offset, descriptor + 4);
	put_unaligned_le16(post + 1, descriptor + 12);
	/* As the station's: relative lifetime (6 << 27), prepare(4) at 15 */
	put_unaligned_le64(6ULL << 27 | 4ULL << 15, descriptor + 16);
	put_unaligned_le64(2000000, descriptor + 24);
	tr->busy[buffer] = true;
	tr->length[buffer] = length;
	tr->submitted++;
	tr->used = jiffies;
	dma_wmb();
	index_write(wifi, 3, id, next);
	dma_wmb();
	writel(1, wifi->a.bar + 0x1030);
	return true;
}

/*
 * awdl: open AWDL's TX completion ring and TX ring @i bound to @mac (NULL:
 * the multicast ring). Caller holds wifi->lock.
 */
static int awdl_tr_open(struct centauri_t6050_wifi *wifi, unsigned int i,
			const u8 *mac)
{
	u8 client[10];
	int ret;

	awdl_ring_client(client, 0, NULL);
	ret = data_ring_open_client(wifi, AWDL_TX_CR, client);
	if (ret)
		return ret;
	if (wifi->data_rings_open & BIT(AWDL_TR_BIT(i)))
		/* Still bound to another peer (a recycle that failed) */
		return mac && !ether_addr_equal(wifi->awdl_tr[i].mac, mac) ?
			       -EADDRINUSE : 0;
	if (mac)
		awdl_ring_client(client, clamp(READ_ONCE(awdl_ring_ac), 0, 3),
				 mac);
	else
		awdl_ring_client(client, 3, (const u8[ETH_ALEN]){ 0xff, 0xff,
								 0xff, 0xff,
								 0xff, 0xff });
	spin_lock_bh(&wifi->data_tx_lock);
	memset(&wifi->awdl_tr[i], 0, sizeof(wifi->awdl_tr[i]));
	memcpy(wifi->awdl_tr[i].mac, client + 4, ETH_ALEN);
	wifi->awdl_tr[i].used = jiffies;
	spin_unlock_bh(&wifi->data_tx_lock);
	ret = data_ring_open_client(wifi, AWDL_TR_FIRST + i, client);
	dev_info(&wifi->control->pdev->dev,
		 "AWDL TX ring %u (%pM, TID %u AC %u, completion ring %u): %d\n",
		 AWDL_TR_FIRST + i, client + 4, client[2], client[3],
		 AWDL_TX_CR, ret);
	return ret;
}

/*
 * awdl: close peer TX ring @i, so that it can be opened again for another
 * peer: macOS's AirshipDataTxTransferRing::closeRing (send_tr_close_message,
 * AirshipDK 0x180314564): main-ring message type 3, le16 ring id, 4 bytes,
 * acknowledged like the open (datapath/ring-close.md). The completion ring
 * stays open. Caller holds wifi->lock; the ring has nothing in flight.
 */
static int awdl_tr_close(struct centauri_t6050_wifi *wifi, unsigned int i)
{
	u8 message[4] = { 3 };
	u8 mac[ETH_ALEN];
	int ret;

	if (!(wifi->data_rings_open & BIT(AWDL_TR_BIT(i))))
		return 0;
	if (readl(wifi->a.bar + 8) != 2)
		return -EIO;
	/* As the open: not while a scan or connect owns the main ring */
	if (wifi->connecting || wifi->scan_request)
		return -EBUSY;
	/* No more posts: the ring leaves data_rings_open first */
	spin_lock_bh(&wifi->data_tx_lock);
	WRITE_ONCE(wifi->data_rings_open,
		   wifi->data_rings_open & ~BIT(AWDL_TR_BIT(i)));
	ether_addr_copy(mac, wifi->awdl_tr[i].mac);
	spin_unlock_bh(&wifi->data_tx_lock);
	put_unaligned_le16(AWDL_TR_FIRST + i, message + 2);
	ret = alpha_message(wifi, message, sizeof(message));
	if (ret == -EBUSY || ret == -ENOSPC) {
		/* Never sent: the ring is still open, bound to its peer */
		spin_lock_bh(&wifi->data_tx_lock);
		WRITE_ONCE(wifi->data_rings_open,
			   wifi->data_rings_open | BIT(AWDL_TR_BIT(i)));
		spin_unlock_bh(&wifi->data_tx_lock);
		return -EBUSY;
	}
	if (!ret && readl(wifi->a.bar + 8) != 2)
		ret = -EIO;
	dev_info(&wifi->control->pdev->dev, "AWDL TX ring %u (%pM) closed: %d\n",
		 AWDL_TR_FIRST + i, mac, ret);
	return ret;
}

/*
 * Power save costs throughput and latency while frames flow: hold it off
 * (ps_worker()) as soon as one direction carries PS_BUSY_FRAMES in a
 * PS_WINDOW, and give it back after PS_IDLE_TIME below PS_IDLE_FRAMES a
 * second. Nothing is held off while cfg80211 has power save off.
 */
#define PS_WINDOW (HZ / 4)
#define PS_BUSY_FRAMES 64
#define PS_IDLE_FRAMES 32
#define PS_IDLE_TIME (2 * HZ)
#define PS_SAMPLE (HZ / 2)

/* Count frames of one direction. Caller holds that direction's lock. */
static void ps_note(struct centauri_t6050_wifi *wifi,
		    struct centauri_wifi_ps_window *window, unsigned int frames)
{
	unsigned int gen = READ_ONCE(wifi->ps_gen);

	if (window->gen != gen ||
	    time_after(jiffies, window->start + PS_WINDOW)) {
		window->start = jiffies;
		window->frames = 0;
		window->gen = gen;
	}
	window->frames += frames;
	if (window->frames >= PS_BUSY_FRAMES && READ_ONCE(wifi->ps_user) &&
	    !READ_ONCE(wifi->ps_suppressed)) {
		window->frames = 0;
		atomic_set(&wifi->ps_burst_requested, 1);
		/* Now, ahead of a stale sample still waiting. */
		mod_delayed_work(system_percpu_wq, &wifi->ps_work, 0);
	}
}

/*
 * Power save changed in cfg80211, or a connect ended: a burst seen, frames
 * counted toward one or a hold started before no longer count. A data path
 * still counting under the old state ends under its lock before the burst
 * flag clears, so it cannot flag one after. Caller holds wifi->lock.
 */
static void ps_invalidate(struct centauri_t6050_wifi *wifi)
{
	WRITE_ONCE(wifi->ps_gen, wifi->ps_gen + 1);
	spin_lock_bh(&wifi->data_tx_lock);
	wifi->ps_tx.frames = 0;
	spin_unlock_bh(&wifi->data_tx_lock);
	spin_lock_bh(&wifi->data_rx_lock);
	wifi->ps_rx.frames = 0;
	spin_unlock_bh(&wifi->data_rx_lock);
	atomic_set(&wifi->ps_burst_requested, 0);
}

static int rx_poll(struct napi_struct *napi, int budget)
{
	struct centauri_t6050_wifi *wifi =
		container_of(napi, struct centauri_t6050_wifi, rx_napi);
	struct sk_buff_head frames, awdl_frames;
	struct sk_buff *skb;
	int done;

	/*
	 * Budget 0 is netpoll, possibly with interrupts off over a holder of
	 * the lock: reap TX only if the lock is free, and leave RX alone.
	 */
	if (!budget) {
		if (spin_trylock(&wifi->data_tx_lock)) {
			data_tx_run(wifi, false);
			spin_unlock(&wifi->data_tx_lock);
		}
		return 0;
	}
	/* NAPI runs with bottom halves off: the plain lock calls suffice. */
	spin_lock(&wifi->data_tx_lock);
	data_tx_run(wifi, false);
	awdl_tx_reap(wifi);
	spin_unlock(&wifi->data_tx_lock);

	__skb_queue_head_init(&frames);
	__skb_queue_head_init(&awdl_frames);
	spin_lock(&wifi->data_rx_lock);
	done = data_rx_collect(wifi, napi, budget, &frames);
	if (done)
		ps_note(wifi, &wifi->ps_rx, done);
	/* AWDL's frames count toward the budget: what is left waits on its ring */
	done += drain_awdl_rx(wifi, budget - done);
	skb_queue_splice_init(&wifi->awdl_rx_frames, &awdl_frames);
	spin_unlock(&wifi->data_rx_lock);
	/*
	 * Outside the lock: a frame's delivery may transmit (a TCP ACK), which
	 * takes data_tx_lock.
	 */
	while ((skb = __skb_dequeue(&frames)))
		napi_gro_receive(napi, skb);
	/* awdl0's: removing it waits for this poll (synchronize_net()) */
	while ((skb = __skb_dequeue(&awdl_frames)))
		netif_receive_skb(skb);
	if (done < budget)
		napi_complete_done(napi, done);
	return done;
}

static void data_rx_schedule(struct centauri_t6050_wifi *wifi)
{
	local_bh_disable();
	napi_schedule(&wifi->rx_napi);
	local_bh_enable();
}

/*
 * Service the data rings from process context, with or without wifi->lock:
 * the link worker and the command waits. TX runs here as well as in the
 * fast paths, so that the in-flight cap can give way while nothing is sent.
 * While the interface is down (no rx_napi), received frames are dropped here
 * and their buffers go back to the firmware.
 */
static void data_kick(struct centauri_t6050_wifi *wifi)
{
	struct sk_buff_head none;
	struct sk_buff *skb;

	spin_lock_bh(&wifi->data_tx_lock);
	data_tx_run(wifi, false);
	awdl_tx_reap(wifi);
	spin_unlock_bh(&wifi->data_tx_lock);

	if (READ_ONCE(wifi->rx_napi_on)) {
		if (data_rx_pending(wifi))
			data_rx_schedule(wifi);
		return;
	}
	__skb_queue_head_init(&none);
	/*
	 * awdl0's frames still go up: AWDL does not need wlan0 up. With bottom
	 * halves off throughout, so that removing awdl0 (synchronize_net())
	 * waits for them.
	 */
	local_bh_disable();
	spin_lock(&wifi->data_rx_lock);
	data_rx_collect(wifi, NULL, DATA_RX_SLOTS - 1, &none);
	drain_awdl_rx(wifi, DATA_RX_SLOTS - 1);
	skb_queue_splice_init(&wifi->awdl_rx_frames, &none);
	spin_unlock(&wifi->data_rx_lock);
	while ((skb = __skb_dequeue(&none)))
		netif_rx(skb);
	local_bh_enable();
}

/*
 * Stop every data path from touching the rings: a path that checked
 * data_ready() before the flag was set finishes under its lock first. A TX
 * doorbell still owed rings before the flag closes the transport to it.
 * Caller holds wifi->lock.
 */
static void data_quiesce(struct centauri_t6050_wifi *wifi)
{
	spin_lock_bh(&wifi->data_tx_lock);
	data_tx_doorbell(wifi);
	WRITE_ONCE(wifi->data_paused, true);
	spin_unlock_bh(&wifi->data_tx_lock);
	spin_lock_bh(&wifi->data_rx_lock);
	spin_unlock_bh(&wifi->data_rx_lock);
}

/* Undo data_quiesce(). Caller holds wifi->lock. */
static void data_unquiesce(struct centauri_t6050_wifi *wifi)
{
	WRITE_ONCE(wifi->data_paused, false);
	if (READ_ONCE(wifi->rx_napi_on))
		data_rx_schedule(wifi);
}

/*
 * Stop the queue and drop the frames waiting for a TX slot, in one critical
 * section, so that a TX batch that saw the link open cannot wake the queue
 * after this. A registration that failed before the netdev exists has no
 * queue to stop and no frame to drop.
 */
static void data_tx_flush(struct centauri_t6050_wifi *wifi)
{
	if (!wifi->netdev)
		return;
	spin_lock_bh(&wifi->data_tx_lock);
	netif_stop_queue(wifi->netdev);
	skb_queue_purge(&wifi->data_tx_queue);
	spin_unlock_bh(&wifi->data_tx_lock);
}

/*
 * The RX path counts under data_rx_lock and the TX path under data_tx_lock:
 * read each direction's packets and bytes under its own lock, so that both
 * come from the same point.
 */
static void data_counters_read(struct centauri_t6050_wifi *wifi,
			       struct net_device_stats *counters)
{
	const struct net_device_stats *live = &wifi->netdev->stats;

	spin_lock_bh(&wifi->data_rx_lock);
	counters->rx_packets = live->rx_packets;
	counters->rx_bytes = live->rx_bytes;
	spin_unlock_bh(&wifi->data_rx_lock);
	spin_lock_bh(&wifi->data_tx_lock);
	counters->tx_packets = live->tx_packets;
	counters->tx_bytes = live->tx_bytes;
	spin_unlock_bh(&wifi->data_tx_lock);
}

/*
 * The interface status (system command 20, AciGetInterfaceStatus) is a list
 * of TLVs from byte 8 on. As macOS 27.3 reads it (WLANACIAdapter,
 * ACIConnectionAdapter::getExtendedBssInfo, getChannel and getMloInfo):
 *
 * TLV 268, at least 115 bytes: the link. Byte 1 is the signal in dBm, bytes
 * 16-18 the channel (AciChannelData: the primary channel number, the band in
 * bits 0-1 of the second byte, then the AciBwPrimaryChannel* code of the
 * width), and byte 77 the PHY mode: 1 to 5 for 802.11a/g, n, ac, ax and be
 * (mapWtePhyModeToApple turns them into APPLE80211_MODE_11G ... _11BE).
 *
 * TLV 377, at least 64 bytes, while associated to an AP MLD: the number of
 * links in byte 0 (macOS reads at most 3), two MLD addresses in bytes 1-12,
 * then 17 bytes per link: two link addresses, one byte this driver does not
 * read, and the link's channel (AciChannelData) at offset 13.
 */
#define STATUS_LINK 268
#define STATUS_LINK_SIZE 115
#define STATUS_MLO 377
#define STATUS_MLO_SIZE 64

static void link_channel_read(const u8 *data, struct link_channel *channel)
{
	channel->number = data[0];
	channel->band = data[1] & 3;
	channel->width = data[2];
}

/* The width of an AciBwPrimaryChannel* code, in MHz; 0 if unknown. */
static unsigned int link_width_mhz(u8 code)
{
	if (code == 0)
		return 20;
	if (code <= 2)
		return 40;
	if (code <= 6)
		return 80;
	if (code <= 14)
		return 160;
	if (code <= 30)
		return 320;
	return 0;
}

static const char *const band_names[] = { "2.4 GHz", "5 GHz", "6 GHz", "60 GHz" };

static const char *link_phy_name(u8 mode)
{
	static const char *const names[] = {
		"802.11a/g", "802.11n (HT)", "802.11ac (VHT)", "802.11ax (HE)",
		"802.11be (EHT)",
	};

	return mode >= 1 && mode <= ARRAY_SIZE(names) ? names[mode - 1] :
							"unknown";
}

static bool link_status_read(const u8 *packet, size_t size, s8 *signal,
			     struct link_info *info)
{
	bool signal_valid = false;
	size_t pos = 8;

	memset(info, 0, sizeof(*info));
	while (pos <= size && size - pos >= 4) {
		u16 tag = get_unaligned_le16(packet + pos);
		u16 length = get_unaligned_le16(packet + pos + 2);
		const u8 *value = packet + pos + 4;

		if (length > size - pos - 4)
			break;
		if (tag == STATUS_LINK && length >= STATUS_LINK_SIZE) {
			*signal = (s8)value[1];
			signal_valid = *signal != 0;
			link_channel_read(value + 16, &info->channel);
			info->phy_mode = value[77];
			info->valid = true;
		} else if (tag == STATUS_MLO && length >= STATUS_MLO_SIZE) {
			unsigned int i;

			info->mlo_links = min_t(u8, value[0],
						ARRAY_SIZE(info->mlo_channel));
			for (i = 0; i < info->mlo_links; i++)
				link_channel_read(value + 13 + 17 * i + 13,
						  &info->mlo_channel[i]);
		}
		pos += 4 + length;
	}
	return signal_valid;
}

static int link_channel_print(char *buf, size_t size,
			      const struct link_channel *channel)
{
	return scnprintf(buf, size, "%s channel %u, %u MHz",
			 band_names[channel->band], channel->number,
			 link_width_mhz(channel->width));
}

/* Once per association: what the firmware joined with. */
static void link_info_log(struct centauri_t6050_wifi *wifi)
{
	const struct link_info *info = &wifi->link;
	char line[200];
	int n;
	unsigned int i;

	if (wifi->link_logged || !info->valid || !info->phy_mode)
		return;
	wifi->link_logged = true;
	n = scnprintf(line, sizeof(line), "%s, ", link_phy_name(info->phy_mode));
	n += link_channel_print(line + n, sizeof(line) - n, &info->channel);
	if (info->mlo_links)
		n += scnprintf(line + n, sizeof(line) - n, "; MLO, %u links:",
			       info->mlo_links);
	for (i = 0; i < info->mlo_links; i++) {
		n += scnprintf(line + n, sizeof(line) - n, " [");
		n += link_channel_print(line + n, sizeof(line) - n,
					&info->mlo_channel[i]);
		n += scnprintf(line + n, sizeof(line) - n, "]");
	}
	dev_info(&wifi->control->pdev->dev, "Wi-Fi link: %s\n", line);
}

/* awdl: the unicast ring whose link names @mac, or -1. data_tx_lock. */
static int awdl_link_find(struct centauri_t6050_wifi *wifi, const u8 *mac)
{
	for (unsigned int i = 1; i < AWDL_TR_COUNT; i++)
		if (wifi->awdl_link[i].state != AWDL_LINK_NONE &&
		    ether_addr_equal(wifi->awdl_link[i].mac, mac))
			return i;
	return -1;
}

static void awdl_link_set(struct centauri_t6050_wifi *wifi, unsigned int i,
			  u8 state, const u8 *mac);

/*
 * awdl: whether ring @i (open, its link idle or gone) may be taken from its
 * peer: nothing posted for AWDL_RING_IDLE, no frame in flight or waiting.
 * data_tx_lock.
 */
static bool awdl_ring_idle(struct centauri_t6050_wifi *wifi, unsigned int i,
			   bool now)
{
	const struct awdl_tr *tr = &wifi->awdl_tr[i];
	const struct awdl_link *link = &wifi->awdl_link[i];

	if (link->state != AWDL_LINK_NONE && link->state != AWDL_LINK_READY &&
	    link->state != AWDL_LINK_FAILED)
		return false;
	if (!skb_queue_empty(&link->pending) ||
	    (!now && time_before(jiffies, tr->used + AWDL_RING_IDLE)))
		return false;
	/*
	 * A completion that never came must not pin the ring for good: after
	 * twice the idle time the close flushes what the firmware still holds.
	 */
	if (time_after(jiffies, tr->used + 2 * AWDL_RING_IDLE))
		return true;
	for (unsigned int b = 0; b < AWDL_TR_BUFFERS; b++)
		if (tr->busy[b])
			return false;
	return true;
}

/*
 * awdl: the unicast ring for @mac: its link's, else the ring still bound to
 * it from an earlier link, else one not opened yet, else the open ring idle
 * longest (awdl_ring_idle()) when @recycle, which awdl_work then closes and
 * opens again for @mac (RECYCLE; its link is set here). A slot whose link
 * failed with its ring closed counts as free after AWDL_LINK_RETRY. -1 when
 * none is free.
 */
static int awdl_link_slot(struct centauri_t6050_wifi *wifi, const u8 *mac,
			  bool recycle)
{
	u32 open = READ_ONCE(wifi->data_rings_open);
	int i = awdl_link_find(wifi, mac), oldest = -1;

	if (i > 0)
		return i;
	for (i = 1; i < AWDL_TR_COUNT; i++)
		if (wifi->awdl_link[i].state == AWDL_LINK_NONE &&
		    (open & BIT(AWDL_TR_BIT(i))) &&
		    ether_addr_equal(wifi->awdl_tr[i].mac, mac))
			return i;
	for (i = 1; i < AWDL_TR_COUNT; i++)
		if (!(open & BIT(AWDL_TR_BIT(i))) &&
		    (wifi->awdl_link[i].state == AWDL_LINK_NONE ||
		     (wifi->awdl_link[i].state == AWDL_LINK_FAILED &&
		      time_after(jiffies, wifi->awdl_link[i].at + AWDL_LINK_RETRY))))
			return i;
	for (i = 1; recycle && i < AWDL_TR_COUNT; i++)
		if ((open & BIT(AWDL_TR_BIT(i))) && awdl_ring_idle(wifi, i, false) &&
		    (oldest < 0 || time_before(wifi->awdl_tr[i].used,
					       wifi->awdl_tr[oldest].used)))
			oldest = i;
	if (oldest > 0) {
		struct awdl_link *link = &wifi->awdl_link[oldest];

		ether_addr_copy(link->old, wifi->awdl_tr[oldest].mac);
		awdl_link_set(wifi, oldest, AWDL_LINK_RECYCLE, mac);
		mod_delayed_work(system_percpu_wq, &wifi->awdl_work, 0);
	}
	return oldest;
}

/* awdl: take link @i to @state, dropping its waiting frames. data_tx_lock. */
static void awdl_link_set(struct centauri_t6050_wifi *wifi, unsigned int i,
			  u8 state, const u8 *mac)
{
	struct awdl_link *link = &wifi->awdl_link[i];

	if (mac)
		ether_addr_copy(link->mac, mac);
	link->state = state;
	link->at = jiffies;
	if (state == AWDL_LINK_NONE || state == AWDL_LINK_FAILED) {
		wifi->awdl_tr[i].dropped += skb_queue_len(&link->pending);
		__skb_queue_purge(&link->pending);
	}
}

/*
 * awdl: AciEvenAwdlLinkOpComplete. A link this driver asked for is open (or
 * refused). One it did not ask for (the probe's own AwdlOpenLink) gets a
 * ring too, for operation 0 only: what 1 and 2 mean is not known yet.
 * Caller holds wifi->lock.
 */
static void awdl_link_event(struct centauri_t6050_wifi *wifi, const u8 *event,
			    u16 status)
{
	const u8 *mac = event;
	u8 op = event[6];
	int i;

	wifi->awdl_link_events++;
	dev_info(&wifi->control->pdev->dev,
		 "AWDL: link operation %u for %pM: status %u\n", op, mac,
		 status);
	if (READ_ONCE(awdl) < AWDL_TX_UC || !wifi->awdl_dev)
		return;
	spin_lock_bh(&wifi->data_tx_lock);
	i = awdl_link_find(wifi, mac);
	/* Only an open's result: a close's (op 1) may follow an idle close */
	if (i > 0 && !op && (wifi->awdl_link[i].state == AWDL_LINK_NEED ||
			     wifi->awdl_link[i].state == AWDL_LINK_OPENING))
		awdl_link_set(wifi, i, status ? AWDL_LINK_FAILED : AWDL_LINK_UP,
			      NULL);
	else if (i < 0 && !status && !op) {
		/* Never takes a ring from another peer */
		i = awdl_link_slot(wifi, mac, false);
		if (i > 0)
			awdl_link_set(wifi, i, AWDL_LINK_UP, mac);
	}
	spin_unlock_bh(&wifi->data_tx_lock);
	mod_delayed_work(system_percpu_wq, &wifi->awdl_work, 0);
}

/*
 * awdl: note the AWDL action frame (PSF/MIF) a peer sent, from the
 * management ring: @payload is the packet after the ACI header, 0x60 bytes
 * of RX metadata and then the 802.11 frame. Caller holds wifi->lock.
 */
static void awdl_peer_note(struct centauri_t6050_wifi *wifi, const u8 *payload,
			   size_t size)
{
	static const u8 apple[3] = { 0x00, 0x17, 0xf2 };
	const u8 *frame = payload + 0x60, *tlv, *end = payload + size;
	struct awdl_sync_info sync = {};
	struct awdl_peer *peer = NULL;
	bool has_sync = false;
	u32 phy_tx, target_tx;
	unsigned int i;

	if (size < 0x60 + 24 + AWDL_AIR_HDR || frame[0] != 0xd0 ||
	    frame[24] != 0x7f || memcmp(frame + 25, apple, 3) ||
	    frame[28] != 0x08)
		return;
	for (i = 0; i < AWDL_PEERS; i++) {
		struct awdl_peer *p = &wifi->awdl_peers[i];

		if (p->frames && ether_addr_equal(p->mac, frame + 10)) {
			peer = p;
			break;
		}
		if (!peer || !p->frames ||
		    (peer->frames && time_before(p->seen, peer->seen)))
			peer = p;
	}
	if (!peer->frames || !ether_addr_equal(peer->mac, frame + 10)) {
		memset(peer, 0, sizeof(*peer));
		ether_addr_copy(peer->mac, frame + 10);
	}
	peer->seen = jiffies;
	peer->frames++;
	peer->rssi = max_t(s8, payload[0x16], payload[0x17]);
	/*
	 * For the host election: the frame's firmware time (radiotap TSFT
	 * at +8 of the metadata, low 32 bits) and TX delay (PHY TX time -
	 * target TX time in the AWDL header, as IO80211's sync contention).
	 */
	sync.tsf = get_unaligned_le32(payload + 8);
	phy_tx = get_unaligned_le32(frame + 24 + 8);
	target_tx = get_unaligned_le32(frame + 24 + 12);
	if (phy_tx && target_tx && (s32)(phy_tx - target_tx) > 0)
		sync.tx_delay = phy_tx - target_tx;
	for (tlv = frame + 24 + AWDL_AIR_HDR; tlv + 3 <= end;
	     tlv += 3 + get_unaligned_le16(tlv + 1)) {
		u16 len = get_unaligned_le16(tlv + 1);
		const u8 *v = tlv + 3;

		if (v + len > end)
			break;
		if (tlv[0] < 32)
			peer->tlv_types |= BIT(tlv[0]);
		has_sync |= awdl_sync_tlv(&sync, tlv[0], v, len);
		if (tlv[0] == AWDL_AIR_SEQUENCE && len >= 6) {
			peer->seq_len = min_t(u16, len, AWDL_SEQUENCE_MAX);
			memcpy(peer->seq, v, peer->seq_len);
		} else if (tlv[0] == 0x0c && len >= 2) {
			peer->dps_flags = get_unaligned_le16(v);
			peer->has_dps = true;
		} else if (tlv[0] == AWDL_AIR_EDR && len >= AWDL_EDR_SIZE) {
			memcpy(peer->edr, v, AWDL_EDR_SIZE);
			peer->has_edr = true;
		} else if (tlv[0] == AWDL_AIR_IE_CONTAINER) {
			const u8 *ie;

			for (ie = v; ie + 2 <= v + len && ie + 2 + ie[1] <= v + len;
			     ie += 2 + ie[1])
				if (ie[0] == WLAN_EID_VHT_CAPABILITY &&
				    ie[1] == AWDL_VHT_IE_SIZE - 2) {
					memcpy(peer->vht, ie, AWDL_VHT_IE_SIZE);
					peer->has_vht = true;
				}
		}
	}
	if (has_sync) {
		peer->sync = sync;
		peer->sync_seen = jiffies;
	}
}

/* aci_debug: keep the last ACI_EVENT_LOG firmware events, header included. */
static void aci_event_record(struct centauri_t6050_wifi *wifi, const u8 *packet,
			     u16 size, u32 command, u16 status)
{
	struct aci_event_record *e =
		&wifi->aci_events[wifi->aci_event_count % ACI_EVENT_LOG];

	e->id = command;
	e->status = status;
	e->size = size - 24;
	memcpy(e->header, packet, 24);
	memset(e->data, 0, sizeof(e->data));
	memcpy(e->data, packet + 24, min_t(size_t, size - 24, sizeof(e->data)));
	wifi->aci_event_count++;
}

static void aci_frame_record(struct centauri_t6050_wifi *wifi, const u8 *packet,
			     u16 size)
{
	struct aci_frame_record *f =
		&wifi->aci_frames[wifi->aci_frame_count % ACI_FRAME_LOG];

	f->size = size - 24;
	memcpy(f->header, packet, 24);
	memset(f->data, 0, sizeof(f->data));
	memcpy(f->data, packet + 24, min_t(size_t, size - 24, sizeof(f->data)));
	wifi->aci_frame_count++;
}

/*
 * aci_debug, once per firmware run, when the firmware is found out of its
 * running stage after the probe used another interface: what the host side
 * looked like. Only host memory is read (rings, index arrays, the driver's
 * own counters), never the N1. The lines go to the kernel log, which the
 * airdrop-9 runner streams off the Mac, because the N1 reset that follows
 * drops the debugfs logs.
 */
static void aci_halt_log(struct centauri_t6050_wifi *wifi, u32 stage)
{
	struct device *dev = &wifi->control->pdev->dev;
	unsigned int i, first;

	if (!READ_ONCE(aci_debug) || !wifi->aci_other_if ||
	    wifi->aci_halt_logged)
		return;
	wifi->aci_halt_logged = true;
	dev_info(dev,
		 "AWDL halt study: stage %#x, %d ms after the AWDL start (0 = not started)\n",
		 stage, wifi->aci_awdl_started ?
		 jiffies_to_msecs(jiffies - wifi->aci_awdl_started) : 0);
	dev_info(dev,
		 "AWDL halt study: control rings seen %u/%u/%u next %u/%u/%u posted %u/%u/%u\n",
		 wifi->rx_seen[2], wifi->rx_seen[3], wifi->rx_seen[4],
		 wifi->rx_next[2], wifi->rx_next[3], wifi->rx_next[4],
		 wifi->rx_head[2], wifi->rx_head[3], wifi->rx_head[4]);
	dev_info(dev,
		 "AWDL halt study: index arrays: CR head 0..4 %u %u %u %u %u, CR tail 0..4 %u %u %u %u %u, TR head 1..4 %u %u %u %u, TR tail 1..4 %u %u %u %u\n",
		 index_read(wifi, 0, 0), index_read(wifi, 0, 1),
		 index_read(wifi, 0, 2), index_read(wifi, 0, 3),
		 index_read(wifi, 0, 4), index_read(wifi, 2, 0),
		 index_read(wifi, 2, 1), index_read(wifi, 2, 2),
		 index_read(wifi, 2, 3), index_read(wifi, 2, 4),
		 index_read(wifi, 3, 1), index_read(wifi, 3, 2),
		 index_read(wifi, 3, 3), index_read(wifi, 3, 4),
		 index_read(wifi, 1, 1), index_read(wifi, 1, 2),
		 index_read(wifi, 1, 3), index_read(wifi, 1, 4));
	dev_info(dev,
		 "AWDL halt study: data rings open %#x: RX CR 207 head %u tail %u, RX TR 12 host %u fw %u; TX CR 192 head %u tail %u, TX TR 25 host %u fw %u\n",
		 wifi->data_rings_open, index_read(wifi, 0, 207),
		 index_read(wifi, 2, 207), index_read(wifi, 3, 12),
		 index_read(wifi, 1, 12), index_read(wifi, 0, 192),
		 index_read(wifi, 2, 192), index_read(wifi, 3, 25),
		 index_read(wifi, 1, 25));
	dev_info(dev,
		 "AWDL halt study: data RX received %u reposted %u bad %u (first refused at %u: %32ph); TX submitted %u completed %u failed %u bad %u\n",
		 wifi->data_rx_received, wifi->data_rx_reposted,
		 wifi->data_rx_bad, wifi->data_rx_bad_first_tail,
		 wifi->data_rx_bad_entry, wifi->data_tx_submitted,
		 wifi->data_tx_completed, wifi->data_tx_failed,
		 wifi->data_tx_bad);
	dev_info(dev,
		 "AWDL halt study: AWDL RX CR %u (%s) head %u tail %u, received %u bad %u\n",
		 AWDL_RX_CR,
		 wifi->data_rings_open & BIT(AWDL_RX_BIT) ? "open" : "not open",
		 index_read(wifi, 0, AWDL_RX_VECTOR),
		 index_read(wifi, 2, AWDL_RX_VECTOR), wifi->awdl_rx_received,
		 wifi->awdl_rx_bad);
	dev_info(dev,
		 "AWDL halt study: AWDL TX CR %u (%s) head %u tail %u, MC TR %u host %u fw %u, submitted %u completed %u bad %u\n",
		 AWDL_TX_CR,
		 wifi->data_rings_open & BIT(AWDL_TX_CR_BIT) ? "open" : "not open",
		 index_read(wifi, 0, AWDL_TX_CR_VECTOR),
		 index_read(wifi, 2, AWDL_TX_CR_VECTOR), AWDL_TR_FIRST,
		 index_read(wifi, 3, AWDL_TR_FIRST),
		 index_read(wifi, 1, AWDL_TR_FIRST),
		 wifi->awdl_tr[AWDL_TR_MC].submitted,
		 wifi->awdl_tr[AWDL_TR_MC].completed, wifi->awdl_tx_bad);
	first = wifi->aci_event_count > 8 ? wifi->aci_event_count - 8 : 0;
	for (i = first; i < wifi->aci_event_count; i++) {
		const struct aci_event_record *e =
			&wifi->aci_events[i % ACI_EVENT_LOG];

		dev_info(dev,
			 "AWDL halt study: event %u id %#x if %u t %u status %u size %u: %16ph\n",
			 i, e->id, e->header[ACI_HDR_IFIDX],
			 get_unaligned_le32(e->header + 4), e->status, e->size,
			 e->data);
	}
	first = wifi->aci_frame_count > 8 ? wifi->aci_frame_count - 8 : 0;
	for (i = first; i < wifi->aci_frame_count; i++) {
		const struct aci_frame_record *f =
			&wifi->aci_frames[i % ACI_FRAME_LOG];

		dev_info(dev,
			 "AWDL halt study: frame %u if %u t %u size %u: %32ph\n",
			 i, f->header[ACI_HDR_IFIDX],
			 get_unaligned_le32(f->header + 4), f->size,
			 f->data + 0x60);
	}
}

static void drain(struct centauri_t6050_wifi *wifi)
{
	unsigned int ring;
	bool posted = false;

	for (ring = 2; ring <= 4; ring++) {
		unsigned int budget = ring_size[ring];

		while (budget--) {
			u16 slot = wifi->rx_next[ring], size, status, sequence;
			u32 command, wire_command;
			u8 *descriptor = wifi->a.window + TR_BASE +
					 (ring - 1) * RING_SPAN + slot * 16;
			u8 *packet = wifi->a.window + rx_buffer[ring] +
				     slot * BUFFER_SIZE;

			if (!(READ_ONCE(descriptor[15]) & 4))
				break;
			dma_rmb();
			size = get_unaligned_le16(packet + 0x10);
			status = get_unaligned_le16(packet + 0xe);
			sequence = get_unaligned_le16(packet + 0x12);
			wire_command = get_unaligned_le32(packet + 0x14);
			command = wire_command & ~BIT(30);
			wifi->rx_seen[ring]++;
			WRITE_ONCE(wifi->rx_next[ring],
				   (slot + 1) % ring_size[ring]);
			if (size < 24 || size > BUFFER_SIZE)
				goto refill;
			if (ring == 4) {
				if (READ_ONCE(aci_debug) &&
				    packet[ACI_HDR_IFIDX] != ACI_IF_STATION)
					aci_frame_record(wifi, packet, size);
				if (packet[ACI_HDR_IFIDX] == AWDL_HW_INDEX &&
				    (READ_ONCE(awdl) >= AWDL_TX_UC ||
				     (READ_ONCE(awdl) && READ_ONCE(awdl_sync))))
					awdl_peer_note(wifi, packet + 24,
						       size - 24);
				if (packet[ACI_HDR_IFIDX] == ACI_IF_STATION ||
				    !wifi->aci_other_if)
					report_beacon(wifi, packet + 24,
						      size - 24);
			} else if (command & BIT(31)) {
				if (READ_ONCE(aci_debug))
					aci_event_record(wifi, packet, size,
							 command, status);
				if (packet[ACI_HDR_IFIDX] == AWDL_HW_INDEX &&
				    command == AWDL_EVENT_AW &&
				    size >= 24 + AWDL_AW_SIZE) {
					memcpy(wifi->awdl_aw, packet + 24,
					       AWDL_AW_SIZE);
					wifi->awdl_aw_count++;
				}
				if (packet[ACI_HDR_IFIDX] == AWDL_HW_INDEX &&
				    command == AWDL_EVENT_LINK_OP &&
				    size >= 24 + AWDL_LINK_OP_SIZE)
					awdl_link_event(wifi, packet + 24,
							status);
				/*
				 * Once the probe has used interface 1, 2 or 4,
				 * an event naming another interface is not
				 * the station's.
				 */
				if (wifi->aci_other_if &&
				    packet[ACI_HDR_IFIDX] != ACI_IF_STATION)
					goto refill;
				if (command == 0x80000030)
					wifi->channels_seen++;
				if (command == 0x80000005) {
					wifi->scans_done++;
					wifi->scan_status = status;
				}
				if (command == 0x80000000 && wifi->connecting) {
					wifi->connect_event = true;
					wifi->connect_status = status;
				}
				if (command == 0x80000003 ||
				    command == 0x80000004) {
					/*
					 * Whoever drains it, the link worker
					 * takes the link down: a data
					 * interrupt does not wake it.
					 */
					bool wake = wifi->connected &&
						    !wifi->disconnect_event &&
						    !READ_ONCE(wifi->stopping);

					/*
					 * Under the TX lock: a running TX
					 * batch ends before the event closes
					 * the ring to the next one.
					 */
					spin_lock_bh(&wifi->data_tx_lock);
					WRITE_ONCE(wifi->disconnect_event, true);
					spin_unlock_bh(&wifi->data_tx_lock);
					wifi->disconnect_status = status;
					if (wake)
						schedule_work(&wifi->link_work);
				}
				if (command == 0x80000004)
					wifi->disconnect_pending = false;

			} else {
				wifi->reply_valid = true;
				wifi->reply_sequence = sequence;
				wifi->reply_status = status;

				wifi->reply_command = wire_command;
				if (wifi->reply_buffer &&
				    sequence == wifi->reply_capture) {
					wifi->reply_size = size - 24;
					memcpy(wifi->reply_buffer, packet + 24,
					       min(wifi->reply_size,
						   wifi->reply_capacity));
				}
			}
refill:
			post_receive(wifi, ring, wifi->rx_head[ring]);
			wifi->rx_head[ring] =
				(wifi->rx_head[ring] + 1) % ring_size[ring];
			dma_wmb();
			index_write(wifi, 3, ring, wifi->rx_head[ring]);
			posted = true;
		}
	}
	completions(wifi);
	if (posted)
		writel(1, wifi->a.bar + 0x1004);
	data_kick(wifi);
}

/*
 * Close TX for good: under the TX lock, so a running TX batch ends before the
 * queue stops. Caller holds wifi->lock.
 */
static void data_tx_fail(struct centauri_t6050_wifi *wifi)
{
	spin_lock_bh(&wifi->data_tx_lock);
	WRITE_ONCE(wifi->command_failed, true);
	if (wifi->netdev)
		netif_stop_queue(wifi->netdev);
	/* No doorbell after the fault, not even one a batch still owes. */
	wifi->data_tx_doorbell = false;
	spin_unlock_bh(&wifi->data_tx_lock);
}

/* Caller holds wifi->lock. Unknown completion keeps DMA payloads owned. */
static void command_fault(struct centauri_t6050_wifi *wifi)
{
	data_tx_fail(wifi);
	wifi->configured = false;
	wifi->data_failed = true;
	if (smp_load_acquire(&wifi->irq_ready))
		schedule_work(&wifi->link_work);
}

static bool command_payload_consumed(struct centauri_t6050_wifi *wifi, u16 slot)
{
	if (slot >= ring_size[1] ||
	    index_read(wifi, 1, 1) != (slot + 1) % ring_size[1])
		return false;
	dma_rmb();
	return true;
}

/*
 * Send one command and wait for its reply. With a reply buffer, the reply's
 * payload is copied there (up to *reply_size bytes) and *reply_size becomes
 * the payload's length. If supplied, submitted records descriptor publication
 * and the doorbell, including commands that subsequently fail.
 */
static int command_reply(struct centauri_t6050_wifi *wifi, u32 id,
			 const void *payload, size_t size, void *reply,
			 size_t *reply_size, bool *submitted)
{
	u16 slot = wifi->command_head, sequence;
	int ret;
	u32 stage;
	u8 *packet, *descriptor;
	unsigned long deadline = jiffies + msecs_to_jiffies(1500);

	if (submitted)
		*submitted = false;
	/* The PCI link can go down after the host-sleep command. */
	if (wifi->host_sleep_sent)
		return -EHOSTDOWN;
	sequence = ++wifi->sequence;
	if (wifi->command_failed)
		return -EIO;
	if (size > BUFFER_SIZE - 24)
		return -EMSGSIZE;
	if ((slot + 1) % ring_size[1] == index_read(wifi, 1, 1)) {
		if (!wifi->pm_prepared)
			centauri_t6050_fault_report(wifi->control,
						    "command ring full");
		return -ENOSPC;
	}
	packet = wifi->a.window + TX_BUFFER + slot * BUFFER_SIZE;
	memset(packet, 0, 24 + size);
	put_unaligned_le16(24 + size, packet + 0x10);
	put_unaligned_le16(sequence, packet + 0x12);
	put_unaligned_le32(id, packet + 0x14);
	packet[ACI_HDR_IFIDX] = wifi->command_ifidx;
	if (size)
		memcpy(packet + 24, payload, size);
	descriptor = wifi->a.window + TR_BASE + slot * 16;
	put_unaligned_le32(1 | ((24 + size) << 8), descriptor);
	put_unaligned_le64(wifi->a.window_dma + TX_BUFFER + slot * BUFFER_SIZE,
			   descriptor + 4);
	put_unaligned_le32(slot + 1, descriptor + 12);
	dma_wmb();
	wifi->command_head = (slot + 1) % ring_size[1];
	/* Publishing the producer index may transfer ownership before the doorbell. */
	if (submitted)
		*submitted = true;
	index_write(wifi, 3, 1, wifi->command_head);
	wifi->reply_valid = false;
	wifi->reply_buffer = reply;
	wifi->reply_capacity = reply ? *reply_size : 0;
	wifi->reply_capture = sequence;
	wifi->reply_size = 0;
	dma_wmb();
	writel(1, wifi->a.bar + 0x1004);
	do {
		if (READ_ONCE(wifi->stopping) ||
		    READ_ONCE(wifi->control->removing)) {
			command_fault(wifi);
			ret = -ECANCELED;
			goto out;
		}
		drain(wifi);
		stage = readl(wifi->a.bar + 8);
		if (stage != 2) {
			dev_err(&wifi->control->pdev->dev,
				"Wi-Fi command %#x lost transport: stage=%#x sequence=%u rx=%u\n",
				id, stage, sequence, wifi->rx_seen[2]);
			command_fault(wifi);
			aci_halt_log(wifi, stage);
			if (!wifi->pm_prepared)
				centauri_t6050_fault_report(wifi->control,
							    "command: Alpha stage");
			ret = -EIO;
			goto out;
		}

		if (wifi->reply_valid && wifi->reply_sequence == sequence &&
		    (wifi->reply_command & ~BIT(30)) == id) {
			ret = 0;
			if (wifi->reply_status) {
				dev_dbg(&wifi->control->pdev->dev,
					"Wi-Fi command %#x: firmware status %u\n",
					id, wifi->reply_status);
				ret = -EREMOTEIO;
			}
			if (reply)
				*reply_size = wifi->reply_size;
			goto out;
		}
		usleep_range(500, 1000);
	} while (time_before(jiffies, deadline));
	dev_err(&wifi->control->pdev->dev,
		"Wi-Fi command %#x timed out (rx=%u)\n", id, wifi->rx_seen[2]);
	command_fault(wifi);
	if (!wifi->pm_prepared)
		centauri_t6050_fault_report(wifi->control, "command timeout");
	ret = -ETIMEDOUT;
out:
	wifi->reply_buffer = NULL;
	return ret;
}

static int command(struct centauri_t6050_wifi *wifi, u32 id, const void *payload,
		   size_t size)
{
	return command_reply(wifi, id, payload, size, NULL, NULL, NULL);
}

/* Caller holds wifi->lock; ret is what command() returned for the request. */
static void command_refused(struct centauri_t6050_wifi *wifi, const char *what,
			    int ret)
{
	if (ret == -EREMOTEIO)
		dev_warn(&wifi->control->pdev->dev,
			 "Wi-Fi %s refused: firmware status %u\n", what,
			 wifi->reply_status);
	else
		dev_warn(&wifi->control->pdev->dev, "Wi-Fi %s failed: %d\n",
			 what, ret);
}

static int station_configure(struct centauri_t6050_wifi *wifi, const u8 *address)
{
	u8 start[5 + 4 + 3 * ETH_ALEN] = { 0, 0x0b, 0, 0, 0 };
	size_t start_size = 5;
	int ret;

	ret = command(wifi, 1, address, ETH_ALEN);
	if (!ret)
		ret = command(wifi, 2, start, start_size);
	return ret;
}

/*
 * The firmware owns the radio's channel list and capabilities: system
 * commands 19 (the channels the hardware supports) and 8 (the system
 * capabilities) report them once the interface is configured. Kept as
 * read, in debugfs.
 */
static void firmware_report(struct centauri_t6050_wifi *wifi, u32 id, u8 *buffer,
			    struct debugfs_blob_wrapper *blob)
{
	size_t size = REPLY_SIZE;
	int ret;

	ret = command_reply(wifi, id, NULL, 0, buffer, &size, NULL);
	if (ret) {
		command_refused(wifi, id == 19 ? "channel list" : "capabilities",
				ret);
		size = 0;
	} else if (size > REPLY_SIZE) {
		dev_warn(&wifi->control->pdev->dev,
			 "Wi-Fi command %u reply of %zu bytes truncated\n", id,
			 size);
		size = REPLY_SIZE;
	}
	blob->data = buffer;
	blob->size = size;
}

/*
 * The channel list: a count, then one 4-byte entry per channel the current
 * country allows at each width: the channel number (the center channel for
 * 40-160 MHz), then the band in bits 0-1, the width (20 << n MHz) in bits 2-3
 * and the flags in bits 4-7, then two bytes this driver does not use (a
 * width mask and, on 6 GHz, power-mode bits). Scan requests take the same
 * band and flag bits.
 */
#define CHANNEL_PASSIVE BIT(4)
#define CHANNEL_RADAR BIT(6)

static const u8 *channel_entry(const u8 *list, size_t size, int band,
			       unsigned int width, unsigned int number)
{
	unsigned int count = size ? list[0] : 0, i, span = 2 * (1 << width) - 2;

	if (1 + 4 * count > size)
		count = size ? (size - 1) / 4 : 0;
	for (i = 0; i < count; i++) {
		const u8 *entry = list + 1 + 4 * i;

		if ((entry[1] & 3) != band || ((entry[1] >> 2) & 3) != width)
			continue;
		if (number + span >= entry[0] && number <= entry[0] + span)
			return entry;
	}
	return NULL;
}

/*
 * The firmware's list decides which channels exist and how: a band-plan
 * channel it leaves out is disabled, its flags mark the rest, and a width no
 * entry covers is not used. Applied over what cfg80211's regulatory domain
 * set, after every change of it (the notifier) and at bring-up.
 */
static void channels_apply(struct centauri_t6050_wifi *wifi)
{
	const u8 *list = wifi->hw_channels;
	size_t size = wifi->hw_channels_blob.size;
	unsigned int counted[3] = {}, i;

	if (!size)
		return;
	for (i = 0; i < CEN_CHANNELS; i++) {
		struct ieee80211_channel *channel = &wifi->channels[i];
		int band = firmware_band(channel->band);
		const u8 *entry = channel_entry(list, size, band, 0,
						channel->hw_value);

		if (!entry) {
			channel->flags |= IEEE80211_CHAN_DISABLED;
			continue;
		}
		if (entry[1] & CHANNEL_PASSIVE)
			channel->flags |= IEEE80211_CHAN_NO_IR;
		if (entry[1] & CHANNEL_RADAR)
			channel->flags |= IEEE80211_CHAN_RADAR;
		if (!channel_entry(list, size, band, 1, channel->hw_value))
			channel->flags |= IEEE80211_CHAN_NO_HT40;
		if (!channel_entry(list, size, band, 2, channel->hw_value))
			channel->flags |= IEEE80211_CHAN_NO_80MHZ;
		/* 320 MHz spans two 160 MHz channels: none without 160. */
		if (!channel_entry(list, size, band, 3, channel->hw_value))
			channel->flags |= IEEE80211_CHAN_NO_160MHZ |
					  IEEE80211_CHAN_NO_320MHZ;
		if (!(channel->flags & IEEE80211_CHAN_DISABLED))
			counted[band]++;
	}
	dev_info(&wifi->control->pdev->dev,
		 "Wi-Fi firmware channels: 2.4 GHz %u, 5 GHz %u, 6 GHz %u (%u entries)\n",
		 counted[0], counted[1], counted[2], list[0]);
}

static void country_set(struct centauri_t6050_wifi *wifi, const u8 country[3])
{
	int ret = command(wifi, 9, country, 3);

	if (ret)
		dev_err(&wifi->control->pdev->dev,
			"firmware country update failed: %d\n", ret);
	else
		firmware_report(wifi, 19, wifi->hw_channels,
				&wifi->hw_channels_blob);
}

/*
 * The size of the PPE thresholds of an EHT capabilities element whose MCS map
 * field holds @mcs bytes, or -1 when the element is not exactly the size its
 * fields give.
 */
static int eht_elem_ppe_size(const u8 *elem, unsigned int mcs)
{
	const struct ieee80211_eht_cap_elem_fixed *fixed =
		(const void *)(elem + 3);
	unsigned int len = elem[1] - 1, ppe = 0;

	if (len < sizeof(*fixed) + mcs)
		return -1;
	if (fixed->phy_cap_info[5] & IEEE80211_EHT_PHY_CAP5_PPE_THRESHOLD_PRESENT) {
		if (len < sizeof(*fixed) + mcs + 2)
			return -1;
		ppe = ieee80211_eht_ppe_size(get_unaligned_le16(elem + 3 +
								sizeof(*fixed) +
								mcs),
					     fixed->phy_cap_info);
	}
	return len == sizeof(*fixed) + mcs + ppe ? ppe : -1;
}

/*
 * Read an EHT capabilities element against the HE capabilities it came with.
 * The size of its MCS map field follows the 5 and 6 GHz channel widths (80,
 * 160 and 320 MHz, or a 20 MHz-only map without any). Without a 5 or 6 GHz
 * width it follows 40 MHz on 2.4 GHz instead, when HE lists that, whose map
 * has the layout of the 80 MHz one. Only an element of exactly the size its
 * fields give, with widths that build on each other and with spatial streams
 * both ways in its base MCS range, is taken. Returns the size of the MCS map field, or 0 when
 * the element is not usable.
 */
static unsigned int eht_caps_from_elem(const struct ieee80211_he_cap_elem *he,
				       const u8 *elem,
				       struct ieee80211_sta_eht_cap *eht)
{
	const struct ieee80211_eht_cap_elem_fixed *fixed =
		(const void *)(elem + 3);
	const u8 *map = elem + 3 + sizeof(*fixed);
	struct ieee80211_he_cap_elem he_5ghz = *he;
	unsigned int mcs;
	u8 width;
	int ppe;

	he_5ghz.phy_cap_info[0] &=
		~(IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_40MHZ_IN_2G |
		  IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_RU_MAPPING_IN_2G);
	width = he_5ghz.phy_cap_info[0];
	if ((width & IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_160MHZ_IN_5G &&
	     !(width & IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_40MHZ_80MHZ_IN_5G)) ||
	    (fixed->phy_cap_info[0] & IEEE80211_EHT_PHY_CAP0_320MHZ_IN_6GHZ &&
	     !(width & IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_160MHZ_IN_5G)))
		return 0;
	mcs = ieee80211_eht_mcs_nss_size(&he_5ghz, fixed, false);
	/* No 5 or 6 GHz width: 40 MHz on 2.4 GHz picks the 80 MHz layout. */
	if (mcs == 4 &&
	    he->phy_cap_info[0] & IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_40MHZ_IN_2G)
		mcs = 3;
	ppe = eht_elem_ppe_size(elem, mcs);
	/* MCS 0-7 in the 20 MHz-only map, MCS 0-9 in the others. */
	if (ppe < 0 || ppe > sizeof(eht->eht_ppe_thres) ||
	    !(map[0] & IEEE80211_EHT_MCS_NSS_RX) ||
	    !(map[0] & IEEE80211_EHT_MCS_NSS_TX))
		return 0;

	memset(eht, 0, sizeof(*eht));
	eht->has_eht = true;
	eht->eht_cap_elem = *fixed;
	memcpy(&eht->eht_mcs_nss_supp, map, mcs);
	memcpy(eht->eht_ppe_thres, map + mcs, ppe);
	return mcs;
}

/*
 * Fit the firmware's EHT capabilities to band @band (0 for 2.4 GHz, 1 for 5,
 * 2 for 6): 160 MHz only where the band's HE capabilities list it, the MCS
 * maps of the widths left, the 6 GHz duplicate mode on 6 GHz only and the
 * maximum MPDU length on 2.4 GHz only (5 and 6 GHz take it from VHT and HE).
 * No band gets 320 MHz: the channel list (channels_apply()) describes widths
 * up to 160 MHz, so it cannot say which 6 GHz channels take 320 MHz. A band
 * whose map layout the element does not carry (20 MHz only against a wider
 * one) gets no EHT.
 */
static void eht_band_caps(struct ieee80211_sband_iftype_data *data,
			  const struct ieee80211_sta_eht_cap *base,
			  unsigned int base_mcs, unsigned int band)
{
	struct ieee80211_sta_eht_cap *eht = &data->eht_cap;
	u8 *phy = eht->eht_cap_elem.phy_cap_info;
	bool narrow, base_narrow = base_mcs == 4;
	unsigned int mcs;

	*eht = *base;
	phy[0] &= ~IEEE80211_EHT_PHY_CAP0_320MHZ_IN_6GHZ;
	phy[1] &= ~IEEE80211_EHT_PHY_CAP1_BEAMFORMEE_SS_320MHZ_MASK;
	phy[2] &= ~IEEE80211_EHT_PHY_CAP2_SOUNDING_DIM_320MHZ_MASK;
	phy[3] &= ~IEEE80211_EHT_PHY_CAP3_SOUNDING_DIM_320MHZ_MASK;
	phy[6] &= ~IEEE80211_EHT_PHY_CAP6_MCS15_SUPP_320MHZ;
	phy[7] &= ~(IEEE80211_EHT_PHY_CAP7_NON_OFDMA_UL_MU_MIMO_320MHZ |
		    IEEE80211_EHT_PHY_CAP7_MU_BEAMFORMER_320MHZ);
	if (band != 2)
		phy[6] &= ~IEEE80211_EHT_PHY_CAP6_EHT_DUP_6GHZ_SUPP;
	if (band != 0)
		eht->eht_cap_elem.mac_cap_info[0] &=
			~IEEE80211_EHT_MAC_CAP0_MAX_MPDU_LEN_MASK;
	if (!(data->he_cap.he_cap_elem.phy_cap_info[0] &
	      IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_160MHZ_IN_5G)) {
		phy[1] &= ~IEEE80211_EHT_PHY_CAP1_BEAMFORMEE_SS_160MHZ_MASK;
		phy[2] &= ~IEEE80211_EHT_PHY_CAP2_SOUNDING_DIM_160MHZ_MASK;
		phy[6] &= ~IEEE80211_EHT_PHY_CAP6_MCS15_SUPP_160MHZ;
		phy[7] &= ~(IEEE80211_EHT_PHY_CAP7_NON_OFDMA_UL_MU_MIMO_160MHZ |
			    IEEE80211_EHT_PHY_CAP7_MU_BEAMFORMER_160MHZ);
	}
	mcs = ieee80211_eht_mcs_nss_size(&data->he_cap.he_cap_elem,
					 &eht->eht_cap_elem, false);
	narrow = mcs == 4;
	if (narrow != base_narrow || mcs > base_mcs) {
		memset(eht, 0, sizeof(*eht));
		return;
	}
	memset((u8 *)&eht->eht_mcs_nss_supp + mcs, 0,
	       sizeof(eht->eht_mcs_nss_supp) - mcs);
}

/*
 * The station's HT, VHT, HE and EHT capabilities as the firmware reports them
 * (system command 8): the HT element at offset 87 of TLV 262, the VHT element
 * (TLV 0xbf) and the HE and EHT capabilities elements (TLV 0xff each). HT
 * applies to 2.4 and 5 GHz, VHT to 5 GHz and HE to all three bands, without
 * 40 MHz on 2.4 GHz where the firmware does not list it and without 160 MHz
 * there. EHT follows HE, without 320 MHz. The 6 GHz band capabilities come
 * from the VHT element. A band keeps what it has when its element is
 * missing; without HE, 6 GHz is not registered and EHT is ignored.
 */
static bool band_caps_from_firmware(struct centauri_t6050_wifi *wifi)
{
	const u8 *caps = wifi->system_caps;
	const u8 *ht_elem = NULL, *vht_elem = NULL, *he_elem = NULL;
	const u8 *eht_elem = NULL;
	size_t size = wifi->system_caps_blob.size, pos = 0, mcs, ppe;
	struct ieee80211_sta_he_cap base_he = {};
	struct ieee80211_sta_eht_cap base_eht = {};
	unsigned int band, eht_mcs = 0;
	u32 vht_cap = 0;
	u8 ampdu_density = 0;

	while (pos + 4 <= size) {
		u16 tag = get_unaligned_le16(caps + pos);
		u16 length = get_unaligned_le16(caps + pos + 2);
		const u8 *value = caps + pos + 4;

		if (length > size - pos - 4)
			break;
		if (tag == 262 &&
		    length >= 87 + 2 + sizeof(struct ieee80211_ht_cap) &&
		    value[87] == WLAN_EID_HT_CAPABILITY &&
		    value[88] == sizeof(struct ieee80211_ht_cap))
			ht_elem = value + 87;
		if (tag == WLAN_EID_VHT_CAPABILITY &&
		    length >= 2 + sizeof(struct ieee80211_vht_cap) &&
		    value[0] == WLAN_EID_VHT_CAPABILITY &&
		    value[1] == sizeof(struct ieee80211_vht_cap))
			vht_elem = value;
		if (tag == WLAN_EID_EXTENSION && length >= 3 + 6 + 11 + 4 &&
		    value[0] == WLAN_EID_EXTENSION && value[1] == length - 2 &&
		    value[2] == WLAN_EID_EXT_HE_CAPABILITY &&
		    ieee80211_he_capa_size_ok(value + 3, value[1] - 1))
			he_elem = value;
		if (tag == WLAN_EID_EXTENSION &&
		    length >= 3 + sizeof(struct ieee80211_eht_cap_elem_fixed) &&
		    value[0] == WLAN_EID_EXTENSION && value[1] == length - 2 &&
		    value[2] == WLAN_EID_EXT_EHT_CAPABILITY)
			eht_elem = value;
		pos += 4 + length;
	}

	if (ht_elem) {
		const struct ieee80211_ht_cap *ht =
			(const struct ieee80211_ht_cap *)(ht_elem + 2);
		struct ieee80211_sta_ht_cap ht_cap = {
			.ht_supported = true,
			.cap = le16_to_cpu(ht->cap_info),
			.ampdu_factor = ht->ampdu_params_info &
					IEEE80211_HT_AMPDU_PARM_FACTOR,
			.ampdu_density = FIELD_GET(IEEE80211_HT_AMPDU_PARM_DENSITY,
						   ht->ampdu_params_info),
			.mcs = ht->mcs,
		};

		wifi->bands[0].ht_cap = ht_cap;
		wifi->bands[1].ht_cap = ht_cap;
		ampdu_density = ht_cap.ampdu_density;
	}

	if (vht_elem) {
		struct ieee80211_sta_vht_cap *vht = &wifi->bands[1].vht_cap;

		vht_cap = get_unaligned_le32(vht_elem + 2);
		vht->vht_supported = true;
		vht->cap = vht_cap;
		memcpy(&vht->vht_mcs, vht_elem + 6, sizeof(vht->vht_mcs));
	}

	if (!he_elem)
		return false;

	/*
	 * The MCS maps follow the fixed fields: 80 MHz always, 160 and 80+80
	 * only when the width set lists them (ieee80211_he_capa_size_ok()
	 * checked the length). A map the element leaves out is unsupported.
	 */
	memcpy(&base_he.he_cap_elem, he_elem + 3, sizeof(base_he.he_cap_elem));
	memset(&base_he.he_mcs_nss_supp, 0xff, sizeof(base_he.he_mcs_nss_supp));
	mcs = ieee80211_he_mcs_nss_size(&base_he.he_cap_elem);
	memcpy(&base_he.he_mcs_nss_supp,
	       he_elem + 3 + sizeof(base_he.he_cap_elem), mcs);
	ppe = he_elem[1] - 1 - sizeof(base_he.he_cap_elem) - mcs;
	if (base_he.he_cap_elem.phy_cap_info[6] &
	    IEEE80211_HE_PHY_CAP6_PPE_THRESHOLD_PRESENT)
		memcpy(base_he.ppe_thres,
		       he_elem + 3 + sizeof(base_he.he_cap_elem) + mcs,
		       min(ppe, sizeof(base_he.ppe_thres)));
	base_he.has_he = true;
	if (eht_elem)
		eht_mcs = eht_caps_from_elem(&base_he.he_cap_elem, eht_elem,
					     &base_eht);

	for (band = 0; band < ARRAY_SIZE(wifi->iftype_data); band++) {
		struct ieee80211_sband_iftype_data *data =
			&wifi->iftype_data[band];
		struct ieee80211_he_mcs_nss_supp *he_mcs =
			&data->he_cap.he_mcs_nss_supp;

		memset(data, 0, sizeof(*data));
		data->types_mask = BIT(NL80211_IFTYPE_STATION);
		data->he_cap = base_he;
		if (band == 0) {
			u8 *phy = data->he_cap.he_cap_elem.phy_cap_info;

			/* Nothing wider than 40 MHz exists on 2.4 GHz. */
			phy[0] &= IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_40MHZ_IN_2G |
				  IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_RU_MAPPING_IN_2G;
			phy[1] &= ~IEEE80211_HE_PHY_CAP1_PREAMBLE_PUNC_RX_MASK;
			phy[4] &= ~IEEE80211_HE_PHY_CAP4_BEAMFORMEE_MAX_STS_ABOVE_80MHZ_MASK;
			phy[5] &= ~IEEE80211_HE_PHY_CAP5_BEAMFORMEE_NUM_SND_DIM_ABOVE_80MHZ_MASK;
			phy[8] &= ~(IEEE80211_HE_PHY_CAP8_20MHZ_IN_160MHZ_HE_PPDU |
				    IEEE80211_HE_PHY_CAP8_80MHZ_IN_160MHZ_HE_PPDU);
			he_mcs->rx_mcs_160 = cpu_to_le16(0xffff);
			he_mcs->tx_mcs_160 = cpu_to_le16(0xffff);
			he_mcs->rx_mcs_80p80 = cpu_to_le16(0xffff);
			he_mcs->tx_mcs_80p80 = cpu_to_le16(0xffff);
		} else {
			data->he_cap.he_cap_elem.phy_cap_info[0] &=
				~(IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_40MHZ_IN_2G |
				  IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_RU_MAPPING_IN_2G);
		}
		if (band == 2)
			data->he_6ghz_capa.capa = cpu_to_le16(
				u16_encode_bits(ampdu_density,
						IEEE80211_HE_6GHZ_CAP_MIN_MPDU_START) |
				u16_encode_bits(u32_get_bits(vht_cap,
							     IEEE80211_VHT_CAP_MAX_A_MPDU_LENGTH_EXPONENT_MASK),
						IEEE80211_HE_6GHZ_CAP_MAX_AMPDU_LEN_EXP) |
				u16_encode_bits(vht_cap & IEEE80211_VHT_CAP_MAX_MPDU_MASK,
						IEEE80211_HE_6GHZ_CAP_MAX_MPDU_LEN) |
				u16_encode_bits(WLAN_HT_CAP_SM_PS_DISABLED,
						IEEE80211_HE_6GHZ_CAP_SM_PS) |
				(vht_cap & IEEE80211_VHT_CAP_RX_ANTENNA_PATTERN ?
					 IEEE80211_HE_6GHZ_CAP_RX_ANTPAT_CONS : 0) |
				(vht_cap & IEEE80211_VHT_CAP_TX_ANTENNA_PATTERN ?
					 IEEE80211_HE_6GHZ_CAP_TX_ANTPAT_CONS : 0));
		if (eht_mcs)
			eht_band_caps(data, &base_eht, eht_mcs, band);
		_ieee80211_set_sband_iftype_data(&wifi->bands[band], data, 1);
	}
	return true;
}

static void firmware_reports(struct centauri_t6050_wifi *wifi)
{
	firmware_report(wifi, 19, wifi->hw_channels, &wifi->hw_channels_blob);
	firmware_report(wifi, 8, wifi->system_caps, &wifi->system_caps_blob);
	dev_info(&wifi->control->pdev->dev,
		 "Wi-Fi firmware channel list: %lu bytes, capabilities: %lu bytes\n",
		 wifi->hw_channels_blob.size, wifi->system_caps_blob.size);
}

/* The band plan, with the firmware's legacy rates (CCK on 2.4 GHz only). */
static void bands_init(struct centauri_t6050_wifi *wifi)
{
	unsigned int i, n = 0, c;

	for (i = 0; i < ARRAY_SIZE(band_plan); i++) {
		enum nl80211_band band = band_plan[i].band;
		struct ieee80211_supported_band *sband =
			&wifi->bands[firmware_band(band)];

		if (!sband->channels)
			sband->channels = wifi->channels + n;
		for (c = band_plan[i].first; c <= band_plan[i].last;
		     c += band_plan[i].step) {
			wifi->channels[n].band = band;
			wifi->channels[n].hw_value = c;
			wifi->channels[n].center_freq =
				ieee80211_channel_to_frequency(c, band);
			sband->n_channels++;
			n++;
		}
		sband->band = band;
		sband->bitrates = band == NL80211_BAND_2GHZ ? rates : rates + 4;
		sband->n_bitrates = band == NL80211_BAND_2GHZ ?
					    ARRAY_SIZE(rates) :
					    ARRAY_SIZE(rates) - 4;
	}
	wifi->wiphy->bands[NL80211_BAND_2GHZ] = &wifi->bands[0];
	wifi->wiphy->bands[NL80211_BAND_5GHZ] = &wifi->bands[1];
	if (band_caps_from_firmware(wifi)) {
		wifi->wiphy->bands[NL80211_BAND_6GHZ] = &wifi->bands[2];
	} else {
		dev_warn(&wifi->control->pdev->dev,
			 "Wi-Fi: no HE capabilities from the firmware; no 6 GHz band\n");
	}
}

static int radio_start(struct centauri_t6050_wifi *wifi)
{
	unsigned int ring, slot;
	int ret;

	for (ring = 1; ring <= 4; ring++) {
		ret = open_pair(wifi, ring);
		if (ret)
			return ret;
	}
	for (ring = 2; ring <= 4; ring++) {
		for (slot = 0; slot < ring_size[ring] - 1; slot++)
			post_receive(wifi, ring, slot);
		wifi->rx_head[ring] = ring_size[ring] - 1;
		dma_wmb();
		index_write(wifi, 3, ring, ring_size[ring] - 1);
	}
	dma_wmb();
	writel(1, wifi->a.bar + 0x1004);
	msleep(400);
	ret = command(wifi, 0, NULL, 0);
	if (!ret)
		ret = station_configure(wifi, wifi->netdev->dev_addr);
	if (ret)
		return ret;
	msleep(1000);
	firmware_reports(wifi);
	wifi->configured = !wifi->command_failed;
	return wifi->configured ? 0 : -EIO;
}

#define CEN_SCAN_CHANNELS_MAX 59
/*
 * The scan header's dwell fields, in ms: the least and the most time on an
 * active channel, then the time on a passive one. An AP that answers no probe
 * request is heard only by its beacon, one every 102.4 ms on most networks,
 * so an active channel may take as long as a passive one.
 */
#define SCAN_ACTIVE_MIN_MS 40
#define SCAN_LISTEN_MS 110

static bool scan_transport_stopped(struct centauri_t6050_wifi *wifi)
{
	u32 stage;

	if (READ_ONCE(wifi->stopping) || wifi->command_failed ||
	    wifi->host_sleep_sent)
		return true;
	stage = readl(wifi->a.bar + 8);
	if (stage != 2) {
		if (!wifi->stage_fault_logged) {
			wifi->stage_fault_logged = true;
			dev_err(&wifi->control->pdev->dev,
				"Wi-Fi Alpha firmware stopped during scan: stage=%#x\n",
				stage);
		}
		aci_halt_log(wifi, stage);
		if (!wifi->pm_prepared)
			centauri_t6050_fault_report(wifi->control,
						    "scan: Alpha stage");
		return true;
	}
	return false;
}

static int scan_stop_chunk(struct centauri_t6050_wifi *wifi, u32 done)
{
	unsigned long deadline;
	int ret;

	lockdep_assert_held(&wifi->lock);
	if (scan_transport_stopped(wifi))
		return -EIO;
	ret = command(wifi, 65537, NULL, 0);
	if (wifi->scans_done != done)
		return 0;
	if (ret == -EREMOTEIO && wifi->reply_status == 342)
		return 0;
	if (ret)
		return ret;
	deadline = jiffies + msecs_to_jiffies(1000);
	do {
		if (scan_transport_stopped(wifi))
			return -EIO;
		drain(wifi);
		if (wifi->scans_done != done)
			return 0;
		mutex_unlock(&wifi->lock);
		usleep_range(1000, 2000);
		mutex_lock(&wifi->lock);
	} while (time_before(jiffies, deadline));
	if (scan_transport_stopped(wifi))
		return -EIO;
	drain(wifi);
	return wifi->scans_done != done ? 0 : -ETIMEDOUT;
}

static int scan_profile27(struct centauri_t6050_wifi *wifi)
{
	struct cfg80211_scan_request *request = wifi->scan_request;
	u8 scan[14 + 5 + 4 * CEN_SCAN_CHANNELS_MAX + 9 + 4 + 2 + 32];
	unsigned int next = 0;

	if (!request || !request->n_channels || request->n_ssids > 1)
		return -EINVAL;
	while (next < request->n_channels) {
		u8 channels[1 + 4 * CEN_SCAN_CHANNELS_MAX] = {};
		u8 options[5] = { 0, 0, 1, 0, 0 };
		unsigned int count = 0;
		u32 done = wifi->scans_done;
		size_t size = 14;
		unsigned long deadline;
		int ret;

		if (scan_transport_stopped(wifi))
			return -EIO;
		if (READ_ONCE(wifi->scan_abort))
			return -ECANCELED;
		memset(scan, 0, sizeof(scan));
		scan[0] = (++wifi->scan_sequence) & 0x1f;
		scan[3] = 0x80;
		scan[5] = 2;
		scan[7] = 0x10;

		put_unaligned_le16(SCAN_ACTIVE_MIN_MS, scan + 8);
		put_unaligned_le16(SCAN_LISTEN_MS, scan + 10);
		put_unaligned_le16(SCAN_LISTEN_MS, scan + 12);
		while (next < request->n_channels &&
		       count < CEN_SCAN_CHANNELS_MAX) {
			struct ieee80211_channel *channel =
				request->channels[next++];
			unsigned int number;
			int band;

			if (channel->flags & IEEE80211_CHAN_DISABLED)
				continue;
			band = firmware_band(channel->band);
			if (band < 0)
				return band;
			number = ieee80211_frequency_to_channel(
				channel->center_freq);
			if (!number || number > 255)
				return -EINVAL;
			channels[1 + 4 * count] = number;
			channels[2 + 4 * count] = band;
			/* Flagged as in the firmware's channel list: listen only. */
			if (channel->flags &
			    (IEEE80211_CHAN_NO_IR | IEEE80211_CHAN_RADAR))
				channels[2 + 4 * count] |= CHANNEL_PASSIVE;
			if (channel->flags & IEEE80211_CHAN_RADAR)
				channels[2 + 4 * count] |= CHANNEL_RADAR;
			count++;
		}
		if (!count)
			continue;
		channels[0] = count;
		put_unaligned_le16(260, scan + size);
		put_unaligned_le16(1 + 4 * count, scan + size + 2);
		memcpy(scan + size + 4, channels, 1 + 4 * count);
		size += 5 + 4 * count;
		put_unaligned_le16(357, scan + size);
		put_unaligned_le16(sizeof(options), scan + size + 2);
		memcpy(scan + size + 4, options, sizeof(options));
		size += 4 + sizeof(options);
		if (request->n_ssids) {
			const struct cfg80211_ssid *ssid = &request->ssids[0];

			if (ssid->ssid_len > 32)
				return -EINVAL;

			scan[2] = !!ssid->ssid_len;
			put_unaligned_le16(258, scan + size);
			put_unaligned_le16(2 + ssid->ssid_len, scan + size + 2);
			scan[size + 4] = ssid->ssid_len ? 5 : 4;
			scan[size + 5] = ssid->ssid_len;
			memcpy(scan + size + 6, ssid->ssid, ssid->ssid_len);
			size += 6 + ssid->ssid_len;
		}
		ret = command(wifi, 65551, scan, size);
		if (ret) {
			command_refused(wifi, "scan", ret);
			return ret;
		}
		deadline = jiffies +
			   msecs_to_jiffies(max(8000U, count * 220 + 2000));
		do {
			if (scan_transport_stopped(wifi))
				return -EIO;
			drain(wifi);
			if (wifi->scans_done != done)
				break;
			if (READ_ONCE(wifi->scan_abort)) {
				ret = scan_stop_chunk(wifi, done);
				return ret == -EIO ? -EIO : -ECANCELED;
			}
			mutex_unlock(&wifi->lock);
			usleep_range(1000, 2000);
			mutex_lock(&wifi->lock);
		} while (time_before(jiffies, deadline));
		if (wifi->scans_done == done) {
			if (scan_transport_stopped(wifi))
				return -EIO;
			drain(wifi);
		}
		if (wifi->scans_done == done) {
			dev_warn(&wifi->control->pdev->dev,
				 "Wi-Fi scan of %u channels: no completion event\n",
				 count);
			ret = scan_stop_chunk(wifi, done);
			return ret == -EIO ? -EIO : -ETIMEDOUT;
		}
		if (wifi->scan_status)
			dev_warn(&wifi->control->pdev->dev,
				 "Wi-Fi scan of %u channels ended with firmware status %u\n",
				 count, wifi->scan_status);
		if (READ_ONCE(wifi->scan_abort))
			return -ECANCELED;
	}
	return 0;
}

static void scan_worker(struct work_struct *work)
{
	struct centauri_t6050_wifi *wifi =
		container_of(work, struct centauri_t6050_wifi, scan_work);
	struct cfg80211_scan_info info = {};
	struct cfg80211_scan_request *request;
	int ret = 0;

	mutex_lock(&wifi->lock);
	if (READ_ONCE(wifi->scan_abort) || READ_ONCE(wifi->stopping)) {
		ret = -ECANCELED;
		goto completed;
	}
	{
		ret = scan_profile27(wifi);
		goto completed;
	}
completed:
	info.aborted = !!ret || READ_ONCE(wifi->scan_abort) ||
		       READ_ONCE(wifi->stopping);
	request = wifi->scan_request;
	wifi->scan_request = NULL;
	mutex_unlock(&wifi->lock);
	if (request)
		cfg80211_scan_done(request, &info);
}

static int wifi_scan(struct wiphy *wiphy, struct cfg80211_scan_request *request)
{
	struct centauri_t6050_wifi *wifi =
		*(struct centauri_t6050_wifi **)wiphy_priv(wiphy);
	int ret = 0;

	mutex_lock(&wifi->lock);
	if (READ_ONCE(wifi->stopping))
		ret = -ENODEV;
	else if (wifi->command_failed)
		ret = -EIO;
	else if (!wifi->configured)
		ret = -ENETDOWN;
	else if (wifi->scan_request || wifi->connecting ||
		 wifi->disconnect_pending)
		ret = -EBUSY;
	else {
		WRITE_ONCE(wifi->scan_abort, false);
		wifi->scan_request = request;
		schedule_work(&wifi->scan_work);
	}
	mutex_unlock(&wifi->lock);
	return ret;
}

static void wifi_abort_scan(struct wiphy *wiphy, struct wireless_dev *wdev)
{
	struct centauri_t6050_wifi *wifi =
		*(struct centauri_t6050_wifi **)wiphy_priv(wiphy);

	if (wdev == &wifi->wdev)
		WRITE_ONCE(wifi->scan_abort, true);
}

static void cancel_scan(struct centauri_t6050_wifi *wifi)
{
	struct cfg80211_scan_info info = { .aborted = true };
	struct cfg80211_scan_request *request;

	WRITE_ONCE(wifi->scan_abort, true);
	cancel_work_sync(&wifi->scan_work);
	mutex_lock(&wifi->lock);
	request = wifi->scan_request;
	wifi->scan_request = NULL;
	mutex_unlock(&wifi->lock);

	if (request)
		cfg80211_scan_done(request, &info);
}

static void cancel_connect_locked(struct centauri_t6050_wifi *wifi)
{
	if (!wifi->connecting)
		return;
	wifi->connecting = false;
	WRITE_ONCE(wifi->connected, false);
	memzero_explicit(wifi->connect_payload, sizeof(wifi->connect_payload));
	cfg80211_connect_timeout(wifi->netdev, wifi->bssid, wifi->request_ie,
				 wifi->request_ie_size, GFP_KERNEL,
				 NL80211_TIMEOUT_UNSPECIFIED);
}

static int rsn_caps_offset(const u8 *body, size_t size)
{
	size_t offset = 6;
	u16 count;
	unsigned int i;

	for (i = 0; i < 2; i++) {
		if (offset + 2 > size)
			return -EINVAL;
		count = get_unaligned_le16(body + offset);
		offset += 2 + 4 * count;
		if (offset > size)
			return -EINVAL;
	}
	return offset + 2 <= size ? offset : -EINVAL;
}

/* The offset of the AKM list (its count) in an RSN element's body. */
static int rsn_akm_offset(const u8 *body, size_t size)
{
	size_t offset;
	u16 count;

	if (size < 8 || get_unaligned_le16(body) != 1)
		return -EINVAL;
	count = get_unaligned_le16(body + 6);
	offset = 8 + 4 * count;
	if (!count || offset + 2 > size)
		return -EINVAL;
	count = get_unaligned_le16(body + offset);
	if (!count || offset + 2 + 4 * count > size)
		return -EINVAL;
	return offset;
}

static bool rsn_lists_akm(const u8 *body, size_t size, u32 akm)
{
	int offset = rsn_akm_offset(body, size);
	unsigned int i;

	if (offset < 0)
		return false;
	for (i = 0; i < get_unaligned_le16(body + offset); i++)
		if (get_unaligned_be32(body + offset + 2 + 4 * i) == akm)
			return true;
	return false;
}

/*
 * The station's RSN element with akm as its only AKM. The firmware runs the
 * handshake and builds the association request from this element, so it names
 * the AKM of the connect command whatever the client's element listed.
 */
static int select_rsn(const u8 *body, size_t size, u32 akm, u8 *selected)
{
	size_t tail;
	int offset;

	offset = rsn_akm_offset(body, size);
	if (offset < 0)
		return offset;
	tail = offset + 2 + 4 * get_unaligned_le16(body + offset);
	if (tail + 2 > size)
		return -EINVAL;
	if (get_unaligned_be32(body + 2) != WLAN_CIPHER_SUITE_CCMP ||
	    get_unaligned_le16(body + 6) != 1 ||
	    get_unaligned_be32(body + 8) != WLAN_CIPHER_SUITE_CCMP)
		return -EOPNOTSUPP;
	/* A PMKID names a PMKSA of the AKM the client chose, not of another. */
	if (!rsn_lists_akm(body, size, akm) && tail + 4 <= size &&
	    get_unaligned_le16(body + tail + 2))
		return -EOPNOTSUPP;
	memcpy(selected, body, offset);
	put_unaligned_le16(1, selected + offset);
	put_unaligned_be32(akm, selected + offset + 2);
	memcpy(selected + offset + 6, body + tail, size - tail);
	return offset + 6 + size - tail;
}

/*
 * The connect command carries one authentication and AKM pair, in the bytes
 * at 0x46 and 0x47, and the pairwise cipher in the 16 bits at 0x48:
 * WPA2-Personal is open authentication with AKM 4 and the PMK at 0x4c,
 * WPA3-Personal is SAE authentication with AKM 8 and the password in TLV 313,
 * which the firmware runs SAE from; both use CCMP (4). A network without
 * security is open authentication with AKM 0 and cipher 0, with no key, no
 * RSN element TLV and no TLV 316 (the security roaming groups).
 */
#define CONNECT_AUTH_OPEN 0
#define CONNECT_AUTH_SAE 3
#define CONNECT_AKM_NONE 0
#define CONNECT_AKM_PSK 4
#define CONNECT_AKM_SAE 8
#define CONNECT_CIPHER_NONE 0
#define CONNECT_CIPHER_CCMP 4

/*
 * Classify a connect request: 1 for a network without security, 0 for a
 * request that asks for security, -EINVAL for a request that contradicts
 * itself. A network without security is an allow-list: open-system or
 * automatic authentication and nothing else, no privacy, no key, no WPA
 * versions, ciphers, AKMs, passphrase or RSN element. Static WEP (privacy,
 * a key or shared key authentication) is never rewritten as open.
 */
static int connect_classify(const struct cfg80211_connect_params *params)
{
	const struct cfg80211_crypto_settings *crypto = &params->crypto;
	bool security = crypto->wpa_versions || crypto->cipher_group ||
			crypto->n_ciphers_pairwise || crypto->n_akm_suites ||
			crypto->psk || crypto->sae_pwd_len ||
			cfg80211_find_ie(WLAN_EID_RSN, params->ie,
					 params->ie_len);
	bool key = params->key || params->key_len;

	if (key || params->auth_type == NL80211_AUTHTYPE_SHARED_KEY)
		return -EINVAL;
	if (security)
		return 0;
	if (params->privacy ||
	    (params->auth_type != NL80211_AUTHTYPE_OPEN_SYSTEM &&
	     params->auth_type != NL80211_AUTHTYPE_AUTOMATIC))
		return -EINVAL;
	return 1;
}

/*
 * 6 GHz admits WPA3-Personal only with management frame protection, so never
 * a network without security (@sae is false for it).
 */
static bool connect_band_allowed(enum nl80211_band band, bool sae, bool mfpc)
{
	return band != NL80211_BAND_6GHZ || (sae && mfpc);
}

/* The AKMs the connect command can name, in order of preference. */
static const u32 connect_akms[] = { WLAN_AKM_SUITE_SAE, WLAN_AKM_SUITE_PSK };

/* Whether the request offers akm and supplies its credential. */
static bool akm_usable(const struct cfg80211_crypto_settings *crypto, u32 akm)
{
	unsigned int i;

	for (i = 0; i < crypto->n_akm_suites; i++)
		if (crypto->akm_suites[i] == akm)
			return akm == WLAN_AKM_SUITE_SAE ? crypto->sae_pwd_len :
							   !!crypto->psk;
	return false;
}

/*
 * The AKM to connect with. A client that leaves the handshake to the driver
 * offers every AKM its profile allows (wpa_supplicant: the one it selected,
 * then the others) with the credentials it holds, and its RSN element (own)
 * names the one it selected. That one is used when its credential came with
 * the request. Otherwise the client selected an AKM that cannot be run for
 * it: SAE without a password (wpa_supplicant with a 64-digit PSK on a
 * WPA2/WPA3 transition network), or one the connect command has no code for
 * (PSK-SHA256). Then another offered AKM with a credential is used if the
 * target's RSN element (target, when the kernel holds its scan entry) offers
 * it as well; SAE needs management frame protection.
 */
static u32 connect_akm(const struct cfg80211_crypto_settings *crypto,
		       const u8 *own, size_t own_size, const u8 *target,
		       size_t target_size, bool mfpc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(connect_akms); i++)
		if (akm_usable(crypto, connect_akms[i]) &&
		    rsn_lists_akm(own, own_size, connect_akms[i]))
			return connect_akms[i];
	for (i = 0; i < ARRAY_SIZE(connect_akms); i++) {
		if (!akm_usable(crypto, connect_akms[i]))
			continue;
		if (connect_akms[i] == WLAN_AKM_SUITE_SAE && !mfpc)
			continue;
		if (!target_size ||
		    rsn_lists_akm(target, target_size, connect_akms[i]))
			return connect_akms[i];
	}
	return 0;
}

/* The target's RSN element, when the kernel holds its scan entry. */
static size_t target_rsn(struct wiphy *wiphy,
			 const struct cfg80211_connect_params *params, u8 *body)
{
	const struct element *element;
	struct cfg80211_bss *bss;
	size_t size = 0;

	bss = cfg80211_get_bss(wiphy, params->channel ?: params->channel_hint,
			       params->bssid ?: params->bssid_hint, params->ssid,
			       params->ssid_len, IEEE80211_BSS_TYPE_ESS,
			       IEEE80211_PRIVACY_ON);
	if (!bss)
		return 0;
	rcu_read_lock();
	element = ieee80211_bss_get_elem(bss, WLAN_EID_RSN);
	if (element) {
		size = element->datalen;
		memcpy(body, element->data, size);
	}
	rcu_read_unlock();
	cfg80211_put_bss(wiphy, bss);
	return size;
}

static void append_tlv(u8 *payload, size_t *size, u16 tag, const void *data,
		       u16 length)
{
	put_unaligned_le16(tag, payload + *size);
	put_unaligned_le16(length, payload + *size + 2);
	memcpy(payload + *size + 4, data, length);
	*size += 4 + length;
}

/*
 * The connect request names its target: nl80211 clients pass the BSSID and
 * channel they chose from their own scan results. The kernel's scan entry for
 * it may already be gone (a client's flushed scan expires every BSS its last
 * channel subset did not see), so the entry is looked up only when the
 * request names no target.
 */
static int wifi_connect(struct wiphy *wiphy, struct net_device *netdev,
			struct cfg80211_connect_params *params)
{
	static const u8 mld_defaults[14] = {
		1,    0,    1,	  0xff, 0xff, 0xff, 0xff,
		0xff, 0xff, 0xff, 0xff, 3,    0,    0,
	};

	/* TLV 304: the join mode, 5 for every join. */
	static const u8 join_mode = 5;
	/* TLV 316: no security roaming groups. */
	static const u8 roaming;
	static const __le32 connection_timeouts[] = {
		cpu_to_le32(260),   cpu_to_le32(6000), cpu_to_le32(2000),
		cpu_to_le32(15000), cpu_to_le32(300),
	};
	struct centauri_t6050_wifi *wifi =
		*(struct centauri_t6050_wifi **)wiphy_priv(wiphy);
	const u8 *bssid = params->bssid ?: params->bssid_hint;
	struct ieee80211_channel *channel =
		params->channel ?: params->channel_hint;
	struct cfg80211_bss *bss;
	struct device *dev = &wifi->control->pdev->dev;
	const u8 *rsn = NULL;
	u8 rsn_body[255], target[255], ssid[35];
	u8 *payload = wifi->connect_payload;
	size_t size = 130, rsn_size = 0, rsn_prefix, rsn_tail;
	int ret = 0, offset, band;
	bool sae = false, mfpc = false, open;
	u8 password[2 + SAE_PASSWORD_MAX_LEN];
	u32 akm = 0;

	ret = connect_classify(params);
	if (ret < 0) {
		dev_dbg(dev, "connect refused: contradictory request, privacy %d, auth type %d, key %zu bytes\n",
			params->privacy, params->auth_type, (size_t)params->key_len);
		return ret;
	}
	open = ret;
	ret = 0;
	if (!params->ssid_len || params->ssid_len > 32 ||
	    params->ie_len > sizeof(wifi->request_ie) ||
	    (!open &&
	     (params->crypto.sae_pwd_len > SAE_PASSWORD_MAX_LEN ||
	      params->crypto.n_ciphers_pairwise != 1 ||
	      params->crypto.ciphers_pairwise[0] != WLAN_CIPHER_SUITE_CCMP ||
	      params->crypto.cipher_group != WLAN_CIPHER_SUITE_CCMP))) {
		dev_dbg(dev, "connect refused: privacy %d, %d pairwise ciphers, first %08x, group %08x, %d AKMs, auth type %d, %zu bytes of elements\n",
			params->privacy, params->crypto.n_ciphers_pairwise,
			params->crypto.ciphers_pairwise[0],
			params->crypto.cipher_group,
			params->crypto.n_akm_suites, params->auth_type,
			params->ie_len);
		return -EOPNOTSUPP;
	}
	if (open)
		goto security_done;
	rsn = cfg80211_find_ie(WLAN_EID_RSN, params->ie, params->ie_len);
	if (!rsn) {
		dev_dbg(dev, "connect refused: no RSN element\n");
		return -EINVAL;
	}
	/*
	 * The station's own RSN element carries its management frame
	 * protection to the firmware; bit 7 of its capabilities is MFPC.
	 */
	offset = rsn_caps_offset(rsn + 2, rsn[1]);
	if (offset < 0) {
		dev_dbg(dev, "connect refused: RSN element %*ph\n", rsn[1], rsn + 2);
		return -EINVAL;
	}
	mfpc = get_unaligned_le16(rsn + 2 + offset) & BIT(7);
	akm = connect_akm(&params->crypto, rsn + 2, rsn[1], target,
			  target_rsn(wiphy, params, target), mfpc);
	ret = akm ? select_rsn(rsn + 2, rsn[1], akm, rsn_body) : -EOPNOTSUPP;
	if (ret < 0) {
		dev_dbg(dev, "connect refused (%d): AKM %08x of %d offered (%08x %08x ...), PMK %d, SAE password %d, RSN element %*ph\n",
			ret, akm, params->crypto.n_akm_suites,
			params->crypto.akm_suites[0], params->crypto.akm_suites[1],
			!!params->crypto.psk, !!params->crypto.sae_pwd_len,
			rsn[1], rsn + 2);
		return ret;
	}
	rsn_size = ret;
	sae = akm == WLAN_AKM_SUITE_SAE;
	ret = 0;
security_done:
	mutex_lock(&wifi->lock);
	if (READ_ONCE(wifi->stopping)) {
		ret = -ENODEV;
		goto out;
	}
	/*
	 * The firmware cannot reassociate in place. -EALREADY makes
	 * wpa_supplicant disconnect and retry the same BSS, rather than
	 * fail the roam and fall back to another one.
	 */
	if (wifi->connected) {
		ret = -EALREADY;
		goto out;
	}
	if (!wifi->configured || wifi->connecting ||
	    wifi->scan_request || wifi->disconnect_pending) {
		ret = -EBUSY;
		goto out;
	}

	if (bssid && channel) {
		memcpy(wifi->bssid, bssid, ETH_ALEN);
	} else {
		bss = cfg80211_get_bss(wiphy, channel, bssid, params->ssid,
				       params->ssid_len, IEEE80211_BSS_TYPE_ESS,
				       open ? IEEE80211_PRIVACY_OFF :
					      IEEE80211_PRIVACY_ON);
		if (!bss) {
			ret = -ENOENT;
			goto out;
		}
		memcpy(wifi->bssid, bss->bssid, ETH_ALEN);
		channel = bss->channel;
		cfg80211_put_bss(wiphy, bss);
	}
	ret = firmware_band(channel->band);
	if (ret < 0)
		goto out;
	band = ret;
	ret = 0;
	if (!connect_band_allowed(channel->band, sae, mfpc)) {
		dev_dbg(dev, "connect refused: 6 GHz with AKM %08x, MFPC %d\n",
			akm, mfpc);
		ret = -EOPNOTSUPP;
		goto out;
	}
	wifi->connect_channel = channel;
	memcpy(wifi->ssid, params->ssid, params->ssid_len);
	wifi->ssid_len = params->ssid_len;
	memset(payload, 0, sizeof(wifi->connect_payload));
	payload[0] = 1;
	memcpy(payload + 1, wifi->bssid, ETH_ALEN);
	payload[7] = ieee80211_frequency_to_channel(channel->center_freq);

	payload[8] = band;
	if (open) {
		payload[0x46] = CONNECT_AUTH_OPEN;
		payload[0x47] = CONNECT_AKM_NONE;
		put_unaligned_le16(CONNECT_CIPHER_NONE, payload + 0x48);
	} else {
		payload[0x46] = sae ? CONNECT_AUTH_SAE : CONNECT_AUTH_OPEN;
		payload[0x47] = sae ? CONNECT_AKM_SAE : CONNECT_AKM_PSK;
		put_unaligned_le16(CONNECT_CIPHER_CCMP, payload + 0x48);
	}
	if (!open && !sae) {
		put_unaligned_le16(32, payload + 0x4a);
		memcpy(payload + 0x4c, params->crypto.psk, 32);
	}

	append_tlv(payload, &size, 304, &join_mode, 1);
	append_tlv(payload, &size, 63763, connection_timeouts,
		   sizeof(connection_timeouts));
	ssid[0] = 1;
	ssid[1] = 4;
	ssid[2] = params->ssid_len;
	memcpy(ssid + 3, params->ssid, params->ssid_len);
	append_tlv(payload, &size, 342, ssid, 3 + params->ssid_len);
	if (!open)
		append_tlv(payload, &size, WLAN_EID_RSN, rsn_body, rsn_size);
	if (sae) {
		put_unaligned_le16(params->crypto.sae_pwd_len, password);
		memcpy(password + 2, params->crypto.sae_pwd,
		       params->crypto.sae_pwd_len);
		append_tlv(payload, &size, 313, password,
			   2 + params->crypto.sae_pwd_len);
		memzero_explicit(password, sizeof(password));
	}

	if (!open)
		append_tlv(payload, &size, 316, &roaming, 1);
	append_tlv(payload, &size, 376, mld_defaults, sizeof(mld_defaults));
	wifi->connect_size = size;
	wifi->connect_open = open;

	if (open) {
		dev_dbg(dev, "join without security on %u MHz\n",
			channel->center_freq);
		memcpy(wifi->request_ie, params->ie, params->ie_len);
		wifi->request_ie_size = params->ie_len;
	} else {
		rsn_prefix = rsn - params->ie;
		rsn_tail = rsn_prefix + 2 + rsn[1];
		memcpy(wifi->request_ie, params->ie, rsn_prefix);
		wifi->request_ie[rsn_prefix] = WLAN_EID_RSN;
		wifi->request_ie[rsn_prefix + 1] = rsn_size;
		memcpy(wifi->request_ie + rsn_prefix + 2, rsn_body, rsn_size);
		memcpy(wifi->request_ie + rsn_prefix + 2 + rsn_size,
		       params->ie + rsn_tail, params->ie_len - rsn_tail);
		wifi->request_ie_size = params->ie_len - rsn[1] + rsn_size;
	}
	WRITE_ONCE(wifi->connect_abort, false);
	wifi->connecting = true;
	wifi->connect_status = 0;
	wifi->connect_event = false;
	WRITE_ONCE(wifi->disconnect_event, false);
	schedule_work(&wifi->connect_work);
out:
	mutex_unlock(&wifi->lock);
	return ret;
}

/*
 * cfg80211 records a connection against a BSS entry. When the client's scans
 * have expired the target's, inform one from the request until its beacons
 * (reported on ring 4 once associated) replace the elements.
 */
static struct cfg80211_bss *connected_bss(struct centauri_t6050_wifi *wifi)
{
	struct cfg80211_bss *bss;
	u8 ie[2 + IEEE80211_MAX_SSID_LEN];

	bss = cfg80211_get_bss(wifi->wiphy, wifi->connect_channel, wifi->bssid,
			       NULL, 0, IEEE80211_BSS_TYPE_ESS,
			       IEEE80211_PRIVACY_ANY);
	if (bss)
		return bss;
	ie[0] = WLAN_EID_SSID;
	ie[1] = wifi->ssid_len;
	memcpy(ie + 2, wifi->ssid, wifi->ssid_len);
	return cfg80211_inform_bss(wifi->wiphy, wifi->connect_channel,
				   CFG80211_BSS_FTYPE_UNKNOWN, wifi->bssid, 0,
				   WLAN_CAPABILITY_ESS |
					   (wifi->connect_open ?
						    0 :
						    WLAN_CAPABILITY_PRIVACY),
				   100, ie, 2 + wifi->ssid_len, -95 * 100,
				   GFP_KERNEL);
}

/*
 * Without the host power state the firmware treats the host as asleep, powers
 * the PHYs down and traps. Called with wifi->lock held.
 */
static void host_setup_commands(struct centauri_t6050_wifi *wifi)
{
	static const u8 awake[3] = {};
	static const u8 control_profile[] = { 0x54, 1, 10, 0, 0, 8, 0, 0,
					      0xff, 0xff, 0xff, 0xff, 1, 1 };
	struct device *dev = &wifi->control->pdev->dev;
	u8 lifetime[20] = {};
	int ret, i;

	if (!host_setup)
		return;
	if (!wifi->host_awake_sent) {
		ret = command(wifi, 6, awake, sizeof(awake));
		dev_info(dev, "host power state awake: rc=%d status=%u\n", ret,
			 wifi->reply_status);
		wifi->host_awake_sent = !ret;
	}
	if (!(wifi->tx_defaults_applied & BIT(0))) {
		for (i = 0; i < 4; i++)
			put_unaligned_le32(2000000, lifetime + 4 + 4 * i);
		ret = command(wifi, 43, lifetime, sizeof(lifetime));
		if (!ret)
			wifi->tx_defaults_applied |= BIT(0);
		dev_info(dev, "TX packet lifetime defaults: rc=%d\n", ret);
	}
	if (!(wifi->tx_defaults_applied & BIT(1))) {
		ret = command(wifi, 52, control_profile, sizeof(control_profile));
		if (!ret)
			wifi->tx_defaults_applied |= BIT(1);
		dev_info(dev, "TX control profile defaults: rc=%d\n", ret);
	}
}

/*
 * The status of a failed join, from the firmware's AciWifiErrorCodeEnum (its
 * names are in the enum table of the firmware image's "_wcl" section): 1-99
 * is the 802.11 reason code of a deauthentication, 100-299 is 100 plus the
 * 802.11 status code of the AP's authentication or association response, and
 * from 300 on the firmware's own: among them the step that got no answer
 * (Timeout...), or that it gave up for a poor link (BadRfConditions...).
 */
#define JOIN_STATUS_AP 100
#define JOIN_STATUS_INTERNAL 300
#define JOIN_TIMEOUT_PROBE 305
#define JOIN_TIMEOUT_AUTH 306
#define JOIN_TIMEOUT_ASSOC 308
#define JOIN_BAD_RF_PROBE 352
#define JOIN_BAD_RF_AUTH 353
#define JOIN_BAD_RF_ASSOC 355

/* The step a join stopped at without an answer from the AP, or -1. */
static int join_timeout(u16 status)
{
	switch (status) {
	case JOIN_TIMEOUT_PROBE:
	case JOIN_BAD_RF_PROBE:
		return NL80211_TIMEOUT_SCAN;
	case JOIN_TIMEOUT_AUTH:
	case JOIN_BAD_RF_AUTH:
		return NL80211_TIMEOUT_AUTH;
	case JOIN_TIMEOUT_ASSOC:
	case JOIN_BAD_RF_ASSOC:
		return NL80211_TIMEOUT_ASSOC;
	}
	return -1;
}

/*
 * A client that picks the BSS itself (wpa_supplicant) ranks the 6 GHz BSSes
 * of a network first and tries them one after the other. Where the firmware
 * fails those joins, typically because the APs do not hear the station as
 * well as it hears them, the client gives up on the network after four
 * failures and never gets to its BSSes on the other bands. So when a 6 GHz
 * join fails and the network has a BSS on another band, its 6 GHz BSSes are
 * kept out of the scan results for a while: the client's next scan then
 * offers the other bands. A successful 6 GHz join ends that at once.
 */
#define AVOID_SECONDS 120

struct avoid_band {
	struct centauri_t6050_wifi *wifi;
	bool other_band;
};

/* Called for every BSS entry, under cfg80211's BSS lock. */
static void avoid_other_band(struct wiphy *wiphy, struct cfg80211_bss *bss,
			     void *data)
{
	struct avoid_band *band = data;
	struct centauri_t6050_wifi *wifi = band->wifi;
	const struct element *ssid;

	if (band->other_band || bss->channel->band == NL80211_BAND_6GHZ)
		return;
	rcu_read_lock();
	ssid = ieee80211_bss_get_elem(bss, WLAN_EID_SSID);
	band->other_band = ssid && ssid->datalen == wifi->ssid_len &&
			   !memcmp(ssid->data, wifi->ssid, wifi->ssid_len);
	rcu_read_unlock();
}

/* The 6 GHz join to wifi->bssid failed. Called with wifi->lock held. */
static void join_avoid_6ghz(struct centauri_t6050_wifi *wifi)
{
	struct avoid_band band = { .wifi = wifi };

	cfg80211_bss_iter(wifi->wiphy, NULL, avoid_other_band, &band);
	if (!band.other_band)
		return;
	memcpy(wifi->avoid_ssid, wifi->ssid, wifi->ssid_len);
	wifi->avoid_ssid_len = wifi->ssid_len;
	wifi->avoid_until = jiffies + AVOID_SECONDS * HZ;
	wifi->avoid_valid = true;
	dev_info(&wifi->control->pdev->dev,
		 "6 GHz join to %pM failed: not reporting this network's 6 GHz BSSes for %u s\n",
		 wifi->bssid, AVOID_SECONDS);
	avoid_unlink(wifi, NULL);
}

static void connect_worker(struct work_struct *work)
{
	struct centauri_t6050_wifi *wifi =
		container_of(work, struct centauri_t6050_wifi, connect_work);
	unsigned long deadline;
	u16 slot, status;
	int ret, timeout = -1;

	mutex_lock(&wifi->lock);
	if (READ_ONCE(wifi->connect_abort) || READ_ONCE(wifi->stopping)) {
		cancel_connect_locked(wifi);
		mutex_unlock(&wifi->lock);
		return;
	}
	host_setup_commands(wifi);
	drain(wifi);
	wifi->connect_event = false;
	WRITE_ONCE(wifi->disconnect_event, false);
	slot = wifi->command_head;
	ret = command(wifi, 131072, wifi->connect_payload, wifi->connect_size);
	memzero_explicit(wifi->connect_payload, sizeof(wifi->connect_payload));
	deadline = jiffies + msecs_to_jiffies(15000);
	while (!ret && !wifi->connect_event &&
	       !READ_ONCE(wifi->connect_abort) && !READ_ONCE(wifi->stopping) &&
	       time_before(jiffies, deadline)) {
		u32 stage;

		drain(wifi);

		if (wifi->disconnect_event)
			ret = -ENOTCONN;
		stage = readl(wifi->a.bar + 8);
		if (stage != 2) {
			if (!READ_ONCE(wifi->stopping) &&
			    !wifi->host_sleep_sent && !wifi->command_failed) {
				if (!wifi->stage_fault_logged) {
					wifi->stage_fault_logged = true;
					dev_err(&wifi->control->pdev->dev,
						"Wi-Fi Alpha firmware stopped during connect: stage=%#x\n",
						stage);
				}
				aci_halt_log(wifi, stage);
				if (!wifi->pm_prepared)
					centauri_t6050_fault_report(wifi->control,
								    "connect: Alpha stage");
			}
			ret = -EIO;
		}
		usleep_range(1000, 2000);
	}
	if (READ_ONCE(wifi->connect_abort) || READ_ONCE(wifi->stopping))
		ret = -ECANCELED;
	else if (!ret && !wifi->connect_event)
		ret = -ETIMEDOUT;
	if (ret == -ENOTCONN)
		dev_warn(&wifi->control->pdev->dev,
			 "Wi-Fi connect to %pM: disconnect event, firmware status %u\n",
			 wifi->bssid, wifi->disconnect_status);
	else if (ret == -ETIMEDOUT)
		dev_warn(&wifi->control->pdev->dev,
			 "Wi-Fi connect to %pM: no connect event\n",
			 wifi->bssid);
	else if (ret && ret != -ECANCELED)
		command_refused(wifi, "connect", ret);
	else if (!ret && wifi->connect_status)
		dev_warn(&wifi->control->pdev->dev,
			 "Wi-Fi connect to %pM failed: firmware status %u\n",
			 wifi->bssid, wifi->connect_status);
	status = WLAN_STATUS_UNSPECIFIED_FAILURE;
	if (!ret && !wifi->connect_status) {
		status = WLAN_STATUS_SUCCESS;
	} else if (!ret) {
		/* The AP's own status code, or the step it did not answer. */
		if (wifi->connect_status > JOIN_STATUS_AP &&
		    wifi->connect_status < JOIN_STATUS_INTERNAL)
			status = wifi->connect_status - JOIN_STATUS_AP;
		timeout = join_timeout(wifi->connect_status);
	}
	/* The firmware failed the join, or never said how it ended. */
	if (wifi->connect_channel->band == NL80211_BAND_6GHZ &&
	    ((!ret && wifi->connect_status) || ret == -ETIMEDOUT ||
	     ret == -ENOTCONN))
		join_avoid_6ghz(wifi);
	wifi->connecting = false;
	/*
	 * The station counters start before the data paths see the link, so
	 * that no frame counted after the publish lands in the baseline.
	 */
	if (status == WLAN_STATUS_SUCCESS)
		data_counters_read(wifi, &wifi->station_start);
	ps_invalidate(wifi);
	WRITE_ONCE(wifi->connected, status == WLAN_STATUS_SUCCESS);
	wifi->station_signal_valid = false;
	if (wifi->connected) {
		if (wifi->connect_channel->band == NL80211_BAND_6GHZ)
			wifi->avoid_valid = false;
		wifi->connected_at = jiffies;
		wifi->station_signal_at = jiffies - HZ;
		wifi->link_logged = false;
		memset(&wifi->link, 0, sizeof(wifi->link));
	}

	if (command_payload_consumed(wifi, slot))
		memzero_explicit(wifi->a.window + TX_BUFFER +
					 slot * BUFFER_SIZE,
				 BUFFER_SIZE);

	if (ret == -ECANCELED || ret == -ETIMEDOUT || timeout >= 0)
		cfg80211_connect_timeout(wifi->netdev, wifi->bssid,
					 wifi->request_ie,
					 wifi->request_ie_size, GFP_KERNEL,
					 timeout >= 0 ? timeout :
					 NL80211_TIMEOUT_UNSPECIFIED);
	else
		cfg80211_connect_bss(wifi->netdev, wifi->bssid,
				     status == WLAN_STATUS_SUCCESS ?
					     connected_bss(wifi) :
					     NULL,
				     wifi->request_ie, wifi->request_ie_size,
				     NULL, 0, status, GFP_KERNEL,
				     NL80211_TIMEOUT_UNSPECIFIED);
	if (status == WLAN_STATUS_SUCCESS && !READ_ONCE(wifi->stopping)) {
		/* The firmware ran the handshake; without security there is none. */
		if (!wifi->connect_open)
			cfg80211_port_authorized(wifi->netdev, wifi->bssid,
						 NULL, 0, GFP_KERNEL);
		netif_carrier_on(wifi->netdev);
		if (wifi->data_rings_open & BIT(5))
			netif_wake_queue(wifi->netdev);
		schedule_work(&wifi->link_work);
		/* A restore the firmware refused while the link was down. */
		if (wifi->ps_suppressed)
			mod_delayed_work(system_percpu_wq, &wifi->ps_work, 0);
		/* Logs the PHY mode, channel and MLO links it joined with. */
		query_link_status(wifi);
	}
	mutex_unlock(&wifi->lock);
}

/*
 * Whether a control, event or scan ring holds a message the link worker has
 * not taken: a hint, read without wifi->lock.
 */
static bool control_pending(struct centauri_t6050_wifi *wifi)
{
	unsigned int ring;

	for (ring = 2; ring <= 4; ring++) {
		u16 slot = READ_ONCE(wifi->rx_next[ring]);
		const u8 *descriptor = wifi->a.window + TR_BASE +
				       (ring - 1) * RING_SPAN + slot * 16;

		if (READ_ONCE(descriptor[15]) & 4)
			return true;
	}
	return false;
}

irqreturn_t centauri_t6050_alpha_irq(int irq, void *data)
{
	struct centauri_t6050 *c = data;
	struct centauri_t6050_wifi *wifi = smp_load_acquire(&c->wifi);
	bool data_only;

	/* Pairs with the release in register: data_irq[] is set before. */
	if (!wifi || !smp_load_acquire(&wifi->irq_ready) ||
	    READ_ONCE(wifi->stopping) || READ_ONCE(wifi->transport_paused))
		return IRQ_HANDLED;
	/*
	 * The data vectors go straight to rx_napi, whose poll takes both the
	 * TX completions and the RX ring. The link worker runs for every
	 * other vector, for a control message seen on a data vector, and
	 * whenever rx_napi cannot take the data rings.
	 */
	data_only = irq == wifi->data_irq[0] || irq == wifi->data_irq[1];
	if (READ_ONCE(wifi->rx_napi_on) && !READ_ONCE(wifi->data_paused))
		napi_schedule(&wifi->rx_napi);
	else
		data_only = false;
	if (!data_only || control_pending(wifi))
		schedule_work(&wifi->link_work);
	return IRQ_HANDLED;
}

static void link_worker(struct work_struct *work)
{
	struct centauri_t6050_wifi *wifi =
		container_of(work, struct centauri_t6050_wifi, link_work);
	bool disconnected, was_connected;
	u32 stage;

	mutex_lock(&wifi->lock);
	if (READ_ONCE(wifi->transport_paused)) {
		mutex_unlock(&wifi->lock);
		return;
	}
	was_connected = wifi->connected;
	/*
	 * Drain only while Alpha runs: with the firmware stopped, the data
	 * paths in drain() find it so (data_ready()) and wake this worker
	 * again, without end while no fault closes the transport.
	 */
	stage = readl(wifi->a.bar + 8);
	if (stage == 2) {
		drain(wifi);
		wifi->stage_fault_logged = false;
	} else if (!READ_ONCE(wifi->stopping) && !wifi->host_sleep_sent &&
		   !wifi->command_failed) {
		if (!wifi->stage_fault_logged) {
			wifi->stage_fault_logged = true;
			dev_err(&wifi->control->pdev->dev,
				"Wi-Fi Alpha firmware stopped: stage=%#x\n", stage);
		}
		aci_halt_log(wifi, stage);
		if (!wifi->pm_prepared)
			centauri_t6050_fault_report(wifi->control,
						    "link: Alpha stage");
	}
	disconnected = wifi->command_failed || wifi->disconnect_event ||
		       READ_ONCE(wifi->stopping) || stage != 2;
	if (disconnected)
		WRITE_ONCE(wifi->connected, false);
	if (disconnected && was_connected) {
		netif_stop_queue(wifi->netdev);
		data_tx_flush(wifi);
		netif_carrier_off(wifi->netdev);
		cfg80211_disconnected(wifi->netdev, WLAN_REASON_UNSPECIFIED,
				      NULL, 0, false, GFP_KERNEL);
	}
	mutex_unlock(&wifi->lock);
}

static int wait_disconnect(struct centauri_t6050_wifi *wifi)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(5000);

	while (wifi->disconnect_pending) {
		u32 stage;

		drain(wifi);
		if (READ_ONCE(wifi->stopping))
			return -EIO;
		stage = readl(wifi->a.bar + 8);
		if (stage != 2) {
			if (!wifi->host_sleep_sent && !wifi->command_failed) {
				if (!wifi->stage_fault_logged) {
					wifi->stage_fault_logged = true;
					dev_err(&wifi->control->pdev->dev,
						"Wi-Fi Alpha firmware stopped during disconnect: stage=%#x\n",
						stage);
				}
				aci_halt_log(wifi, stage);
				if (!wifi->pm_prepared)
					centauri_t6050_fault_report(wifi->control,
								    "disconnect: Alpha stage");
			}
			return -EIO;
		}
		if (!wifi->disconnect_pending)
			break;
		if (time_after_eq(jiffies, deadline))
			return -ETIMEDOUT;
		usleep_range(500, 1000);
	}
	return 0;
}

static bool data_tx_in_flight(struct centauri_t6050_wifi *wifi)
{
	bool busy = false;
	unsigned int i;

	spin_lock_bh(&wifi->data_tx_lock);
	for (i = 0; i < DATA_TX_SLOTS && !busy; i++)
		busy = wifi->data_tx_busy[i];
	spin_unlock_bh(&wifi->data_tx_lock);
	return busy;
}

static void drain_tx_in_flight(struct centauri_t6050_wifi *wifi)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(100);

	lockdep_assert_held(&wifi->lock);
	while (data_tx_in_flight(wifi) && time_before(jiffies, deadline)) {
		drain(wifi);
		if (!data_tx_in_flight(wifi) || wifi->command_failed ||
		    READ_ONCE(wifi->stopping) || readl(wifi->a.bar + 8) != 2)
			break;
		usleep_range(500, 1000);
	}
	if (data_tx_in_flight(wifi))
		drain(wifi);
}

static int wifi_disconnect(struct wiphy *wiphy, struct net_device *netdev,
			   u16 reason)
{
	struct centauri_t6050_wifi *wifi =
		*(struct centauri_t6050_wifi **)wiphy_priv(wiphy);
	struct centauri_wifi_disconnect_receipt receipt = { .seen = true };
	u8 payload[16] = {};
	bool connected;
	int ret;

	WRITE_ONCE(wifi->connect_abort, true);
	cancel_scan(wifi);
	cancel_work_sync(&wifi->connect_work);
	mutex_lock(&wifi->lock);
	cancel_connect_locked(wifi);
	put_unaligned_le16(reason, payload);
	put_unaligned_le16(328, payload + 8);
	put_unaligned_le16(4, payload + 10);

	put_unaligned_le32(10, payload + 12);
	receipt.stopping_skip = READ_ONCE(wifi->stopping);
	wifi->disconnect_pending = !receipt.stopping_skip;
	ret = receipt.stopping_skip ? 0 :
		command_reply(wifi, 131073, payload, sizeof(payload), NULL, NULL,
			      &receipt.submitted);
	receipt.command_error = ret;
	receipt.replied = receipt.submitted && (!ret || ret == -EREMOTEIO);
	if (receipt.replied) {
		receipt.status = wifi->reply_status;
		receipt.reply_command = wifi->reply_command;
	}
	if (!ret && wifi->disconnect_pending && (wifi->reply_command & BIT(30))) {
		receipt.waited = true;
		ret = wait_disconnect(wifi);
	} else if (ret != -EIO && ret != -ETIMEDOUT) {
		wifi->disconnect_pending = false;
	}
	receipt.error = ret == -EREMOTEIO && receipt.status == 326 ? 0 : ret;
	/* Preserve the first failure, including its original command evidence. */
	if (wifi->pm_prepared && !wifi->pm_disconnect.error)
		wifi->pm_disconnect = receipt;

	connected = wifi->connected;
	WRITE_ONCE(wifi->connected, false);
	netif_stop_queue(netdev);
	data_tx_flush(wifi);
	if (!READ_ONCE(wifi->stopping))
		drain_tx_in_flight(wifi);
	netif_carrier_off(netdev);
	if (connected)
		cfg80211_disconnected(netdev, reason, NULL, 0, true,
				      GFP_KERNEL);
	mutex_unlock(&wifi->lock);
	cancel_work_sync(&wifi->link_work);
	return receipt.error;
}

/* Control PM callbacks hold the bound control instance alive. */
void centauri_t6050_wifi_pm_prepare(struct centauri_t6050 *c)
{
	struct centauri_t6050_wifi *wifi = c->wifi;

	if (!wifi)
		return;
	mutex_lock(&wifi->lock);
	wifi->pm_disconnect = (struct centauri_wifi_disconnect_receipt) {};
	wifi->pm_wowlan_armed = false;
	wifi->pm_prepared = true;
	mutex_unlock(&wifi->lock);
}

int centauri_t6050_wifi_pm_error(struct centauri_t6050 *c)
{
	struct centauri_t6050_wifi *wifi = c->wifi;
	int ret = 0;

	if (!wifi)
		return 0;
	mutex_lock(&wifi->lock);
	if (wifi->pm_prepared)
		ret = wifi->pm_disconnect.error;
	mutex_unlock(&wifi->lock);
	return ret;
}

bool centauri_t6050_wifi_pm_disconnected(struct centauri_t6050 *c)
{
	struct centauri_t6050_wifi *wifi = c->wifi;
	bool disconnected = false;

	if (!wifi)
		return false;
	mutex_lock(&wifi->lock);
	if (wifi->pm_prepared)
		disconnected = wifi->pm_disconnect.seen;
	mutex_unlock(&wifi->lock);
	return disconnected;
}

bool centauri_t6050_wifi_wowlan_armed(struct centauri_t6050 *c)
{
	struct centauri_t6050_wifi *wifi = c->wifi;
	bool armed = false;

	if (!wifi)
		return false;
	mutex_lock(&wifi->lock);
	if (wifi->pm_prepared)
		armed = wifi->pm_wowlan_armed;
	mutex_unlock(&wifi->lock);
	return armed;
}

bool centauri_t6050_wifi_stalled(struct centauri_t6050 *c)
{
	struct centauri_t6050_wifi *wifi = c->wifi;
	bool stalled = false;

	if (!wifi)
		return false;
	mutex_lock(&wifi->lock);
	if (!READ_ONCE(wifi->stopping) && !READ_ONCE(wifi->transport_paused) &&
	    !wifi->host_sleep_sent && !wifi->pm_prepared)
		stalled = wifi->command_failed ||
			  readl(wifi->a.bar + 8) != 2 ||
			  (wifi->command_head + 1) % ring_size[1] ==
				  index_read(wifi, 1, 1);
	mutex_unlock(&wifi->lock);
	return stalled;
}

void centauri_t6050_wifi_mark_failed(struct centauri_t6050 *c)
{
	struct centauri_t6050_wifi *wifi = c->wifi;

	if (!wifi)
		return;
	mutex_lock(&wifi->lock);
	WRITE_ONCE(wifi->stopping, true);
	data_tx_fail(wifi);
	data_quiesce(wifi);
	mutex_unlock(&wifi->lock);
}

void centauri_t6050_wifi_pm_complete(struct centauri_t6050 *c)
{
	struct centauri_t6050_wifi *wifi = c->wifi;

	if (!wifi)
		return;
	mutex_lock(&wifi->lock);
	/* Keep the receipt until the next prepare; it is not a sleep proof. */
	wifi->pm_wowlan_armed = false;
	wifi->pm_prepared = false;
	mutex_unlock(&wifi->lock);
}

#ifdef CONFIG_PM
/*
 * Keep the STA association alive across firmware sleep when userspace arms
 * generic WoWLAN ("any"), without advertising magic-packet or disconnect wake
 * triggers that are not programmed into the firmware.
 */
static const struct wiphy_wowlan_support centauri_t6050_wowlan_support = {
	.flags = WIPHY_WOWLAN_ANY,
};
#endif

static u32 alpha_sleep_status(struct centauri_t6050_wifi *wifi)
{
	return le32_to_cpu(READ_ONCE(*(__le32 *)(wifi->a.context + 0x70)));
}

static int alpha_transport_state(struct centauri_t6050_wifi *wifi, bool asleep)
{
	u32 status;
	int ret;

	lockdep_assert_held(&wifi->lock);
	if (readl(wifi->a.bar + 8) != 2 || readl(wifi->a.bar + 0xc) != 2)
		return -EIO;
	dma_wmb();
	writel(asleep ? 3 : 0, wifi->a.bar + 0x1024);
	ret = read_poll_timeout(alpha_sleep_status, status,
				(asleep ? status == 3 : status <= 1) ||
				readl(wifi->a.bar + 8) != 2,
				100, 2000000, false, wifi);
	dma_rmb();
	if (readl(wifi->a.bar + 8) != 2)
		ret = -EIO;
	dev_dbg(&wifi->control->pdev->dev,
		"Alpha ACIPC host %s: ret=%d status=%u exec=%u ipc=%u\n",
		asleep ? "sleep" : "wake", ret, status,
		readl(wifi->a.bar + 8), readl(wifi->a.bar + 0xc));
	return ret;
}

#define CEN_HOST_EVENTS_LEGACY	85
#define CEN_HOST_EVENTS_FULL	91

static int alpha_host_power_send(struct centauri_t6050_wifi *wifi, bool asleep,
				 u8 event_count)
{
	static const u8 sleep_events[] = { 24, 26, 27, 15, 51, 8, 9, 10, 84 };
	u8 payload[3 + 5 + 4 + 1 + CEN_HOST_EVENTS_FULL] = {};
	u8 events[1 + CEN_HOST_EVENTS_FULL] = {};
	u8 sleep_option = 1;
	u16 state = 0;
	u8 hint = 0;
	size_t size = 3;
	unsigned int i;
	int ret;

	lockdep_assert_held(&wifi->lock);
	if (readl(wifi->a.bar + 8) != 2)
		return -EIO;
	if (asleep) {
		state = wifi->connected ? 1 : 3;
		hint = state;
		put_unaligned_le16(state, payload);
		payload[2] = hint;
		append_tlv(payload, &size, 303, &sleep_option, sizeof(sleep_option));
		events[0] = ARRAY_SIZE(sleep_events);
		memcpy(events + 1, sleep_events, sizeof(sleep_events));
	} else {
		events[0] = event_count;
		for (i = 0; i < event_count; i++)
			events[i + 1] = i;
	}
	append_tlv(payload, &size, 280, events, 1 + event_count);
	ret = command(wifi, 6, payload, size);
	dev_dbg(&wifi->control->pdev->dev,
		"Alpha firmware host %s (connected=%d state=%u events=%u tlv280=%u): ret=%d status=%u exec=%u\n",
		asleep ? "sleep" : "awake", wifi->connected, state,
		events[0], 1 + event_count, ret, wifi->reply_status,
		readl(wifi->a.bar + 8));
	return ret;
}

static int alpha_host_power(struct centauri_t6050_wifi *wifi, bool asleep)
{
	u16 full_status;
	int ret;

	if (asleep)
		return alpha_host_power_send(wifi, true, CEN_HOST_EVENTS_LEGACY);

	ret = alpha_host_power_send(wifi, false, CEN_HOST_EVENTS_FULL);
	if (ret == -EREMOTEIO && readl(wifi->a.bar + 8) == 2) {
		full_status = wifi->reply_status;
		ret = alpha_host_power_send(wifi, false, CEN_HOST_EVENTS_LEGACY);
		if (!ret && !wifi->host_events_fallback_logged) {
			wifi->host_events_fallback_logged = true;
			dev_info(&wifi->control->pdev->dev,
				 "Alpha host wake fell back from %u to %u events (status=%u)\n",
				 CEN_HOST_EVENTS_FULL, CEN_HOST_EVENTS_LEGACY,
				 full_status);
		}
	}
	return ret;
}

static int alpha_resume_locked(struct centauri_t6050_wifi *wifi)
{
	int ret;

	ASSERT_RTNL();
	lockdep_assert_held(&wifi->lock);
	if (wifi->transport_sleep_sent) {
		ret = alpha_transport_state(wifi, false);
		if (ret)
			return ret;
		wifi->transport_sleep_sent = false;
	}
	if (wifi->host_sleep_sent) {
		/* Under the mutex, only the wake command can pass the gate. */
		wifi->host_sleep_sent = false;
		ret = alpha_host_power(wifi, false);
		if (ret) {
			wifi->host_sleep_sent = true;
			return ret;
		}
	}
	if (wifi->regulatory_deferred) {
		if (wifi->configured && wifi->country_deferred[0])
			country_set(wifi, wifi->country_deferred);
		memset(wifi->country_deferred, 0, sizeof(wifi->country_deferred));
		wifi->regulatory_deferred = false;
		channels_apply(wifi);
		if (wifi->command_failed)
			return -EIO;
	}
	WRITE_ONCE(wifi->transport_paused, false);
	WRITE_ONCE(wifi->tx_paused, false);
	data_unquiesce(wifi);
	wifi->station_signal_valid = false;
	if (wifi->connected && !READ_ONCE(wifi->stopping)) {
		if (!wifi->disconnect_event && netif_running(wifi->netdev) &&
		    (wifi->data_rings_open & BIT(5)))
			netif_wake_queue(wifi->netdev);
		schedule_work(&wifi->link_work);
	}
	return 0;
}

/*
 * Hold power save off when ps_note() reports a burst, and give it back once
 * the link has been idle for PS_IDLE_TIME, is gone, or the hold went stale
 * (ps_invalidate()). Runs every PS_SAMPLE while it holds power save off, and
 * otherwise only for a burst; a run without one is a sample, which never
 * starts a hold. A refused restore keeps the hold and is tried again at the
 * next sample while the link lasts, or at the next association once it is
 * gone. Suspend stops it; resume, or a suspend that fails, starts it again
 * (ps_restart()).
 */
static void ps_worker(struct work_struct *work)
{
	struct centauri_t6050_wifi *wifi =
		container_of(to_delayed_work(work), struct centauri_t6050_wifi,
			     ps_work);
	struct net_device_stats counters;
	unsigned long frames, now, elapsed;
	bool burst, rearm = false;
	int ret;
	u8 mode;

	data_counters_read(wifi, &counters);
	frames = counters.rx_packets + counters.tx_packets;
	now = jiffies;
	mutex_lock(&wifi->lock);
	burst = atomic_xchg(&wifi->ps_burst_requested, 0);
	if (READ_ONCE(wifi->stopping) || wifi->command_failed ||
	    !wifi->configured || READ_ONCE(wifi->tx_paused) ||
	    READ_ONCE(wifi->transport_paused) || wifi->host_sleep_sent)
		goto out;
	if (!wifi->ps_suppressed) {
		mode = 3;
		if (!burst || !wifi->ps_user || !wifi->connected ||
		    command(wifi, 7, &mode, sizeof(mode)))
			goto out;
		WRITE_ONCE(wifi->ps_suppressed, true);
		wifi->ps_hold_gen = wifi->ps_gen;
		wifi->ps_busy_at = now;
		rearm = true;
	} else {
		elapsed = now - wifi->ps_sampled_at;
		if ((frames - wifi->ps_frames) * HZ >= PS_IDLE_FRAMES * elapsed)
			wifi->ps_busy_at = now;
		rearm = wifi->ps_user && wifi->connected &&
			wifi->ps_hold_gen == wifi->ps_gen &&
			time_before(now, wifi->ps_busy_at + PS_IDLE_TIME);
		if (!rearm) {
			mode = 0;
			ret = wifi->ps_user ?
				command(wifi, 7, &mode, sizeof(mode)) : 0;
			/*
			 * A refused restore keeps the hold: the next sample
			 * tries again, or the next association without a link.
			 */
			if (!ret || wifi->command_failed ||
			    READ_ONCE(wifi->stopping))
				WRITE_ONCE(wifi->ps_suppressed, false);
			else
				rearm = wifi->connected;
		}
	}
	wifi->ps_frames = frames;
	wifi->ps_sampled_at = now;
out:
	mutex_unlock(&wifi->lock);
	if (rearm)
		schedule_delayed_work(&wifi->ps_work, PS_SAMPLE);
}

static void ps_restart(struct centauri_t6050_wifi *wifi)
{
	if (READ_ONCE(wifi->ps_suppressed))
		schedule_delayed_work(&wifi->ps_work, 0);
}

static int alpha_suspend(struct centauri_t6050 *c,
			 struct centauri_t6050_wifi *wifi)
{
	unsigned int i;
	int ret;

	mutex_lock(&wifi->lock);
	if (!wifi->configured || wifi->command_failed || READ_ONCE(wifi->stopping) ||
	    readl(wifi->a.bar + 8) != 2 || readl(wifi->a.bar + 0xc) != 2) {
		mutex_unlock(&wifi->lock);
		return -EIO;
	}
	WRITE_ONCE(wifi->tx_paused, true);
	mutex_unlock(&wifi->lock);

	netif_tx_disable(wifi->netdev);
	cancel_scan(wifi);
	cancel_work_sync(&wifi->connect_work);
	/* tx_paused keeps a late ps_work away from the firmware. */
	cancel_delayed_work_sync(&wifi->ps_work);

	mutex_lock(&wifi->lock);
	if (!wifi->configured || wifi->command_failed || READ_ONCE(wifi->stopping) ||
	    readl(wifi->a.bar + 8) != 2 || readl(wifi->a.bar + 0xc) != 2) {
		WRITE_ONCE(wifi->tx_paused, false);
		mutex_unlock(&wifi->lock);
		return -EIO;
	}
	drain_tx_in_flight(wifi);
	if (data_tx_in_flight(wifi) || wifi->command_failed ||
	    READ_ONCE(wifi->stopping) || readl(wifi->a.bar + 8) != 2) {
		ret = data_tx_in_flight(wifi) ? -EBUSY : -EIO;
		dev_warn(&c->pdev->dev,
			 "Alpha TX drain did not settle before sleep (%d); falling back to warm-reset sleep\n",
			 ret);
		goto out_unpause;
	}
	/* From here on only this thread talks to the firmware. */
	data_quiesce(wifi);
	ret = alpha_host_power(wifi, true);
	if (ret)
		goto out_unpause;
	wifi->host_sleep_sent = true;
	WRITE_ONCE(wifi->transport_paused, true);
	mutex_unlock(&wifi->lock);

	for (i = 0; i < c->alpha_irqs.count; i++)
		synchronize_irq(pci_irq_vector(c->alpha_irqs.pdev, i));
	cancel_work_sync(&wifi->link_work);
	/*
	 * A burst the data paths saw before data_quiesce() is stale after
	 * resume; ps_restart() starts ps_work again for a hold.
	 */
	cancel_delayed_work_sync(&wifi->ps_work);
	atomic_set(&wifi->ps_burst_requested, 0);

	/* Match the regulatory notifier's lock order for suspend unwind. */
	rtnl_lock();
	/*
	 * The interrupts are quiet, so nothing schedules rx_napi any more:
	 * let a poll still running finish before the transport sleeps. Under
	 * RTNL the interface cannot go up or down, and a disabled NAPI would
	 * never look idle, so rx_napi_on decides.
	 */
	if (READ_ONCE(wifi->rx_napi_on))
		napi_synchronize(&wifi->rx_napi);
	mutex_lock(&wifi->lock);
	ret = alpha_transport_state(wifi, true);
	if (!ret) {
		wifi->transport_sleep_sent = true;
		mutex_unlock(&wifi->lock);
		rtnl_unlock();
		return 0;
	}
	if (alpha_resume_locked(wifi)) {
		dev_warn(&c->pdev->dev,
			 "Alpha host wake failed during suspend unwind\n");
		WRITE_ONCE(wifi->stopping, true);
		wifi->command_failed = true;
	}
	mutex_unlock(&wifi->lock);
	rtnl_unlock();
	return ret;

out_unpause:
	WRITE_ONCE(wifi->tx_paused, false);
	data_unquiesce(wifi);
	/* Not after a command fault in the sleep commands above. */
	if (data_tx_open(wifi) && (wifi->data_rings_open & BIT(5)))
		netif_wake_queue(wifi->netdev);
	mutex_unlock(&wifi->lock);
	return ret;
}

int centauri_t6050_wifi_suspend(struct centauri_t6050 *c)
{
	struct centauri_t6050_wifi *wifi = c->wifi;
	int ret;

	if (!wifi)
		return 0;
	/* awdl: AWDL does not sleep with the station; stop it and remove awdl0 */
	cancel_delayed_work_sync(&wifi->awdl_work);
	awdl_destroy(wifi, true, AWDL_REASON_SUSPEND);
	ret = alpha_suspend(c, wifi);
	if (ret)
		ps_restart(wifi);
	return ret;
}

int centauri_t6050_wifi_resume(struct centauri_t6050 *c)
{
	struct centauri_t6050_wifi *wifi = c->wifi;
	int ret;

	if (!wifi)
		return 0;
	rtnl_lock();
	mutex_lock(&wifi->lock);
	ret = alpha_resume_locked(wifi);
	mutex_unlock(&wifi->lock);
	rtnl_unlock();
	if (!ret)
		ps_restart(wifi);
	return ret;
}

static int wifi_suspend(struct wiphy *wiphy, struct cfg80211_wowlan *wowlan)
{
	struct centauri_t6050_wifi *wifi =
		*(struct centauri_t6050_wifi **)wiphy_priv(wiphy);
	int ret = 0;

	mutex_lock(&wifi->lock);
	if (wowlan) {
		ret = (wowlan->any && wifi->connected && !wifi->connecting &&
		       !wifi->disconnect_pending && !wifi->command_failed &&
		       !READ_ONCE(wifi->stopping)) ? 0 : 1;
		wifi->pm_wowlan_armed = !ret;
		mutex_unlock(&wifi->lock);
		return ret;
	}
	wifi->pm_wowlan_armed = false;
	/* cfg80211 already called normal leave; do not send another command. */
	if (wifi->pm_prepared)
		ret = wifi->pm_disconnect.error;
	mutex_unlock(&wifi->lock);
	return ret;
}

static int wifi_resume(struct wiphy *wiphy)
{
	/* Control owns recovery and fresh registration; old Wi-Fi state may be gone. */
	(void)wiphy;
	return 0;
}

static int wifi_power_mgmt(struct wiphy *wiphy, struct net_device *netdev,
			   bool enabled, int timeout)
{
	struct centauri_t6050_wifi *wifi =
		*(struct centauri_t6050_wifi **)wiphy_priv(wiphy);
	u8 mode = enabled ? 0 : 3;
	int ret;

	mutex_lock(&wifi->lock);
	/* Under the mutex: once stopping, no command and no fault from one. */
	if (!wifi->configured || READ_ONCE(wifi->stopping))
		ret = -ENETDOWN;
	else if (enabled && wifi->ps_suppressed)
		/* ps_worker() turns it on once the traffic stops. */
		ret = 0;
	else
		ret = command(wifi, 7, &mode, sizeof(mode));
	if (!ret) {
		bool changed = wifi->ps_user != enabled;

		WRITE_ONCE(wifi->ps_user, enabled);
		if (!enabled)
			WRITE_ONCE(wifi->ps_suppressed, false);
		if (changed)
			ps_invalidate(wifi);
	}
	mutex_unlock(&wifi->lock);
	return ret;
}

static void wifi_regulatory(struct wiphy *wiphy,
			    struct regulatory_request *request)
{
	struct centauri_t6050_wifi *wifi =
		*(struct centauri_t6050_wifi **)wiphy_priv(wiphy);
	u8 country[3] = { request->alpha2[0], request->alpha2[1], 1 };
	bool named = country[0] >= 'A' && country[0] <= 'Z' &&
		     country[1] >= 'A' && country[1] <= 'Z';

	mutex_lock(&wifi->lock);
	if (named)
		memcpy(wifi->awdl_country, country, 2);
	if (wifi->host_sleep_sent) {
		/* Keep the last named country across cfg80211's world updates. */
		if (named)
			memcpy(wifi->country_deferred, country, sizeof(country));
		wifi->regulatory_deferred = true;
	} else {
		if (wifi->configured && !READ_ONCE(wifi->stopping) &&
		    !wifi->command_failed && named &&
		    readl(wifi->a.bar + 8) == 2)
			country_set(wifi, country);
		/* cfg80211 has just recomputed the channel flags. */
		channels_apply(wifi);
	}
	mutex_unlock(&wifi->lock);
}

static void fill_station(struct centauri_t6050_wifi *wifi, struct station_info *sinfo)
{
	struct net_device_stats now;

	if (!wifi->scan_request &&
	    time_after_eq(jiffies, wifi->station_signal_at + HZ)) {
		wifi->station_signal_valid = false;
		wifi->station_signal_at = jiffies;
		query_link_status(wifi);
	}
	sinfo->filled |= BIT_ULL(NL80211_STA_INFO_CONNECTED_TIME) |
			 BIT_ULL(NL80211_STA_INFO_RX_BYTES64) |
			 BIT_ULL(NL80211_STA_INFO_TX_BYTES64) |
			 BIT_ULL(NL80211_STA_INFO_RX_PACKETS) |
			 BIT_ULL(NL80211_STA_INFO_TX_PACKETS);
	sinfo->connected_time = (jiffies - wifi->connected_at) / HZ;
	data_counters_read(wifi, &now);
	sinfo->rx_bytes = now.rx_bytes - wifi->station_start.rx_bytes;
	sinfo->tx_bytes = now.tx_bytes - wifi->station_start.tx_bytes;
	sinfo->rx_packets = now.rx_packets - wifi->station_start.rx_packets;
	sinfo->tx_packets = now.tx_packets - wifi->station_start.tx_packets;
	if (wifi->station_signal_valid) {
		sinfo->filled |= BIT_ULL(NL80211_STA_INFO_SIGNAL);
		sinfo->signal = wifi->station_signal;
	}
}

static int wifi_get_station(struct wiphy *wiphy, struct wireless_dev *wdev,
			    const u8 *mac, struct station_info *sinfo)
{
	struct centauri_t6050_wifi *wifi =
		*(struct centauri_t6050_wifi **)wiphy_priv(wiphy);
	int ret = 0;

	mutex_lock(&wifi->lock);
	if (wdev != &wifi->wdev || !wifi->connected ||
	    READ_ONCE(wifi->stopping) || !ether_addr_equal(mac, wifi->bssid))
		ret = -ENOENT;
	else
		fill_station(wifi, sinfo);
	mutex_unlock(&wifi->lock);
	return ret;
}

static int wifi_dump_station(struct wiphy *wiphy, struct wireless_dev *wdev,
			     int index, u8 *mac, struct station_info *sinfo)
{
	struct centauri_t6050_wifi *wifi =
		*(struct centauri_t6050_wifi **)wiphy_priv(wiphy);
	int ret = 0;

	mutex_lock(&wifi->lock);
	if (index || wdev != &wifi->wdev || !wifi->connected ||
	    READ_ONCE(wifi->stopping))
		ret = -ENOENT;
	else {
		ether_addr_copy(mac, wifi->bssid);
		fill_station(wifi, sinfo);
	}
	mutex_unlock(&wifi->lock);
	return ret;
}

static const struct cfg80211_ops wifi_ops = {
	.suspend = wifi_suspend,
	.resume = wifi_resume,
	.scan = wifi_scan,
	.abort_scan = wifi_abort_scan,
	.connect = wifi_connect,
	.disconnect = wifi_disconnect,
	.set_power_mgmt = wifi_power_mgmt,
	.get_station = wifi_get_station,
	.dump_station = wifi_dump_station,
};

static int data_start(struct centauri_t6050_wifi *wifi);
static int data_ring_open(struct centauri_t6050_wifi *wifi, unsigned int id);

static int net_open(struct net_device *netdev)
{
	struct centauri_t6050_wifi *wifi =
		*(struct centauri_t6050_wifi **)netdev_priv(netdev);
	int ret;

	netif_carrier_off(netdev);
	netif_stop_queue(netdev);
	napi_enable(&wifi->rx_napi);
	WRITE_ONCE(wifi->rx_napi_on, true);
	mutex_lock(&wifi->lock);
	ret = wifi->configured ? data_start(wifi) : -ENETDOWN;
	mutex_unlock(&wifi->lock);
	if (ret) {
		WRITE_ONCE(wifi->rx_napi_on, false);
		napi_disable(&wifi->rx_napi);
		return ret;
	}
	/* Frames that arrived while the interface was down. */
	data_rx_schedule(wifi);
	return 0;
}

static int net_stop(struct net_device *netdev)
{
	struct centauri_t6050_wifi *wifi =
		*(struct centauri_t6050_wifi **)netdev_priv(netdev);

	cancel_scan(wifi);
	netif_stop_queue(netdev);
	data_tx_flush(wifi);
	/* The link worker drops what arrives from now on. */
	WRITE_ONCE(wifi->rx_napi_on, false);
	napi_disable(&wifi->rx_napi);
	/* A poll cut short by the disable can leave frames: repost them. */
	data_kick(wifi);
	/* awdl: AWDL goes down with the station (it shares its rings). */
	if (READ_ONCE(wifi->awdl_dev) || READ_ONCE(wifi->awdl_started)) {
		set_bit(AWDL_F_DESTROY, &wifi->awdl_flags);
		mod_delayed_work(system_percpu_wq, &wifi->awdl_work, 0);
	}
	return 0;
}

/*
 * Take data_tx_lock from the transmit path. The stack calls it with bottom
 * halves off. Netpoll can call it with interrupts off, on a CPU whose process
 * context holds the lock (spin_lock_bh): never spin there.
 */
static bool data_tx_lock_xmit(struct centauri_t6050_wifi *wifi)
{
	if (unlikely(irqs_disabled()))
		return spin_trylock(&wifi->data_tx_lock);
	spin_lock(&wifi->data_tx_lock);
	return true;
}

static netdev_tx_t net_transmit(struct sk_buff *skb, struct net_device *netdev)
{
	struct centauri_t6050_wifi *wifi =
		*(struct centauri_t6050_wifi **)netdev_priv(netdev);
	bool more = netdev_xmit_more();

	if (READ_ONCE(wifi->stopping) || !READ_ONCE(wifi->connected) ||
	    skb->len < ETH_HLEN || skb->len > BUFFER_SIZE)
		goto drop;
	if (READ_ONCE(wifi->tx_paused)) {
		netif_stop_queue(netdev);
		return NETDEV_TX_BUSY;
	}
	if (!data_tx_lock_xmit(wifi))
		return NETDEV_TX_BUSY;
	/* A command fault sets command_failed under this lock: no enqueue after it. */
	if (!READ_ONCE(wifi->connected) || READ_ONCE(wifi->command_failed)) {
		spin_unlock(&wifi->data_tx_lock);
		goto drop;
	}
	if (skb_queue_len(&wifi->data_tx_queue) >= DATA_TX_QUEUE_LIMIT) {
		netif_stop_queue(netdev);
		/* The stack retries later: ring for what is already posted. */
		data_tx_doorbell(wifi);
		spin_unlock(&wifi->data_tx_lock);
		return NETDEV_TX_BUSY;
	}
	sk_pacing_shift_update(skb->sk, DATA_TX_PACING_SHIFT);
	/*
	 * Behind the frames already waiting, then post what fits: the frame
	 * stays queued only while the ring or the in-flight cap is full, and
	 * the completions that free a place post it. One doorbell covers a
	 * batch: the stack says when more frames follow.
	 */
	skb_queue_tail(&wifi->data_tx_queue, skb);
	ps_note(wifi, &wifi->ps_tx, 1);
	data_tx_run(wifi, more);
	if (skb_queue_len(&wifi->data_tx_queue) >= DATA_TX_QUEUE_LIMIT) {
		netif_stop_queue(netdev);
		/* No frame follows a stopped queue. */
		data_tx_doorbell(wifi);
	}
	spin_unlock(&wifi->data_tx_lock);
	return NETDEV_TX_OK;

drop:
	netdev->stats.tx_dropped++;
	dev_kfree_skb_any(skb);
	/* The last frame of a batch still owes the doorbell of those before. */
	if (!more && data_tx_lock_xmit(wifi)) {
		data_tx_doorbell(wifi);
		spin_unlock(&wifi->data_tx_lock);
	}
	return NETDEV_TX_OK;
}

static int station_reconfigure(struct centauri_t6050_wifi *wifi, const u8 *address)
{
	const u8 stop[5] = {};
	int ret;

	wifi->configured = false;
	ret = command(wifi, 3, stop, sizeof(stop));
	if (!ret)
		ret = station_configure(wifi, address);
	if (!ret)
		wifi->configured = true;
	return ret;
}

static int net_set_mac_address(struct net_device *netdev, void *data)
{
	struct centauri_t6050_wifi *wifi =
		*(struct centauri_t6050_wifi **)netdev_priv(netdev);
	struct sockaddr *address = data;
	int ret, restore;

	ret = eth_prepare_mac_addr_change(netdev, data);
	if (ret)
		return ret;
	mutex_lock(&wifi->lock);
	if (READ_ONCE(wifi->stopping)) {
		ret = -ENODEV;
		goto out;
	}
	if (!wifi->configured) {
		ret = -ENETDOWN;
		goto out;
	}
	if (wifi->connecting || wifi->connected || wifi->scan_request ||
	    wifi->disconnect_pending) {
		ret = -EBUSY;
		goto out;
	}
	if (ether_addr_equal(netdev->dev_addr, address->sa_data))
		goto out;

	ret = station_reconfigure(wifi, (const u8 *)address->sa_data);
	if (!ret) {
		eth_commit_mac_addr_change(netdev, data);
	} else {
		restore = station_reconfigure(wifi, netdev->dev_addr);
		if (restore)
			dev_err(&wifi->control->pdev->dev,
				"Wi-Fi MAC restore failed: %d (change: %d)\n",
				restore, ret);
	}
out:
	mutex_unlock(&wifi->lock);
	return ret;
}

static const struct ethtool_ops centauri_ethtool_ops = {
	.get_drvinfo = cfg80211_get_drvinfo,
};

/* awdl0: the carrier (AWDL started) for NetworkManager and friends */
static const struct ethtool_ops awdl_ethtool_ops = {
	.get_link = ethtool_op_get_link,
};

static const struct net_device_ops net_ops = {
	.ndo_open = net_open,
	.ndo_stop = net_stop,
	.ndo_start_xmit = net_transmit,
	.ndo_validate_addr = eth_validate_addr,
	.ndo_set_mac_address = net_set_mac_address,
};

/*
 * awdl: awdl0, the AWDL interface as an Ethernet device. The firmware's AWDL
 * interface is driven by the ACI probe (debugfs aci): its configure creates
 * awdl0, its start puts the carrier on, its stop removes awdl0.
 */
#define AWDL_MTU 1484 /* as macOS's awdl0 and brcmfmac's */

/* What awdl_unicast() did with a frame */
enum { AWDL_TX_DONE, AWDL_TX_KEPT, AWDL_TX_FULL };

/*
 * awdl: send a unicast frame on its peer's ring, or keep it for the link
 * the first frame to a peer asks for. AWDL_TX_DONE: posted (*sent) or to be
 * dropped; AWDL_TX_KEPT: it waits for the link (awdl_work posts or drops
 * it); AWDL_TX_FULL: the peer's ring (*@ring) is full (the caller stops
 * the queue).
 * Caller holds data_tx_lock.
 */
static int awdl_unicast(struct centauri_t6050_wifi *wifi, struct sk_buff *skb,
			bool *sent, unsigned int *ring)
{
	const u8 *mac = skb->data;
	struct awdl_link *link;
	int i = awdl_link_slot(wifi, mac, true);

	if (i < 0)
		return AWDL_TX_DONE;
	link = &wifi->awdl_link[i];
	switch (link->state) {
	case AWDL_LINK_READY:
		if (awdl_tr_full(wifi, i)) {
			*ring = i;
			return AWDL_TX_FULL;
		}
		*sent = awdl_tr_post(wifi, i, skb);
		if (!*sent)
			wifi->awdl_tr[i].dropped++;
		return AWDL_TX_DONE;
	case AWDL_LINK_FAILED:
		if (time_before(jiffies, link->at + AWDL_LINK_RETRY))
			return AWDL_TX_DONE;
		fallthrough;
	case AWDL_LINK_NONE:
		awdl_link_set(wifi, i, AWDL_LINK_NEED, mac);
		mod_delayed_work(system_percpu_wq, &wifi->awdl_work, 0);
		fallthrough;
	default:
		if (skb_queue_len(&link->pending) >= AWDL_LINK_PENDING)
			return AWDL_TX_DONE;
		__skb_queue_tail(&link->pending, skb);
		return AWDL_TX_KEPT;
	}
}

static netdev_tx_t awdl_xmit(struct sk_buff *skb, struct net_device *dev)
{
	struct centauri_t6050_wifi *wifi =
		*(struct centauri_t6050_wifi **)netdev_priv(dev);
	unsigned int length = skb->len;
	int level = READ_ONCE(awdl), what = AWDL_TX_DONE;
	unsigned int skb_tr = AWDL_TR_MC;
	bool sent = false;

	if (READ_ONCE(wifi->stopping) || !READ_ONCE(wifi->awdl_started) ||
	    length < ETH_HLEN || length + AWDL_LLC_HLEN > BUFFER_SIZE)
		goto drop;
	if (!data_tx_lock_xmit(wifi))
		return NETDEV_TX_BUSY;
	if (is_multicast_ether_addr(skb->data)) {
		if (level >= AWDL_TX_MC && awdl_tr_full(wifi, AWDL_TR_MC))
			what = AWDL_TX_FULL;
		else if (level >= AWDL_TX_MC)
			sent = awdl_tr_post(wifi, AWDL_TR_MC, skb);
		if (what == AWDL_TX_DONE && !sent)
			wifi->awdl_tr[AWDL_TR_MC].dropped++;
	} else if (level >= AWDL_TX_UC) {
		what = awdl_unicast(wifi, skb, &sent, &skb_tr);
	}
	if (what == AWDL_TX_FULL) {
		struct awdl_tr *tr = &wifi->awdl_tr[skb_tr];

		/*
		 * A ring full for AWDL_TX_STALL without one completion (one
		 * that never came holds its buffer): drop instead of holding
		 * every other peer and multicast behind it.
		 */
		if (!tr->full_at) {
			tr->full_at = jiffies ?: 1;
		} else if (time_after(jiffies, tr->full_at + AWDL_TX_STALL)) {
			tr->dropped++;
			spin_unlock(&wifi->data_tx_lock);
			goto drop;
		}
		/*
		 * awdl_tx_reap() wakes the queue once a buffer is free: both
		 * run under data_tx_lock, so the wake cannot come first. The
		 * stack sends the frame again then.
		 */
		netif_stop_queue(dev);
		wifi->awdl_tx_stopped = true;
		spin_unlock(&wifi->data_tx_lock);
		return NETDEV_TX_BUSY;
	}
	if (sent) {
		dev->stats.tx_packets++;
		dev->stats.tx_bytes += length;
	}
	spin_unlock(&wifi->data_tx_lock);
	if (what == AWDL_TX_KEPT)
		return NETDEV_TX_OK;
	if (sent) {
		dev_consume_skb_any(skb);
		return NETDEV_TX_OK;
	}
drop:
	dev->stats.tx_dropped++;
	dev_kfree_skb_any(skb);
	return NETDEV_TX_OK;
}

static const struct net_device_ops awdl_netdev_ops = {
	.ndo_start_xmit = awdl_xmit,
	.ndo_validate_addr = eth_validate_addr,
};

static void awdl_notify(struct centauri_t6050_wifi *wifi, u8 reason);

/*
 * Remove awdl0. With @stop, stop the firmware's AWDL interface first if it
 * runs (the probe's stop already did, a halt or removal needs none). The
 * control API's listeners learn why (@reason, AWDL_REASON_*).
 */
static void awdl_destroy(struct centauri_t6050_wifi *wifi, bool stop,
			 u8 reason)
{
	struct net_device *dev;
	bool notify = false;
	int ret;

	mutex_lock(&wifi->awdl_mutex);
	/* A removal asked for by wlan0's stop is this one */
	clear_bit(AWDL_F_DESTROY, &wifi->awdl_flags);
	dev = wifi->awdl_dev;
	/* Also a start that never got its awdl0 (the control API's) */
	if (!dev && !(stop && READ_ONCE(wifi->awdl_started)))
		goto out;
	notify = true;
	if (dev) {
		spin_lock_bh(&wifi->data_rx_lock);
		WRITE_ONCE(wifi->awdl_dev, NULL);
		__skb_queue_purge(&wifi->awdl_rx_frames);
		spin_unlock_bh(&wifi->data_rx_lock);
	}
	/* Also a barrier: a wifi->lock holder that saw awdl0 is done with it. */
	mutex_lock(&wifi->lock);
	if (stop && wifi->awdl_started && !READ_ONCE(wifi->stopping) &&
	    !wifi->command_failed && wifi->configured) {
		const u8 payload[5] = {};

		wifi->command_ifidx = AWDL_HW_INDEX;
		ret = command(wifi, 3, payload, sizeof(payload));
		wifi->command_ifidx = ACI_IF_STATION;
		dev_info(&wifi->control->pdev->dev, "AWDL: interface stopped: %d\n",
			 ret);
	}
	/* Without @stop the firmware's state is the caller's to tell */
	if (stop)
		WRITE_ONCE(wifi->awdl_started, false);
	memset(wifi->awdl_peers, 0, sizeof(wifi->awdl_peers));
	wifi->awdl_sync_count = 0;
	wifi->awdl_aw_count = 0;
	eth_zero_addr(wifi->awdl_parent);
	eth_zero_addr(wifi->awdl_root);
	eth_zero_addr(wifi->awdl_forced);
	mutex_unlock(&wifi->lock);
	if (dev) {
		/* RX: the frames in flight to it were taken under data_rx_lock */
		synchronize_net();
		dev_info(&wifi->control->pdev->dev, "AWDL: %s removed\n",
			 dev->name);
		unregister_netdev(dev);
	}
	/*
	 * TX is closed (awdl_started, and the device is gone): the links end,
	 * their rings stay bound to their peers.
	 */
	spin_lock_bh(&wifi->data_tx_lock);
	for (unsigned int i = 1; i < AWDL_TR_COUNT; i++)
		awdl_link_set(wifi, i, AWDL_LINK_NONE, NULL);
	spin_unlock_bh(&wifi->data_tx_lock);
	if (dev)
		free_netdev(dev);
	/* Its neighbours went with awdl0 */
	memset(wifi->awdl_neigh, 0, sizeof(wifi->awdl_neigh));
	wifi->awdl_neigh_failed = false;
out:
	mutex_unlock(&wifi->awdl_mutex);
	if (notify)
		awdl_notify(wifi, reason);
}

/* Create awdl0 with @addr, the address the firmware's AWDL interface has. */
static int awdl_create(struct centauri_t6050_wifi *wifi, const u8 *addr)
{
	struct net_device *dev;
	int ret;

	if (!is_valid_ether_addr(addr))
		return -EINVAL;
	mutex_lock(&wifi->awdl_mutex);
	dev = wifi->awdl_dev;
	if (dev && ether_addr_equal(dev->dev_addr, addr)) {
		mutex_unlock(&wifi->awdl_mutex);
		return 0;
	}
	mutex_unlock(&wifi->awdl_mutex);
	/* Configured again with another address: a new awdl0 */
	awdl_destroy(wifi, false, AWDL_REASON_RECONFIGURE);
	mutex_lock(&wifi->awdl_mutex);
	ret = -EBUSY;
	if (READ_ONCE(wifi->stopping) || wifi->awdl_dev)
		goto out;
	ret = -ENOMEM;
	/*
	 * A name the driver chose (NET_NAME_USER), as cfg80211 gives a
	 * wdev's: udev's NamePolicy then leaves it alone instead of renaming
	 * an enumerated awdl0 after its PCI path (enp1s0f0).
	 */
	dev = alloc_netdev(sizeof(struct centauri_t6050_wifi *), "awdl%d",
			   NET_NAME_USER, ether_setup);
	if (!dev)
		goto out;
	*(struct centauri_t6050_wifi **)netdev_priv(dev) = wifi;
	dev->netdev_ops = &awdl_netdev_ops;
	dev->ethtool_ops = &awdl_ethtool_ops;
	eth_hw_addr_set(dev, addr);
	dev->min_mtu = 1280;
	dev->max_mtu = BUFFER_SIZE - AWDL_FRAME_HLEN;
	dev->mtu = AWDL_MTU;
	/* TX copies the frame into its slot (skb_copy_bits()): paged is fine */
	dev->hw_features = NETIF_F_SG;
	dev->features = NETIF_F_SG;
	SET_NETDEV_DEV(dev, &wifi->control->pdev->dev);
	netif_carrier_off(dev);
	ret = register_netdev(dev);
	if (ret) {
		free_netdev(dev);
		goto out;
	}
	mutex_lock(&wifi->lock);
	spin_lock_bh(&wifi->data_tx_lock);
	memset(wifi->awdl_tx_status, 0, sizeof(wifi->awdl_tx_status));
	wifi->awdl_tx_failed_logged = 0;
	spin_unlock_bh(&wifi->data_tx_lock);
	spin_lock_bh(&wifi->data_rx_lock);
	WRITE_ONCE(wifi->awdl_dev, dev);
	spin_unlock_bh(&wifi->data_rx_lock);
	if (wifi->awdl_started)
		netif_carrier_on(dev);
	mutex_unlock(&wifi->lock);
	dev_info(&wifi->control->pdev->dev, "AWDL: %s as %pM (awdl=%d)\n",
		 dev->name, addr, READ_ONCE(awdl));
	/* awdl_sync, if AWDL already runs (the start kicks it otherwise) */
	queue_delayed_work(system_percpu_wq, &wifi->awdl_work, AWDL_SYNC_FIRST);
out:
	mutex_unlock(&wifi->awdl_mutex);
	return ret;
}

/*
 * awdl: AwdlOpenLink (or, with @close, AwdlCloseLink) to @mac, built from the
 * peer's own frames as macOS's setPEER_CACHE_CONTROL does. Caller holds
 * wifi->lock.
 */
static int awdl_link_command(struct centauri_t6050_wifi *wifi, const u8 *mac,
			     bool close)
{
	const struct awdl_peer *peer = NULL;
	u8 payload[AWDL_LINK_MAX];
	size_t size = ETH_ALEN;
	int ret;

	lockdep_assert_held(&wifi->lock);
	if (!wifi->awdl_started || READ_ONCE(wifi->stopping) ||
	    wifi->command_failed || !wifi->configured)
		return -ENETDOWN;
	for (unsigned int i = 0; i < AWDL_PEERS; i++)
		if (wifi->awdl_peers[i].frames &&
		    ether_addr_equal(wifi->awdl_peers[i].mac, mac))
			peer = &wifi->awdl_peers[i];
	if (close) {
		ether_addr_copy(payload, mac);
	} else {
		size = awdl_link_payload(payload, mac,
					 peer && peer->seq_len ? peer->seq : NULL,
					 peer ? peer->seq_len : 0,
					 peer && peer->has_edr ? peer->edr : NULL,
					 peer && peer->has_vht ? peer->vht : NULL);
		if (READ_ONCE(awdl_link_swap))
			swap(payload[AWDL_LINK_SEQUENCE + 2],
			     payload[AWDL_LINK_SEQUENCE + 3]);
		if (READ_ONCE(awdl_link_dps))
			size = awdl_link_add_dps(payload, size);
	}
	wifi->command_ifidx = AWDL_HW_INDEX;
	ret = command(wifi, close ? AWDL_CMD_CLOSE_LINK : AWDL_CMD_OPEN_LINK,
		      payload, size);
	wifi->command_ifidx = ACI_IF_STATION;
	dev_info(&wifi->control->pdev->dev,
		 "AWDL: %s link to %pM (%zu bytes; peer frames %u, sequence %u bytes, EDR %d, VHT %d): %d (firmware status %u)\n",
		 close ? "close" : "open", mac, size, peer ? peer->frames : 0,
		 peer ? peer->seq_len : 0, peer ? peer->has_edr : 0,
		 peer ? peer->has_vht : 0, ret, ret ? wifi->reply_status : 0);
	if (!close && !ret)
		print_hex_dump(KERN_INFO, "AWDL open link: ", DUMP_PREFIX_OFFSET,
			       32, 1, payload, size, false);
	return ret;
}

/*
 * awdl: whether ready link @i to @mac is idle (AWDL_LINK_IDLE), with nothing
 * waiting or in flight on its ring (a completion that never came counts
 * after twice AWDL_RING_IDLE, as awdl_ring_idle()); if so it is set to
 * CLOSE.
 */
static bool awdl_link_idle(struct centauri_t6050_wifi *wifi, unsigned int i,
			   const u8 *mac)
{
	unsigned long rx = awdl_rx_last(wifi, mac);
	struct awdl_link *link = &wifi->awdl_link[i];
	const struct awdl_tr *tr = &wifi->awdl_tr[i];
	bool idle = false;

	if (rx && time_before(jiffies, rx + AWDL_LINK_RX_IDLE))
		return false;
	spin_lock_bh(&wifi->data_tx_lock);
	if (link->state != AWDL_LINK_READY || !ether_addr_equal(link->mac, mac) ||
	    !skb_queue_empty(&link->pending) ||
	    time_before(jiffies, link->at + AWDL_LINK_IDLE) ||
	    time_before(jiffies, tr->used + AWDL_LINK_IDLE))
		goto out;
	for (unsigned int b = 0; b < AWDL_TR_BUFFERS; b++)
		if (tr->busy[b] &&
		    time_before(jiffies, tr->used + 2 * AWDL_RING_IDLE))
			goto out;
	awdl_link_set(wifi, i, AWDL_LINK_CLOSE, NULL);
	idle = true;
out:
	spin_unlock_bh(&wifi->data_tx_lock);
	return idle;
}

/*
 * awdl: move the links on (see struct awdl_link). Returns true while one
 * waits for the firmware.
 */
static bool awdl_links_run(struct centauri_t6050_wifi *wifi)
{
	bool waiting = false;

	for (unsigned int i = 1; i < AWDL_TR_COUNT; i++) {
		struct awdl_link *link = &wifi->awdl_link[i];
		struct sk_buff *skb;
		u8 state, mac[ETH_ALEN];
		unsigned long at;
		int ret;

		spin_lock_bh(&wifi->data_tx_lock);
		state = link->state;
		at = link->at;
		ether_addr_copy(mac, link->mac);
		spin_unlock_bh(&wifi->data_tx_lock);
		switch (state) {
		case AWDL_LINK_NEED:
		case AWDL_LINK_CLOSE:
			mutex_lock(&wifi->lock);
			ret = awdl_link_command(wifi, mac,
						state == AWDL_LINK_CLOSE);
			mutex_unlock(&wifi->lock);
			spin_lock_bh(&wifi->data_tx_lock);
			/* The link event may have come during the command */
			if (link->state == state &&
			    ether_addr_equal(link->mac, mac))
				awdl_link_set(wifi, i,
					      state == AWDL_LINK_NEED ?
						      (ret ? AWDL_LINK_FAILED :
							     AWDL_LINK_OPENING) :
					      /* Frames came meanwhile: again */
					      skb_queue_empty(&link->pending) ?
						      AWDL_LINK_NONE :
						      AWDL_LINK_NEED,
					      NULL);
			waiting |= link->state == AWDL_LINK_OPENING ||
				   link->state == AWDL_LINK_UP;
			/* Frames came while it closed: open it at once */
			if (link->state == AWDL_LINK_NEED)
				mod_delayed_work(system_percpu_wq,
						 &wifi->awdl_work, 0);
			spin_unlock_bh(&wifi->data_tx_lock);
			break;
		case AWDL_LINK_OPENING:
			waiting = true;
			if (time_before(jiffies, at + AWDL_LINK_WAIT))
				break;
			/* No link event: try the ring anyway (the boot shows which) */
			dev_info(&wifi->control->pdev->dev,
				 "AWDL: no link event for %pM in %u ms; opening its ring\n",
				 mac, jiffies_to_msecs(AWDL_LINK_WAIT));
			spin_lock_bh(&wifi->data_tx_lock);
			if (link->state == AWDL_LINK_OPENING)
				link->state = AWDL_LINK_UP;
			state = link->state;
			spin_unlock_bh(&wifi->data_tx_lock);
			if (state != AWDL_LINK_UP)
				break;
			fallthrough;
		case AWDL_LINK_UP:
			mutex_lock(&wifi->lock);
			ret = wifi->awdl_started ? awdl_tr_open(wifi, i, mac) :
						   -ENETDOWN;
			mutex_unlock(&wifi->lock);
			spin_lock_bh(&wifi->data_tx_lock);
			if (link->state != AWDL_LINK_UP ||
			    !ether_addr_equal(link->mac, mac)) {
				spin_unlock_bh(&wifi->data_tx_lock);
				break;
			}
			if (ret == -EBUSY) {
				/* A scan or connect: again shortly */
				waiting = true;
			} else if (ret) {
				awdl_link_set(wifi, i, AWDL_LINK_FAILED, NULL);
			} else {
				link->state = AWDL_LINK_READY;
				link->at = jiffies;	/* for AWDL_LINK_IDLE */
				while ((skb = __skb_dequeue(&link->pending))) {
					if (awdl_tr_post(wifi, i, skb)) {
						skb->dev->stats.tx_packets++;
						skb->dev->stats.tx_bytes += skb->len;
						dev_consume_skb_any(skb);
					} else {
						wifi->awdl_tr[i].dropped++;
						skb->dev->stats.tx_dropped++;
						dev_kfree_skb_any(skb);
					}
				}
			}
			spin_unlock_bh(&wifi->data_tx_lock);
			break;
		case AWDL_LINK_READY:
			if (awdl_link_idle(wifi, i, mac)) {
				waiting = true;	/* the close, at the next run */
				dev_dbg(&wifi->control->pdev->dev,
					"AWDL: link to %pM idle; closing it\n",
					mac);
			}
			break;
		case AWDL_LINK_RECYCLE: {
			u8 old[ETH_ALEN];

			spin_lock_bh(&wifi->data_tx_lock);
			ether_addr_copy(old, link->old);
			spin_unlock_bh(&wifi->data_tx_lock);
			mutex_lock(&wifi->lock);
			/* The old peer's firmware link first (a refusal is fine) */
			awdl_link_command(wifi, old, true);
			ret = wifi->awdl_started ? awdl_tr_close(wifi, i) : -ENETDOWN;
			mutex_unlock(&wifi->lock);
			spin_lock_bh(&wifi->data_tx_lock);
			if (link->state == AWDL_LINK_RECYCLE &&
			    ether_addr_equal(link->mac, mac) && ret == -EBUSY) {
				waiting = true;	/* a scan or connect: again shortly */
			} else if (link->state == AWDL_LINK_RECYCLE &&
				   ether_addr_equal(link->mac, mac)) {
				if (ret)
					awdl_link_set(wifi, i, AWDL_LINK_FAILED, NULL);
				else if (is_zero_ether_addr(mac))
					awdl_link_set(wifi, i, AWDL_LINK_NONE, NULL);
				else
					link->state = AWDL_LINK_NEED;
			}
			waiting |= link->state == AWDL_LINK_NEED;
			spin_unlock_bh(&wifi->data_tx_lock);
			break;
		}
		default:
			break;
		}
	}
	return waiting;
}

/*
 * awdl_sync: the peer to follow. The parent already followed stays while it
 * is heard (AWDL_SYNC_KEEP) and still names the master we follow: the
 * master is heard only now and then, and choosing afresh each time made the
 * parent swap between it and a peer of distance 1 every 2-6 s (airdrop-13),
 * each swap a new timing for the firmware, during which a peer's unicast
 * missed our windows. Otherwise, among the peers whose sync parameters came
 * in the last AWDL_SYNC_FRESH: the master is the one with the highest
 * metric the peers name (ties: the higher address), never ourselves; the
 * parent is that master when it is heard, else the peer closest to it, then
 * the loudest. A parent debugfs forced wins while it is heard. Unlike
 * macOS, our own metric is not compared: we always join the peers' tree.
 * Caller holds wifi->lock.
 */
static const struct awdl_peer *awdl_sync_parent(struct centauri_t6050_wifi *wifi,
						 const u8 *own)
{
	const struct awdl_peer *best = NULL;
	u8 root[ETH_ALEN] = {};
	bool have = false;
	u32 metric = 0;
	unsigned int i;

	for (i = 0; !is_zero_ether_addr(wifi->awdl_forced) && i < AWDL_PEERS;
	     i++) {
		const struct awdl_peer *p = &wifi->awdl_peers[i];

		if (p->frames && p->sync_seen &&
		    time_before(jiffies, p->sync_seen + AWDL_SYNC_FRESH) &&
		    ether_addr_equal(p->mac, wifi->awdl_forced))
			return p;
	}
	if (!is_zero_ether_addr(wifi->awdl_forced))
		return NULL;
	for (i = 0; wifi->awdl_sync_count && i < AWDL_PEERS; i++) {
		const struct awdl_peer *p = &wifi->awdl_peers[i];

		if (!p->frames || !p->sync_seen ||
		    !ether_addr_equal(p->mac, wifi->awdl_parent) ||
		    !ether_addr_equal(p->sync.master, wifi->awdl_root) ||
		    ether_addr_equal(p->sync.master, own) ||
		    time_after(jiffies, p->sync_seen + AWDL_SYNC_KEEP))
			continue;
		return p;
	}
	for (i = 0; i < AWDL_PEERS; i++) {
		const struct awdl_peer *p = &wifi->awdl_peers[i];

		if (!p->frames || !p->sync_seen ||
		    time_after(jiffies, p->sync_seen + AWDL_SYNC_FRESH))
			continue;
		if (ether_addr_equal(p->sync.master, own) ||
		    !is_valid_ether_addr(p->sync.master))
			continue;
		if (!have || p->sync.master_metric > metric ||
		    (p->sync.master_metric == metric &&
		     memcmp(p->sync.master, root, ETH_ALEN) > 0)) {
			ether_addr_copy(root, p->sync.master);
			metric = p->sync.master_metric;
			have = true;
		}
	}
	if (!have)
		return NULL;
	for (i = 0; i < AWDL_PEERS; i++) {
		const struct awdl_peer *p = &wifi->awdl_peers[i];

		if (!p->frames || !p->sync_seen ||
		    time_after(jiffies, p->sync_seen + AWDL_SYNC_FRESH) ||
		    !ether_addr_equal(p->sync.master, root))
			continue;
		if (ether_addr_equal(p->mac, root))
			return p;
		if (!best || p->sync.distance < best->sync.distance ||
		    (p->sync.distance == best->sync.distance &&
		     p->rssi > best->rssi))
			best = p;
	}
	return best;
}

/*
 * The firmware's default value of AWDL TLV @tag (its GetSystemCaps reply,
 * kept at bring-up) into @out, @size bytes; false when it has none.
 */
static bool awdl_default_tlv(struct centauri_t6050_wifi *wifi, u16 tag,
			     u8 *out, size_t size)
{
	const u8 *caps = wifi->system_caps;
	size_t total = wifi->system_caps_blob.size, pos = 0;

	while (pos + 4 <= total) {
		u16 t = get_unaligned_le16(caps + pos);
		u16 length = get_unaligned_le16(caps + pos + 2);

		if (length > total - pos - 4)
			break;
		if (t == tag && length >= size) {
			memcpy(out, caps + pos + 4, size);
			return true;
		}
		pos += 4 + length;
	}
	return false;
}

/*
 * awdl_sync: give the firmware the parent to follow, as macOS's
 * programChipWithNewMaster() does (centauri_awdl.h). Returns true while
 * awdl_sync runs, so that the worker comes back. Caller holds wifi->lock.
 */
static bool awdl_sync_run(struct centauri_t6050_wifi *wifi)
{
	static const u8 extra_default[AWDL_ELECTION_EXTRA_SIZE] = {
		0x03, 0xc9, 0xba, 0xce, 0x01, 0x03, 0x04, 0x00, 0x00, 0x02,
		[42] = 0x06 };
	u8 payload[2 * 4 + AWDL_ELECTION_SIZE + AWDL_ELECTION_EXTRA_SIZE];
	u8 *election = payload + 4, *extra = payload + 8 + AWDL_ELECTION_SIZE;
	struct device *dev = &wifi->control->pdev->dev;
	struct net_device *adev = READ_ONCE(wifi->awdl_dev);
	const struct awdl_peer *parent;
	struct awdl_sync_info info;
	u8 parent_mac[ETH_ALEN];
	unsigned int age;
	bool same, joined;
	s8 rssi;
	int ret, ret2;

	lockdep_assert_held(&wifi->lock);
	/* awdl_destroy() frees awdl0 only after it took wifi->lock */
	if (!READ_ONCE(awdl_sync) || !wifi->awdl_started || !adev ||
	    READ_ONCE(wifi->stopping) || wifi->command_failed ||
	    !wifi->configured)
		return false;
	parent = awdl_sync_parent(wifi, adev->dev_addr);
	if (!parent)
		return true;
	/* command() drains the event ring: the peer slot can be reused */
	info = parent->sync;
	ether_addr_copy(parent_mac, parent->mac);
	rssi = parent->rssi;
	age = jiffies_to_msecs(jiffies - parent->sync_seen);
	same = wifi->awdl_sync_count &&
	       ether_addr_equal(wifi->awdl_parent, parent_mac) &&
	       ether_addr_equal(wifi->awdl_root, info.master);
	/*
	 * The AW events name the parent we follow (or, following the master
	 * itself, the master) and the tree's master: the firmware joined
	 */
	joined = wifi->awdl_aw_count &&
		 ether_addr_equal(wifi->awdl_aw + AWDL_AW_SYNC, info.master);
	if (same && joined)
		wifi->awdl_sync_tries = 0;
	if (same &&
	    (joined ||
	     time_before(jiffies, wifi->awdl_synced_at + AWDL_SYNC_RETRY) ||
	     (wifi->awdl_sync_tries >= AWDL_SYNC_TRIES &&
	      time_before(jiffies, wifi->awdl_synced_at + AWDL_SYNC_SLOW))))
		return true;
	if (wifi->awdl_sync_count &&
	    time_before(jiffies, wifi->awdl_synced_at + AWDL_SYNC_GAP))
		return true;
	/* The parent's timing must be recent: wait for its next frame */
	if (time_after(jiffies, parent->sync_seen + AWDL_SYNC_AGE))
		return true;

	if (!awdl_default_tlv(wifi, AWDL_TLV_ELECTION_EXTRA, extra,
			      AWDL_ELECTION_EXTRA_SIZE))
		memcpy(extra, extra_default, AWDL_ELECTION_EXTRA_SIZE);
	awdl_election_extra(extra, parent_mac, &info);
	awdl_election(election, &info, READ_ONCE(awdl_self_metric));
	put_unaligned_le16(AWDL_TLV_ELECTION, payload);
	put_unaligned_le16(AWDL_ELECTION_SIZE, payload + 2);
	put_unaligned_le16(AWDL_TLV_ELECTION_EXTRA, extra - 4);
	put_unaligned_le16(AWDL_ELECTION_EXTRA_SIZE, extra - 2);

	wifi->command_ifidx = AWDL_HW_INDEX;
	/* setAWDL_AWDL_ADVERTISERS: 0xfe00 alone */
	ret = command(wifi, AWDL_CMD_SET_CONFIG, extra - 4,
		      4 + AWDL_ELECTION_EXTRA_SIZE);
	/* setAWDL_ELECTION_PARAMS: 0xff05 and 0xfe00 */
	ret2 = ret ? ret : command(wifi, AWDL_CMD_SET_CONFIG, payload,
				   sizeof(payload));
	wifi->command_ifidx = ACI_IF_STATION;

	wifi->awdl_sync_count++;
	/* A command that failed (ring full, refused) is not a try */
	if (!ret && !ret2)
		wifi->awdl_sync_tries = same ? wifi->awdl_sync_tries + 1 : 1;
	wifi->awdl_synced_at = jiffies;
	wifi->awdl_sync_ret = ret ? ret : ret2;
	ether_addr_copy(wifi->awdl_parent, parent_mac);
	ether_addr_copy(wifi->awdl_root, info.master);
	/* Retries of the same parent: the first few, then every 12th */
	if (!same || wifi->awdl_sync_count <= 8 || !(wifi->awdl_sync_count % 12))
		dev_info(dev,
		 "AWDL sync %u: parent %pM (master %pM, distance %u, metric %u, election v%u, rssi %d, frame %u ms old%s): %d, %d (firmware status %u)\n",
		 wifi->awdl_sync_count, parent_mac, info.master, info.distance,
		 info.master_metric, info.election, rssi, age,
		 is_zero_ether_addr(wifi->awdl_forced) ? "" : ", forced", ret,
		 ret2, ret || ret2 ? wifi->reply_status : 0);
	if (wifi->awdl_sync_count <= 4)
		print_hex_dump(KERN_INFO, "AWDL sync: ", DUMP_PREFIX_OFFSET, 32,
			       1, payload, sizeof(payload), false);
	return true;
}

/*
 * The 5 GHz channel for our sequences: 149 where the regulatory domain
 * lets us transmit on it at 80 MHz, else 44, else 0 (none: channel 6 only).
 */
static u8 awdl_channel_5g(struct centauri_t6050_wifi *wifi)
{
	static const struct {
		u16 freq;
		u8 chan;
	} pick[] = { { 5745, 149 }, { 5220, 44 } };

	for (unsigned int i = 0; i < ARRAY_SIZE(pick); i++) {
		struct ieee80211_channel *c =
			ieee80211_get_channel(wifi->wiphy, pick[i].freq);

		if (c && !(c->flags & (IEEE80211_CHAN_DISABLED |
				       IEEE80211_CHAN_NO_IR |
				       IEEE80211_CHAN_RADAR |
				       IEEE80211_CHAN_NO_80MHZ)))
			return pick[i].chan;
	}
	return 0;
}

static const char *awdl_seq_name(u8 mode)
{
	static const char *const names[] = { "6 only (firmware default)",
					     "6 + 5 GHz 80 MHz", "5 GHz 80 MHz wide",
					     "a peer's (AirPlay)" };

	return mode < ARRAY_SIZE(names) ? names[mode] : "?";
}

/*
 * AciSetInterfaceConfiguration with 0xff12 for @slots (AWDL_SEQ_SLOTS
 * channels) and the start's 0xff04 (@sync, updated) carrying the same
 * sequence (awdl_sync_sequence(): the firmware asserts when they differ),
 * as macOS's sendAWDLSynchronizationChannelSequence. Caller holds
 * wifi->lock.
 */
static int awdl_seq_send(struct centauri_t6050_wifi *wifi, const u8 *slots,
			 u8 *sync)
{
	u8 payload[4 + AWDL_SEQUENCE_SIZE + 4 + AWDL_SYNC_COPY];
	u8 seq[AWDL_SEQUENCE_SIZE];
	int ret;

	if (!awdl_sync_sequence(sync, slots))
		return -EOPNOTSUPP;
	awdl_sequence(seq, slots);
	awdl_put_tlv(awdl_put_tlv(payload, AWDL_TLV_SEQUENCE, seq,
				  AWDL_SEQUENCE_SIZE),
		     AWDL_TLV_SYNC, sync, AWDL_SYNC_COPY);
	wifi->command_ifidx = AWDL_HW_INDEX;
	ret = command(wifi, AWDL_CMD_SET_CONFIG, payload, sizeof(payload));
	wifi->command_ifidx = ACI_IF_STATION;
	return ret;
}

/*
 * Run AWDL_SEQ_* @mode, with @slots for AWDL_SEQ_FOLLOW. The firmware
 * takes 0xff04's sequence before it applies 0xff12's, and skips its check
 * when the second fails: a refused change can leave the two apart, which
 * the next interface configuration (awdl_sync_run()'s, within a second)
 * would find and assert on. So a refusal sends the running pair again at
 * once; when that fails too, sequences stop for this start (awdl_seq_ok).
 * Caller holds wifi->lock.
 */
static int awdl_seq_program(struct centauri_t6050_wifi *wifi, u8 mode,
			    const u8 *slots)
{
	u8 sync[AWDL_SYNC_COPY], want[AWDL_SEQ_SLOTS];
	int ret, back;

	lockdep_assert_held(&wifi->lock);
	if (!wifi->awdl_seq_ok || (mode != AWDL_SEQ_DEFAULT && !wifi->awdl_ch5) ||
	    (mode == AWDL_SEQ_FOLLOW && !slots))
		return -EOPNOTSUPP;
	if (mode == AWDL_SEQ_FOLLOW)
		memcpy(want, slots, AWDL_SEQ_SLOTS);
	else
		awdl_seq_slots(want, mode, wifi->awdl_ch5);
	memcpy(sync, wifi->awdl_sync_value, AWDL_SYNC_COPY);
	ret = awdl_seq_send(wifi, want, sync);
	if (!ret) {
		memcpy(wifi->awdl_sync_value, sync, AWDL_SYNC_COPY);
		memcpy(wifi->awdl_seq_cur, want, AWDL_SEQ_SLOTS);
		wifi->awdl_seq_mode = mode;
		wifi->awdl_seq_changes++;
		return 0;
	}
	if (ret != -EREMOTEIO || wifi->command_failed)
		return ret;
	memcpy(sync, wifi->awdl_sync_value, AWDL_SYNC_COPY);
	back = awdl_seq_send(wifi, wifi->awdl_seq_cur, sync);
	if (back) {
		wifi->awdl_seq_ok = false;
		dev_warn(&wifi->control->pdev->dev,
			 "AWDL: channel sequence %s refused, and %s again: %d (firmware status %u); sequences off until AWDL starts again\n",
			 awdl_seq_name(mode), awdl_seq_name(wifi->awdl_seq_mode),
			 back, back == -EREMOTEIO ? wifi->reply_status : 0);
	}
	return ret;
}

/* Whether we may transmit on 5 GHz channel @chan at 80 MHz */
static bool awdl_channel_ok(struct centauri_t6050_wifi *wifi, u8 chan)
{
	struct ieee80211_channel *c = ieee80211_get_channel(
		wifi->wiphy,
		ieee80211_channel_to_frequency(chan, NL80211_BAND_5GHZ));

	return c && !(c->flags & (IEEE80211_CHAN_DISABLED |
				  IEEE80211_CHAN_NO_IR | IEEE80211_CHAN_RADAR |
				  IEEE80211_CHAN_NO_80MHZ));
}

/*
 * awdl_follow: the peer whose channel sequence to run, its slots into
 * @slots (awdl_follow_slots()), or NULL. While AirPlay is on (or always,
 * awdl_follow=2), unless our data path state asks the source to follow us
 * (AWDL_DPS_FOLLOW_ME): among the peers heard in the last
 * AWDL_FOLLOW_HEARD with a sequence we can follow, the one whose unicast
 * came last, within AWDL_FOLLOW_RX: the source that streams to us (macOS
 * follows its AirPlay peer). Caller holds wifi->lock.
 */
static const struct awdl_peer *awdl_follow_peer(struct centauri_t6050_wifi *wifi,
						u8 *slots)
{
	const struct awdl_peer *best = NULL;
	int param = READ_ONCE(awdl_follow);
	unsigned long best_rx = 0, now = jiffies;
	u8 ok[2], tmp[AWDL_SEQ_SLOTS];

	lockdep_assert_held(&wifi->lock);
	if (param <= 0 || (param == 1 && !wifi->awdl_airplay) ||
	    (wifi->awdl_airplay && (wifi->awdl_dps & AWDL_DPS_FOLLOW_ME)))
		return NULL;
	ok[0] = awdl_channel_ok(wifi, 149) ? 149 : 0;
	ok[1] = awdl_channel_ok(wifi, 44) ? 44 : 0;
	for (unsigned int i = 0; i < AWDL_PEERS; i++) {
		const struct awdl_peer *p = &wifi->awdl_peers[i];
		unsigned long rx;

		if (!p->frames || !p->seq_len ||
		    time_after(now, p->seen + AWDL_FOLLOW_HEARD))
			continue;
		rx = awdl_rx_last(wifi, p->mac);
		if (!rx || time_after(now, rx + AWDL_FOLLOW_RX) ||
		    (best && !time_after(rx, best_rx)))
			continue;
		if (!awdl_follow_slots(tmp, p->seq, p->seq_len, ok,
				       ARRAY_SIZE(ok)))
			continue;
		best = p;
		best_rx = rx;
		memcpy(slots, tmp, AWDL_SEQ_SLOTS);
	}
	return best;
}

/*
 * awdl_follow: note that @peer's sequence runs now (or, NULL, that none
 * does), and with awdl_follow_relink give the firmware its new sequence on
 * its open link. Caller holds wifi->lock.
 */
static void awdl_follow_note(struct centauri_t6050_wifi *wifi,
			     const struct awdl_peer *peer, const u8 *slots)
{
	struct device *dev = &wifi->control->pdev->dev;
	u8 mac[ETH_ALEN], seq[AWDL_SEQUENCE_MAX], len;
	bool same_peer, ready = false;
	int i, ret;

	if (!peer) {
		if (!is_zero_ether_addr(wifi->awdl_follow_mac))
			dev_info(dev, "AWDL: no longer following %pM's channel sequence\n",
				 wifi->awdl_follow_mac);
		eth_zero_addr(wifi->awdl_follow_mac);
		wifi->awdl_follow_len = 0;
		return;
	}
	/* @peer's entry can change under command()'s event handling below */
	ether_addr_copy(mac, peer->mac);
	len = peer->seq_len;
	memcpy(seq, peer->seq, len);
	same_peer = ether_addr_equal(mac, wifi->awdl_follow_mac);
	if (same_peer && len == wifi->awdl_follow_len &&
	    !memcmp(seq, wifi->awdl_follow_seq, len))
		return;
	wifi->awdl_follow_changes++;
	if (wifi->awdl_follow_changes <= 32 || !(wifi->awdl_follow_changes % 64))
		dev_info(dev, "AWDL: following %pM (data path state %#06x): its sequence %*phN, ours %*phN (change %u)\n",
			 mac, peer->has_dps ? peer->dps_flags : 0, len, seq,
			 AWDL_SEQ_SLOTS, slots, wifi->awdl_follow_changes);
	ether_addr_copy(wifi->awdl_follow_mac, mac);
	wifi->awdl_follow_len = len;
	memcpy(wifi->awdl_follow_seq, seq, len);
	if (same_peer && READ_ONCE(awdl_follow_relink)) {
		spin_lock_bh(&wifi->data_tx_lock);
		i = awdl_link_find(wifi, mac);
		ready = i > 0 && wifi->awdl_link[i].state == AWDL_LINK_READY;
		spin_unlock_bh(&wifi->data_tx_lock);
		if (ready) {
			ret = awdl_link_command(wifi, mac, false);
			dev_info(dev, "AWDL: %pM's new sequence to its link: %d\n",
				 mac, ret);
		}
	}
}

/*
 * awdl_seq: the sequence awdl_seq asks for, AWDL_SEQ_BUSY while awdl0
 * moves AWDL_SEQ_BUSY_RATE or more (over at least AWDL_SEQ_PERIOD: the
 * worker also runs at once on link events) and for AWDL_SEQ_HOLD after.
 * A refused change is tried again after AWDL_SEQ_RETRY, AWDL_SEQ_TRIES
 * times in a row at most. Returns true while the busy sequence runs, so
 * that the worker comes back soon. Caller holds wifi->lock.
 */
static bool awdl_seq_run(struct centauri_t6050_wifi *wifi)
{
	struct net_device *adev = READ_ONCE(wifi->awdl_dev);
	const struct awdl_peer *peer = NULL;
	unsigned long now = jiffies;
	int param = READ_ONCE(awdl_seq), ret;
	u8 want, slots[AWDL_SEQ_SLOTS] = {};
	u64 bytes, rate = 0;

	lockdep_assert_held(&wifi->lock);
	/* awdl_destroy() frees awdl0 only after it took wifi->lock */
	if (!wifi->awdl_started || !adev || !wifi->awdl_seq_ok ||
	    !wifi->awdl_ch5 || READ_ONCE(wifi->stopping) ||
	    wifi->command_failed || !wifi->configured)
		return false;
	bytes = (u64)READ_ONCE(adev->stats.rx_bytes) +
		READ_ONCE(adev->stats.tx_bytes);
	if (!wifi->awdl_seq_at || bytes < wifi->awdl_seq_bytes) {
		/* the first sample, or another awdl0: a new baseline */
		wifi->awdl_seq_bytes = bytes;
		wifi->awdl_seq_at = now ?: 1;
	} else if (time_after_eq(now, wifi->awdl_seq_at + AWDL_SEQ_PERIOD)) {
		rate = div64_u64((bytes - wifi->awdl_seq_bytes) * HZ,
				 now - wifi->awdl_seq_at);
		if (rate >= AWDL_SEQ_BUSY_RATE)
			wifi->awdl_busy_until = now + AWDL_SEQ_HOLD;
		wifi->awdl_seq_bytes = bytes;
		wifi->awdl_seq_at = now ?: 1;
	}
	/* awdl_follow: a source's sequence first (not with the old channel 6 only) */
	if (param)
		peer = awdl_follow_peer(wifi, slots);
	awdl_follow_note(wifi, peer, slots);
	if (peer) {
		want = AWDL_SEQ_FOLLOW;
	} else {
		switch (param) {
		case 0:
			want = AWDL_SEQ_DEFAULT;
			break;
		case 1:
			want = AWDL_SEQ_IDLE;
			break;
		case 3:
			want = AWDL_SEQ_BUSY;
			break;
		default:
			want = time_before(now, wifi->awdl_busy_until) ?
				       AWDL_SEQ_BUSY : AWDL_SEQ_IDLE;
		}
	}
	if ((want == wifi->awdl_seq_mode &&
	     (want != AWDL_SEQ_FOLLOW ||
	      !memcmp(slots, wifi->awdl_seq_cur, AWDL_SEQ_SLOTS))) ||
	    wifi->awdl_seq_fails >= AWDL_SEQ_TRIES ||
	    (wifi->awdl_seq_fails &&
	     time_before(now, wifi->awdl_seq_failed_at + AWDL_SEQ_RETRY)))
		return wifi->awdl_seq_mode == AWDL_SEQ_BUSY ||
		       wifi->awdl_seq_mode == AWDL_SEQ_FOLLOW || peer;
	ret = awdl_seq_program(wifi, want, want == AWDL_SEQ_FOLLOW ? slots : NULL);
	wifi->awdl_seq_ret = ret;
	wifi->awdl_seq_fails = ret ? wifi->awdl_seq_fails + 1 : 0;
	wifi->awdl_seq_failed_at = now;
	if (ret || wifi->awdl_seq_changes <= 16 ||
	    !(wifi->awdl_seq_changes % 64))
		dev_info(&wifi->control->pdev->dev,
			 "AWDL: channel sequence %s %*phN (awdl0 %llu bytes/s, change %u): %d (firmware status %u)\n",
			 awdl_seq_name(want), AWDL_SEQ_SLOTS,
			 wifi->awdl_seq_cur, rate,
			 wifi->awdl_seq_changes, ret,
			 ret == -EREMOTEIO ? wifi->reply_status : 0);
	return wifi->awdl_seq_mode == AWDL_SEQ_BUSY ||
	       wifi->awdl_seq_mode == AWDL_SEQ_FOLLOW || peer;
}

/*
 * awdl_neigh: make or remove the permanent neighbour for peer @mac at
 * fe80::<EUI-64 of @mac> on @dev. Returns 0 or -errno.
 */
static int awdl_neigh_set(struct net_device *dev, const u8 *mac, bool add)
{
#if IS_ENABLED(CONFIG_IPV6)
	struct in6_addr addr = { .s6_addr = { 0xfe, 0x80 } };
	struct neighbour *n;
	int ret = 0;

	if (!ipv6_mod_enabled())
		return -EOPNOTSUPP;
	addr.s6_addr[8] = mac[0] ^ 0x02;
	addr.s6_addr[9] = mac[1];
	addr.s6_addr[10] = mac[2];
	addr.s6_addr[11] = 0xff;
	addr.s6_addr[12] = 0xfe;
	addr.s6_addr[13] = mac[3];
	addr.s6_addr[14] = mac[4];
	addr.s6_addr[15] = mac[5];
	n = __neigh_lookup(&nd_tbl, &addr, dev, add);
	if (!n)
		return add ? -ENOMEM : 0;
	if (!add)
		ret = neigh_update(n, NULL, NUD_FAILED,
				   NEIGH_UPDATE_F_OVERRIDE | NEIGH_UPDATE_F_ADMIN,
				   0);
	else if (!(READ_ONCE(n->nud_state) & NUD_PERMANENT) ||
		 !ether_addr_equal(n->ha, mac))
		ret = neigh_update(n, mac, NUD_PERMANENT,
				   NEIGH_UPDATE_F_OVERRIDE | NEIGH_UPDATE_F_ADMIN,
				   0);
	neigh_release(n);
	return ret;
#else
	return -EOPNOTSUPP;
#endif
}

/*
 * awdl_neigh: the peers heard in the last AWDL_NEIGH_AGE each have their
 * neighbour on awdl0 while it is up (a down flushes them: they come back
 * at the next run); a peer silent that long loses it. The peer table holds
 * 8, this one AWDL_NEIGHS: a peer pushed out of the first keeps its entry
 * until it ages out here.
 */
static void awdl_neigh_run(struct centauri_t6050_wifi *wifi)
{
	u8 macs[AWDL_PEERS][ETH_ALEN];
	unsigned long seen[AWDL_PEERS];
	struct net_device *dev;
	unsigned int n = 0, i, j;

	mutex_lock(&wifi->awdl_mutex);
	dev = wifi->awdl_dev;
	if (!dev || !READ_ONCE(awdl_neigh) || !netif_running(dev))
		goto out;
	mutex_lock(&wifi->lock);
	for (i = 0; i < AWDL_PEERS; i++) {
		if (!wifi->awdl_peers[i].frames ||
		    !is_valid_ether_addr(wifi->awdl_peers[i].mac))
			continue;
		ether_addr_copy(macs[n], wifi->awdl_peers[i].mac);
		seen[n++] = wifi->awdl_peers[i].seen;
	}
	mutex_unlock(&wifi->lock);
	for (i = 0; i < n; i++) {
		int slot = -1;

		for (j = 0; j < AWDL_NEIGHS; j++) {
			if (ether_addr_equal(wifi->awdl_neigh[j].mac, macs[i])) {
				slot = j;
				break;
			}
			if (slot < 0 || (!is_zero_ether_addr(wifi->awdl_neigh[slot].mac) &&
					 (is_zero_ether_addr(wifi->awdl_neigh[j].mac) ||
					  time_before(wifi->awdl_neigh[j].seen,
						      wifi->awdl_neigh[slot].seen))))
				slot = j;
		}
		if (!ether_addr_equal(wifi->awdl_neigh[slot].mac, macs[i])) {
			/* The table is full: the peer heard longest ago goes */
			if (!is_zero_ether_addr(wifi->awdl_neigh[slot].mac))
				awdl_neigh_set(dev, wifi->awdl_neigh[slot].mac,
					       false);
			ether_addr_copy(wifi->awdl_neigh[slot].mac, macs[i]);
		}
		wifi->awdl_neigh[slot].seen = seen[i];
	}
	for (j = 0; j < AWDL_NEIGHS; j++) {
		u8 *mac = wifi->awdl_neigh[j].mac;
		int ret;

		if (is_zero_ether_addr(mac))
			continue;
		if (time_after(jiffies, wifi->awdl_neigh[j].seen + AWDL_NEIGH_AGE)) {
			awdl_neigh_set(dev, mac, false);
			eth_zero_addr(mac);
			continue;
		}
		ret = awdl_neigh_set(dev, mac, true);
		if (ret && !wifi->awdl_neigh_failed) {
			wifi->awdl_neigh_failed = true;
			dev_warn(&wifi->control->pdev->dev,
				 "AWDL: neighbour for %pM: %d\n", mac, ret);
		}
	}
out:
	mutex_unlock(&wifi->awdl_mutex);
}

static void awdl_worker(struct work_struct *work)
{
	struct centauri_t6050_wifi *wifi =
		container_of(to_delayed_work(work), struct centauri_t6050_wifi,
			     awdl_work);
	bool waiting, syncing;

	if (test_and_clear_bit(AWDL_F_DESTROY, &wifi->awdl_flags)) {
		awdl_destroy(wifi, true, AWDL_REASON_WLAN_DOWN);
		return;
	}
	waiting = awdl_links_run(wifi);
	syncing = false;
	mutex_lock(&wifi->lock);
	if (READ_ONCE(awdl_sync))
		syncing = awdl_sync_run(wifi);
	/* awdl_seq: a busy sequence is watched as often as the sync */
	syncing |= awdl_seq_run(wifi);
	mutex_unlock(&wifi->lock);
	awdl_neigh_run(wifi);
	/*
	 * A queue stopped on a full ring whose completions never came (or
	 * whose ring closed): awdl_xmit() stops it again if still full.
	 */
	mutex_lock(&wifi->awdl_mutex);	/* awdl0 stays */
	spin_lock_bh(&wifi->data_tx_lock);
	if (wifi->awdl_tx_stopped && wifi->awdl_dev) {
		wifi->awdl_tx_stopped = false;
		netif_wake_queue(wifi->awdl_dev);
	}
	spin_unlock_bh(&wifi->data_tx_lock);
	mutex_unlock(&wifi->awdl_mutex);
	/* queue_: a kick that came meanwhile (delay 0) stays as it is */
	if (waiting)
		queue_delayed_work(system_percpu_wq, &wifi->awdl_work, HZ / 4);
	else if (syncing)
		queue_delayed_work(system_percpu_wq, &wifi->awdl_work,
				   AWDL_SYNC_PERIOD);
	else if (READ_ONCE(wifi->awdl_dev) && READ_ONCE(wifi->awdl_started))
		/* awdl_neigh: peers come and go */
		queue_delayed_work(system_percpu_wq, &wifi->awdl_work, HZ);
}

/* debugfs awdl: the state of awdl0, its rings and the AW events. */
static int awdl_show(struct seq_file *s, void *unused)
{
	struct centauri_t6050_wifi *wifi = s->private;
	struct net_device *dev;
	u32 open;

	mutex_lock(&wifi->awdl_mutex);
	mutex_lock(&wifi->lock);
	dev = wifi->awdl_dev;
	open = wifi->data_rings_open;
	seq_printf(s, "awdl=%d aci_debug=%d started=%d dev=%s addr=%pM carrier=%d up=%d\n",
		   READ_ONCE(awdl), READ_ONCE(aci_debug), wifi->awdl_started,
		   dev ? dev->name : "none", dev ? dev->dev_addr : NULL,
		   dev ? netif_carrier_ok(dev) : 0, dev ? netif_running(dev) : 0);
	seq_printf(s, "rings: RX CR %u %s, TX CR %u %s\n", AWDL_RX_CR,
		   open & BIT(AWDL_RX_BIT) ? "open" : "closed", AWDL_TX_CR,
		   open & BIT(AWDL_TX_CR_BIT) ? "open" : "closed");
	seq_printf(s, "rx: ring %u frames %u bad %u; on the station's ring %u; not AWDL-framed %u\n",
		   AWDL_RX_CR, wifi->awdl_rx_received, wifi->awdl_rx_bad,
		   wifi->awdl_rx_station_ring, wifi->awdl_rx_unframed);
	if (dev)
		seq_printf(s, "%s: rx %lu packets %lu bytes %lu dropped %lu errors; tx %lu packets %lu bytes %lu dropped\n",
			   dev->name, dev->stats.rx_packets, dev->stats.rx_bytes,
			   dev->stats.rx_dropped, dev->stats.rx_errors,
			   dev->stats.tx_packets, dev->stats.tx_bytes,
			   dev->stats.tx_dropped);
	for (unsigned int i = 0; i < AWDL_TR_COUNT; i++) {
		u32 submitted, completed, failed, dropped;
		u8 mac[ETH_ALEN];

		if (!(open & BIT(AWDL_TR_BIT(i))))
			continue;
		spin_lock_bh(&wifi->data_tx_lock);
		memcpy(mac, wifi->awdl_tr[i].mac, ETH_ALEN);
		submitted = wifi->awdl_tr[i].submitted;
		completed = wifi->awdl_tr[i].completed;
		failed = wifi->awdl_tr[i].failed;
		dropped = wifi->awdl_tr[i].dropped;
		spin_unlock_bh(&wifi->data_tx_lock);
		seq_printf(s, "tx ring %u %pM: submitted %u completed %u failed %u dropped %u\n",
			   AWDL_TR_FIRST + i, mac, submitted, completed, failed,
			   dropped);
	}
	seq_printf(s, "tx completions refused %u\n", wifi->awdl_tx_bad);
	for (unsigned int i = 0; i < ARRAY_SIZE(wifi->awdl_tx_status); i++) {
		u32 frames;

		spin_lock_bh(&wifi->data_tx_lock);
		frames = wifi->awdl_tx_status[i];
		spin_unlock_bh(&wifi->data_tx_lock);
		if (frames)
			seq_printf(s, "tx status %#04x (%s): %u frames\n", i,
				   fw_tx_status_name(i), frames);
	}
	for (unsigned int i = 1; i < AWDL_TR_COUNT; i++) {
		static const char *const names[] = { "none", "need", "opening",
						     "up", "ready", "failed",
						     "close", "recycle" };
		u8 state, mac[ETH_ALEN];
		unsigned int pending;

		spin_lock_bh(&wifi->data_tx_lock);
		state = wifi->awdl_link[i].state;
		ether_addr_copy(mac, wifi->awdl_link[i].mac);
		pending = skb_queue_len(&wifi->awdl_link[i].pending);
		spin_unlock_bh(&wifi->data_tx_lock);
		if (state != AWDL_LINK_NONE)
			seq_printf(s, "link %u (ring %u) %pM: %s, %u frames waiting\n",
				   i, AWDL_TR_FIRST + i, mac,
				   state < ARRAY_SIZE(names) ? names[state] : "?",
				   pending);
	}
	seq_printf(s, "link events %u\n", wifi->awdl_link_events);
	for (unsigned int i = 0; i < AWDL_PEERS; i++) {
		const struct awdl_peer *peer = &wifi->awdl_peers[i];

		if (!peer->frames)
			continue;
		seq_printf(s, "peer %pM: %u frames, last %u ms ago, rssi %d, sequence %*phN, EDR %d, VHT %d, data path state %#06x\n",
			   peer->mac, peer->frames,
			   jiffies_to_msecs(jiffies - peer->seen), peer->rssi,
			   peer->seq_len, peer->seq, peer->has_edr,
			   peer->has_vht, peer->has_dps ? peer->dps_flags : 0);
		if (peer->sync_seen)
			seq_printf(s, "  sync %u ms ago: master %pM distance %u metric %u (election v%u), aw %u period %u length %u, tx counter %u delay %u, presence %u, tsf %#010x; TLVs %#010x\n",
				   jiffies_to_msecs(jiffies - peer->sync_seen),
				   peer->sync.master, peer->sync.distance,
				   peer->sync.master_metric,
				   peer->sync.election,
				   peer->sync.aw_sequence,
				   peer->sync.aw_period, peer->sync.aw_length,
				   peer->sync.tx_counter, peer->sync.tx_delay,
				   peer->sync.presence, peer->sync.tsf,
				   peer->tlv_types);
	}
	seq_printf(s, "sync: awdl_sync=%d self metric %u, programmed %u times (last %d, %u ms ago), parent %pM master %pM\n",
		   READ_ONCE(awdl_sync), READ_ONCE(awdl_self_metric),
		   wifi->awdl_sync_count, wifi->awdl_sync_ret,
		   wifi->awdl_sync_count ?
			   jiffies_to_msecs(jiffies - wifi->awdl_synced_at) : 0,
		   wifi->awdl_parent, wifi->awdl_root);
	if (!is_zero_ether_addr(wifi->awdl_forced))
		seq_printf(s, "sync: parent forced to %pM\n", wifi->awdl_forced);
	seq_printf(s, "sequence: awdl_seq=%d, 5 GHz channel %u, running %s, %u changes (last %d), %llu bytes at %u ms ago, busy for %d ms more\n",
		   READ_ONCE(awdl_seq), wifi->awdl_ch5,
		   awdl_seq_name(wifi->awdl_seq_mode),
		   wifi->awdl_seq_changes, wifi->awdl_seq_ret,
		   wifi->awdl_seq_bytes,
		   wifi->awdl_seq_at ? jiffies_to_msecs(jiffies - wifi->awdl_seq_at) : 0,
		   time_before(jiffies, wifi->awdl_busy_until) ?
			   jiffies_to_msecs(wifi->awdl_busy_until - jiffies) : 0);
	seq_printf(s, "slots: %*phN\n", AWDL_SEQ_SLOTS, wifi->awdl_seq_cur);
	seq_printf(s, "airplay: sink %d, data path state %#06x (awdl_airplay_dps %#x), awdl_follow=%d relink %d, following %pM (%u changes)\n",
		   wifi->awdl_airplay, wifi->awdl_dps,
		   READ_ONCE(awdl_airplay_dps), READ_ONCE(awdl_follow),
		   READ_ONCE(awdl_follow_relink), wifi->awdl_follow_mac,
		   wifi->awdl_follow_changes);
	if (wifi->awdl_aw_count)
		seq_printf(s, "aw: %u events; last: kind %u sequence %u channel %u master %pM sync %pM\n",
			   wifi->awdl_aw_count, wifi->awdl_aw[AWDL_AW_KIND],
			   get_unaligned_le16(wifi->awdl_aw + AWDL_AW_SEQUENCE),
			   wifi->awdl_aw[AWDL_AW_CHANNEL],
			   wifi->awdl_aw + AWDL_AW_MASTER,
			   wifi->awdl_aw + AWDL_AW_SYNC);
	mutex_unlock(&wifi->lock);
	mutex_unlock(&wifi->awdl_mutex);
	return 0;
}

static int awdl_open_file(struct inode *inode, struct file *file)
{
	return single_open(file, awdl_show, inode->i_private);
}

/*
 * debugfs awdl, write: "destroy" stops AWDL and removes awdl0; "link MAC"
 * opens a firmware link (and then a TX ring) to a peer before any frame
 * asks for it; "unlink MAC" closes one (its ring stays bound to the peer);
 * "free MAC" closes the link and the ring bound to MAC (airdrop-13);
 * "sync MAC" makes awdl_sync follow that peer while it is heard, "sync
 * auto" goes back to the election.
 */
static ssize_t awdl_write(struct file *file, const char __user *ubuf,
			  size_t count, loff_t *ppos)
{
	struct centauri_t6050_wifi *wifi =
		((struct seq_file *)file->private_data)->private;
	char line[64];

	if (count >= sizeof(line))
		return -EINVAL;
	if (copy_from_user(line, ubuf, count))
		return -EFAULT;
	line[count] = 0;
	if (!strcmp(strim(line), "destroy")) {
		awdl_destroy(wifi, true, AWDL_REASON_REQUEST);
	} else if (str_has_prefix(line, "sync ")) {
		u8 mac[ETH_ALEN] = {};
		const char *arg = strim(line + 5);

		if (strcmp(arg, "auto") &&
		    (!mac_pton(arg, mac) || !is_valid_ether_addr(mac)))
			return -EINVAL;
		mutex_lock(&wifi->lock);
		ether_addr_copy(wifi->awdl_forced, mac);
		/* Program the new choice at the next run */
		wifi->awdl_sync_count = 0;
		mutex_unlock(&wifi->lock);
		mod_delayed_work(system_percpu_wq, &wifi->awdl_work, 0);
	} else if (str_has_prefix(line, "free ")) {
		/* airdrop-13: close the link and the ring bound to MAC, so the ring is free again */
		u8 mac[ETH_ALEN];
		int i, found = -1;

		if (!mac_pton(strim(line + 5), mac) || !is_valid_ether_addr(mac) ||
		    READ_ONCE(awdl) < AWDL_TX_UC)
			return -EINVAL;
		spin_lock_bh(&wifi->data_tx_lock);
		for (i = 1; i < AWDL_TR_COUNT; i++)
			if ((READ_ONCE(wifi->data_rings_open) & BIT(AWDL_TR_BIT(i))) &&
			    ether_addr_equal(wifi->awdl_tr[i].mac, mac) &&
			    awdl_ring_idle(wifi, i, true))
				found = i;
		if (found > 0) {
			ether_addr_copy(wifi->awdl_link[found].old, mac);
			awdl_link_set(wifi, found, AWDL_LINK_RECYCLE,
				      (const u8[ETH_ALEN]){});
		}
		spin_unlock_bh(&wifi->data_tx_lock);
		if (found < 0)
			return -ENOENT;
		mod_delayed_work(system_percpu_wq, &wifi->awdl_work, 0);
	} else if (str_has_prefix(line, "link ") ||
		   str_has_prefix(line, "unlink ")) {
		bool close = line[0] == 'u';
		u8 mac[ETH_ALEN];
		int i;

		if (!mac_pton(strim(line + (close ? 7 : 5)), mac) ||
		    !is_valid_ether_addr(mac) || READ_ONCE(awdl) < AWDL_TX_UC)
			return -EINVAL;
		spin_lock_bh(&wifi->data_tx_lock);
		i = close ? awdl_link_find(wifi, mac) :
			    awdl_link_slot(wifi, mac, true);
		if (i > 0 && !close && (wifi->awdl_link[i].state == AWDL_LINK_NONE ||
					wifi->awdl_link[i].state == AWDL_LINK_FAILED))
			awdl_link_set(wifi, i, AWDL_LINK_NEED, mac);
		else if (i > 0 && close)
			awdl_link_set(wifi, i, AWDL_LINK_CLOSE, NULL);
		spin_unlock_bh(&wifi->data_tx_lock);
		if (i < 0)
			return -ENOSPC;
		mod_delayed_work(system_percpu_wq, &wifi->awdl_work, 0);
	} else {
		return -EINVAL;
	}
	return count;
}

static const struct file_operations awdl_fops = {
	.owner = THIS_MODULE,
	.open = awdl_open_file,
	.read = seq_read,
	.write = awdl_write,
	.llseek = seq_lseek,
	.release = single_release,
};

/*
 * The AWDL control API: generic netlink family "centauri_awdl" (constants
 * in centauri_awdl.h; the contract is bench/airdrop/integration/
 * KERNEL-API.md). Not nl80211 vendor commands: the wiphy is torn down and
 * renumbered at every N1 firmware restart, and nl80211 has no AWDL
 * interface type; a named family outlives restarts. awdl_ctl_lock
 * serializes the commands and guards awdl_ctl_wifi, which Wi-Fi's
 * registration sets and its removal clears first, so a command never sees
 * a Wi-Fi being torn down.
 */
static DEFINE_MUTEX(awdl_ctl_lock);
static struct centauri_t6050_wifi *awdl_ctl_wifi;
static struct genl_family awdl_genl_family;
static bool awdl_genl_registered;

/* The station's BSSID and channel for the data path state (0 on 6 GHz) */
static void awdl_infra(struct centauri_t6050_wifi *wifi, u8 *bssid,
		       u16 *channel)
{
	const struct ieee80211_channel *chan = wifi->connect_channel;

	eth_zero_addr(bssid);
	*channel = 0;
	if (!wifi->connected)
		return;
	ether_addr_copy(bssid, wifi->bssid);
	if (chan && chan->band != NL80211_BAND_6GHZ)
		*channel = ieee80211_frequency_to_channel(chan->center_freq);
}

/*
 * Start the firmware's AWDL interface as @mac with the set that worked with
 * Apple peers (centauri_awdl.h, awdl_start_payload()). Caller holds
 * wifi->lock.
 */
static int awdl_fw_start(struct centauri_t6050_wifi *wifi, const u8 *mac,
			 bool airplay)
{
	struct device *dev = &wifi->control->pdev->dev;
	size_t caps_size = REPLY_SIZE, size = 0, tpl_len;
	u8 tpl[4 + AWDL_TEMPLATE_SIZE], vht[AWDL_VHT_IE_SIZE];
	u8 bssid[ETH_ALEN] = {}, country[2] = { 'U', 'S' };
	u8 seq[AWDL_SEQUENCE_SIZE], slots[AWDL_SEQ_SLOTS];
	u16 dps = AWDL_DPS_FLAGS;
	u8 *caps, *payload;
	const char *step;
	u16 channel = 0, length;
	u8 mode = READ_ONCE(awdl_seq) ? AWDL_SEQ_IDLE : AWDL_SEQ_DEFAULT;
	bool configured = false;
	int at, ret;

	lockdep_assert_held(&wifi->lock);
	if (READ_ONCE(wifi->stopping) || wifi->command_failed ||
	    !wifi->configured)
		return -ENETDOWN;
	caps = kmalloc(REPLY_SIZE, GFP_KERNEL);
	payload = kmalloc(AWDL_START_MAX, GFP_KERNEL);
	ret = -ENOMEM;
	step = "memory";
	if (!caps || !payload)
		goto out;
	/* The shared data rings (as wlan0's open), then AWDL's, as macOS */
	step = "data rings";
	ret = data_start(wifi);
	if (!ret)
		ret = data_ring_open(wifi, AWDL_RX_CR);
	if (!ret)
		ret = awdl_tr_open(wifi, AWDL_TR_MC, NULL);
	if (ret)
		goto out;
	/* Events and frames on interface 1 are not the station's from now on */
	wifi->aci_other_if = true;
	wifi->command_ifidx = AWDL_HW_INDEX;
	step = "configure";
	ret = command(wifi, 1, mac, ETH_ALEN);
	if (ret)
		goto out_if;
	configured = true;
	step = "defaults";
	ret = command_reply(wifi, 8, NULL, 0, caps, &caps_size, NULL);
	if (ret)
		goto out_if;
	at = awdl_caps_find(wifi->system_caps, wifi->system_caps_blob.size,
			    WLAN_EID_VHT_CAPABILITY, &length);
	if (at >= 0 && length == AWDL_VHT_IE_SIZE)
		memcpy(vht, wifi->system_caps + at, AWDL_VHT_IE_SIZE);
	else
		memcpy(vht, awdl_own_vht, AWDL_VHT_IE_SIZE);
	if (wifi->awdl_country[0])
		memcpy(country, wifi->awdl_country, 2);
	/*
	 * ff04 (71 bytes from the default, whatever follows it in the reply
	 * included) and ff12: the firmware's own, or our sequence in both
	 * (awdl_sync_sequence()). A default ff04 not in the form the
	 * firmware takes a sequence in keeps the firmware's own sequence.
	 */
	step = "start payload";
	ret = -EIO;
	at = awdl_caps_find(caps, caps_size, AWDL_TLV_SYNC, &length);
	if (at < 0)
		goto out_if;
	memset(wifi->awdl_sync_value, 0, AWDL_SYNC_COPY);
	memcpy(wifi->awdl_sync_value, caps + at,
	       min_t(size_t, AWDL_SYNC_COPY, caps_size - at));
	at = awdl_caps_find(caps, caps_size, AWDL_TLV_SEQUENCE, &length);
	if (at < 0 || length < AWDL_SEQUENCE_SIZE)
		goto out_if;
	memcpy(seq, caps + at, AWDL_SEQUENCE_SIZE);
	wifi->awdl_seq_ok = wifi->awdl_sync_value[33] == AWDL_SEQ_SLOTS - 1 &&
			    wifi->awdl_sync_value[34] <= 1;
	wifi->awdl_ch5 = awdl_channel_5g(wifi);
	if (!wifi->awdl_seq_ok || !wifi->awdl_ch5)
		mode = AWDL_SEQ_DEFAULT;
	awdl_seq_slots(slots, mode, wifi->awdl_ch5);
	if (mode != AWDL_SEQ_DEFAULT) {
		awdl_sync_sequence(wifi->awdl_sync_value, slots);
		awdl_sequence(seq, slots);
	}
	awdl_infra(wifi, bssid, &channel);
	if (airplay)
		dps |= READ_ONCE(awdl_airplay_dps) & 0xffff;
	/* The social channel map: 1 channel 6, 2 channel 44, 4 channel 149 */
	tpl_len = awdl_template(tpl + 4, mac, bssid, channel, country, vht,
				mode == AWDL_SEQ_DEFAULT ? 1 :
				wifi->awdl_ch5 == 149 ? 1 | 4 : 1 | 2, dps);
	size = awdl_start_payload(payload, caps, caps_size,
				  READ_ONCE(awdl_self_metric), tpl + 4, tpl_len,
				  wifi->awdl_sync_value, seq);
	if (!size)
		goto out_if;
	step = "start";
	ret = command(wifi, 2, payload, size);
	if (ret)
		goto out_if;
	/*
	 * The templates once more at run time, one per command, as the
	 * probe's "template" step (ACIAwdlAdapter::setAWDL_SYNC_FRAME_TEMPLATE
	 * and setAWDL_OOB_REQUEST). A refusal is logged; AWDL runs anyway.
	 */
	for (u16 tag = AWDL_TLV_PSF_EXTRA; tag <= AWDL_TLV_MIF_EXTRA; tag++) {
		int r;

		put_unaligned_le16(tag, tpl);
		put_unaligned_le16(tpl_len, tpl + 2);
		r = command(wifi, AWDL_CMD_SET_CONFIG, tpl, 4 + tpl_len);
		if (r)
			dev_warn(dev, "AWDL: template %#x: %d (firmware status %u)\n",
				 tag, r, wifi->reply_status);
	}
	WRITE_ONCE(wifi->awdl_started, true);
	wifi->aci_awdl_started = jiffies ?: 1;
	/* awdl_seq: this sequence, no traffic counted yet */
	wifi->awdl_seq_mode = mode;
	memcpy(wifi->awdl_seq_cur, slots, AWDL_SEQ_SLOTS);
	/* AirPlay sink: as asked; the template for SET_ROLE */
	wifi->awdl_airplay = airplay;
	wifi->awdl_dps = dps;
	memcpy(wifi->awdl_tpl, tpl + 4, tpl_len);
	wifi->awdl_tpl_len = tpl_len;
	eth_zero_addr(wifi->awdl_follow_mac);
	wifi->awdl_follow_len = 0;
	wifi->awdl_follow_changes = 0;
	wifi->awdl_seq_changes = 0;
	wifi->awdl_seq_fails = 0;
	wifi->awdl_seq_ret = 0;
	wifi->awdl_seq_failed_at = 0;
	wifi->awdl_seq_at = 0;
	wifi->awdl_busy_until = jiffies;
	/* awdl_sync: a fresh start follows no one yet */
	wifi->awdl_sync_count = 0;
	wifi->awdl_aw_count = 0;
	eth_zero_addr(wifi->awdl_parent);
	eth_zero_addr(wifi->awdl_root);
	eth_zero_addr(wifi->awdl_forced);
out_if:
	if (ret && configured && !wifi->command_failed) {
		/* Leave interface 1 as it was: a later START configures it again */
		const u8 stop[5] = {};

		command(wifi, 3, stop, sizeof(stop));
	}
	wifi->command_ifidx = ACI_IF_STATION;
out:
	dev_info(dev, "AWDL: start as %pM (%zu bytes, self metric %u, infra %pM channel %u, sequence %s, 5 GHz channel %u, data path state %#06x): %s %d (firmware status %u)\n",
		 mac, size, READ_ONCE(awdl_self_metric), bssid, channel,
		 awdl_seq_name(mode), wifi->awdl_ch5, dps, ret ? step : "ok", ret,
		 ret == -EREMOTEIO ? wifi->reply_status : 0);
	kfree(payload);
	kfree(caps);
	return ret;
}

/*
 * The control API's SET_ROLE: the AirPlay sink on (@on) or off on a running
 * AWDL. Our PSF and MIF carry the template AWDL started with, its data path
 * state flags AWDL_DPS_FLAGS, plus awdl_airplay_dps while on, sent again
 * (one SetInterfaceConfiguration each for 0xfe02 and 0xfe03, as at start
 * and as macOS's setAWDL_SYNC_FRAME_TEMPLATE); awdl_follow then follows
 * the source. Off: the flags of an AirDrop-only AWDL, our own sequence
 * again at the worker's next run. Caller holds awdl_ctl_lock.
 */
static int awdl_set_airplay(struct centauri_t6050_wifi *wifi, bool on)
{
	u8 tpl[4 + AWDL_TEMPLATE_SIZE];
	u16 dps = AWDL_DPS_FLAGS;
	int ret = 0;

	if (on)
		dps |= READ_ONCE(awdl_airplay_dps) & 0xffff;
	mutex_lock(&wifi->awdl_mutex);
	mutex_lock(&wifi->lock);
	if (!wifi->awdl_dev || !wifi->awdl_started) {
		ret = -ENETDOWN;
		goto out;
	}
	if (!wifi->awdl_tpl_len) {
		/* the probe's start: its own templates, never a sink here */
		ret = on ? -EOPNOTSUPP : 0;
		goto out;
	}
	if (on == wifi->awdl_airplay && dps == wifi->awdl_dps)
		goto out;
	if (READ_ONCE(wifi->stopping) || wifi->command_failed ||
	    !wifi->configured) {
		ret = -ENETDOWN;
		goto out;
	}
	put_unaligned_le16(dps, wifi->awdl_tpl + AWDL_TEMPLATE_DPS_FLAGS);
	memcpy(tpl + 4, wifi->awdl_tpl, wifi->awdl_tpl_len);
	wifi->command_ifidx = AWDL_HW_INDEX;
	for (u16 tag = AWDL_TLV_PSF_EXTRA; tag <= AWDL_TLV_MIF_EXTRA && !ret;
	     tag++) {
		put_unaligned_le16(tag, tpl);
		put_unaligned_le16(wifi->awdl_tpl_len, tpl + 2);
		ret = command(wifi, AWDL_CMD_SET_CONFIG, tpl,
			      4 + wifi->awdl_tpl_len);
	}
	wifi->command_ifidx = ACI_IF_STATION;
	dev_info(&wifi->control->pdev->dev,
		 "AWDL: AirPlay sink %s (data path state %#06x): %d (firmware status %u)\n",
		 on ? "on" : "off", dps, ret,
		 ret == -EREMOTEIO ? wifi->reply_status : 0);
	if (ret) {
		/*
		 * The old flags again, in both templates (one may have taken
		 * the new ones), at best effort: the state says the old role.
		 */
		put_unaligned_le16(wifi->awdl_dps,
				   wifi->awdl_tpl + AWDL_TEMPLATE_DPS_FLAGS);
		memcpy(tpl + 4, wifi->awdl_tpl, wifi->awdl_tpl_len);
		if (!wifi->command_failed && !READ_ONCE(wifi->stopping)) {
			wifi->command_ifidx = AWDL_HW_INDEX;
			for (u16 tag = AWDL_TLV_PSF_EXTRA;
			     tag <= AWDL_TLV_MIF_EXTRA; tag++) {
				put_unaligned_le16(tag, tpl);
				put_unaligned_le16(wifi->awdl_tpl_len, tpl + 2);
				command(wifi, AWDL_CMD_SET_CONFIG, tpl,
					4 + wifi->awdl_tpl_len);
			}
			wifi->command_ifidx = ACI_IF_STATION;
		}
		goto out;
	}
	wifi->awdl_airplay = on;
	wifi->awdl_dps = dps;
out:
	mutex_unlock(&wifi->lock);
	mutex_unlock(&wifi->awdl_mutex);
	if (!ret)
		mod_delayed_work(system_percpu_wq, &wifi->awdl_work, 0);
	return ret;
}

/*
 * The control API's START: AWDL runs as @mac (NULL: a random locally
 * administered address, as macOS takes for each start) and awdl0 exists.
 * Running already as @mac (or with @mac NULL) is fine; another @mac starts
 * it again. @airplay: the AirPlay sink on (1), off (0), or (-1) off for a
 * fresh start and as it is for a running one. Caller holds awdl_ctl_lock.
 */
static int awdl_start(struct centauri_t6050_wifi *wifi, const u8 *mac,
		      int airplay)
{
	u8 addr[ETH_ALEN];
	bool running, same;
	int ret;

	mutex_lock(&wifi->awdl_mutex);
	running = wifi->awdl_dev && READ_ONCE(wifi->awdl_started);
	same = running && (!mac || ether_addr_equal(wifi->awdl_dev->dev_addr,
						    mac));
	mutex_unlock(&wifi->awdl_mutex);
	if (same)
		return airplay < 0 ? 0 : awdl_set_airplay(wifi, airplay);
	/* AWDL shares wlan0's rings and goes down with it */
	if (!netif_running(wifi->netdev))
		return -ENETDOWN;
	if (running || READ_ONCE(wifi->awdl_started) || READ_ONCE(wifi->awdl_dev))
		awdl_destroy(wifi, true, AWDL_REASON_RECONFIGURE);
	if (mac)
		ether_addr_copy(addr, mac);
	else
		eth_random_addr(addr);
	mutex_lock(&wifi->lock);
	ret = awdl_fw_start(wifi, addr, airplay > 0);
	mutex_unlock(&wifi->lock);
	if (ret)
		return ret;
	ret = awdl_create(wifi, addr);
	if (!ret && !netif_running(wifi->netdev))
		/* wlan0 went down meanwhile, before awdl0 was there to remove */
		ret = -ENETDOWN;
	if (ret) {
		dev_warn(&wifi->control->pdev->dev, "AWDL: awdl0 not created: %d\n",
			 ret);
		awdl_destroy(wifi, true, AWDL_REASON_REQUEST);
		return ret;
	}
	awdl_notify(wifi, AWDL_REASON_REQUEST);
	return 0;
}

/* The control API's link state of a peer, AWDL_NL_PEER_LINK. data_tx_lock. */
static u8 awdl_nl_link(struct centauri_t6050_wifi *wifi, const u8 *mac)
{
	int i = awdl_link_find(wifi, mac);

	if (i < 0)
		return 0;
	switch (wifi->awdl_link[i].state) {
	case AWDL_LINK_READY:
		return 2;
	case AWDL_LINK_FAILED:
		return 3;
	case AWDL_LINK_NONE:
	case AWDL_LINK_CLOSE:
		return 0;
	default:
		return 1;
	}
}

/* Per-peer TX rings free, or idle long enough to be recycled */
static u32 awdl_rings_free(struct centauri_t6050_wifi *wifi)
{
	u32 open = READ_ONCE(wifi->data_rings_open), free = 0;

	spin_lock_bh(&wifi->data_tx_lock);
	for (unsigned int i = 1; i < AWDL_TR_COUNT; i++) {
		u8 state = wifi->awdl_link[i].state;

		if (!(open & BIT(AWDL_TR_BIT(i))))
			free += state == AWDL_LINK_NONE ||
				state == AWDL_LINK_FAILED;
		else
			free += awdl_ring_idle(wifi, i, false);
	}
	spin_unlock_bh(&wifi->data_tx_lock);
	return free;
}

static int awdl_nl_state(struct sk_buff *msg, struct centauri_t6050_wifi *wifi)
{
	u8 mac[ETH_ALEN] = {}, master[ETH_ALEN] = {}, parent[ETH_ALEN] = {};
	u8 follow[ETH_ALEN] = {}, slots[AWDL_SEQ_SLOTS] = {};
	char name[IFNAMSIZ] = "";
	struct net_device *dev;
	bool running, synced = false, airplay = false;
	int ifindex = 0;
	u8 channel = 0;
	u16 dps = 0;
	u32 free;

	mutex_lock(&wifi->awdl_mutex);
	dev = wifi->awdl_dev;
	if (dev) {
		ifindex = dev->ifindex;
		strscpy(name, dev->name);
		ether_addr_copy(mac, dev->dev_addr);
	}
	mutex_lock(&wifi->lock);
	running = dev && wifi->awdl_started;
	if (running && wifi->awdl_sync_count &&
	    is_valid_ether_addr(wifi->awdl_root)) {
		ether_addr_copy(master, wifi->awdl_root);
		ether_addr_copy(parent, wifi->awdl_parent);
		/* In the master's tree (through @parent or another peer) */
		synced = wifi->awdl_aw_count &&
			 ether_addr_equal(wifi->awdl_aw + AWDL_AW_SYNC,
					  wifi->awdl_root);
	}
	if (running && wifi->awdl_aw_count)
		channel = wifi->awdl_aw[AWDL_AW_CHANNEL];
	if (running) {
		airplay = wifi->awdl_airplay;
		dps = wifi->awdl_tpl_len ? wifi->awdl_dps : 0;
		ether_addr_copy(follow, wifi->awdl_follow_mac);
		memcpy(slots, wifi->awdl_seq_cur, AWDL_SEQ_SLOTS);
	}
	mutex_unlock(&wifi->lock);
	free = awdl_rings_free(wifi);
	mutex_unlock(&wifi->awdl_mutex);

	if (nla_put_u8(msg, AWDL_NL_ATTR_RUNNING, running) ||
	    nla_put_u32(msg, AWDL_NL_ATTR_IFINDEX, ifindex) ||
	    nla_put_u32(msg, AWDL_NL_ATTR_RINGS_FREE, free) ||
	    (dev && (nla_put_string(msg, AWDL_NL_ATTR_IFNAME, name) ||
		     nla_put(msg, AWDL_NL_ATTR_MAC, ETH_ALEN, mac))) ||
	    (is_valid_ether_addr(master) &&
	     (nla_put(msg, AWDL_NL_ATTR_MASTER, ETH_ALEN, master) ||
	      nla_put(msg, AWDL_NL_ATTR_PARENT, ETH_ALEN, parent) ||
	      nla_put_u8(msg, AWDL_NL_ATTR_SYNCED, synced))) ||
	    (channel && nla_put_u8(msg, AWDL_NL_ATTR_CHANNEL, channel)) ||
	    (running &&
	     (nla_put_u8(msg, AWDL_NL_ATTR_AIRPLAY, airplay) ||
	      nla_put(msg, AWDL_NL_ATTR_SEQUENCE, AWDL_SEQ_SLOTS, slots) ||
	      (dps && nla_put_u16(msg, AWDL_NL_ATTR_DPS_FLAGS, dps)) ||
	      (is_valid_ether_addr(follow) &&
	       nla_put(msg, AWDL_NL_ATTR_FOLLOW, ETH_ALEN, follow)))))
		return -EMSGSIZE;
	return 0;
}

static int awdl_nl_peers(struct sk_buff *msg, struct centauri_t6050_wifi *wifi)
{
	struct awdl_peer *peers;
	struct nlattr *all;
	unsigned int n = 0;
	int ret = -EMSGSIZE;

	peers = kmalloc_array(AWDL_PEERS, sizeof(*peers), GFP_KERNEL);
	if (!peers)
		return -ENOMEM;
	mutex_lock(&wifi->lock);
	memcpy(peers, wifi->awdl_peers, AWDL_PEERS * sizeof(*peers));
	mutex_unlock(&wifi->lock);
	all = nla_nest_start(msg, AWDL_NL_ATTR_PEERS);
	if (!all)
		goto out;
	for (unsigned int i = 0; i < AWDL_PEERS; i++) {
		const struct awdl_peer *p = &peers[i];
		struct nlattr *one;
		u8 link;

		if (!p->frames)
			continue;
		spin_lock_bh(&wifi->data_tx_lock);
		link = awdl_nl_link(wifi, p->mac);
		spin_unlock_bh(&wifi->data_tx_lock);
		one = nla_nest_start(msg, ++n);
		if (!one ||
		    nla_put(msg, AWDL_NL_PEER_MAC, ETH_ALEN, p->mac) ||
		    nla_put_u32(msg, AWDL_NL_PEER_AGE_MS,
				jiffies_to_msecs(jiffies - p->seen)) ||
		    nla_put_s32(msg, AWDL_NL_PEER_RSSI, p->rssi) ||
		    nla_put_u32(msg, AWDL_NL_PEER_FRAMES, p->frames) ||
		    nla_put_u8(msg, AWDL_NL_PEER_LINK, link) ||
		    (p->sync_seen && is_valid_ether_addr(p->sync.master) &&
		     (nla_put(msg, AWDL_NL_PEER_MASTER, ETH_ALEN,
			      p->sync.master) ||
		      nla_put_u8(msg, AWDL_NL_PEER_DISTANCE,
				 p->sync.distance))))
			goto out;
		nla_nest_end(msg, one);
	}
	nla_nest_end(msg, all);
	ret = 0;
out:
	kfree(peers);
	return ret;
}

/* Tell the "events" group that AWDL started or stopped, and why. */
static void awdl_notify(struct centauri_t6050_wifi *wifi, u8 reason)
{
	struct sk_buff *msg;
	void *hdr;

	if (!READ_ONCE(awdl_genl_registered) ||
	    !genl_has_listeners(&awdl_genl_family, &init_net, 0))
		return;
	msg = genlmsg_new(NLMSG_DEFAULT_SIZE, GFP_KERNEL);
	if (!msg)
		return;
	hdr = genlmsg_put(msg, 0, 0, &awdl_genl_family, 0, AWDL_NL_CMD_EVENT);
	if (!hdr || awdl_nl_state(msg, wifi) ||
	    nla_put_u8(msg, AWDL_NL_ATTR_REASON, reason)) {
		nlmsg_free(msg);
		return;
	}
	genlmsg_end(msg, hdr);
	genlmsg_multicast(&awdl_genl_family, msg, 0, 0, GFP_KERNEL);
}

static int awdl_nl_doit(struct sk_buff *skb, struct genl_info *info)
{
	u8 cmd = info->genlhdr->cmd;
	struct centauri_t6050_wifi *wifi;
	struct sk_buff *msg = NULL;
	void *hdr;
	int ret;

	mutex_lock(&awdl_ctl_lock);
	wifi = awdl_ctl_wifi;
	/* awdl=0 refuses a start; a stop and the queries still work */
	if (READ_ONCE(awdl) <= 0 && cmd == AWDL_NL_CMD_START)
		ret = -EOPNOTSUPP;
	else if (!wifi)
		ret = -ENODEV;
	else if (cmd == AWDL_NL_CMD_START) {
		const struct nlattr *a = info->attrs[AWDL_NL_ATTR_MAC];
		const struct nlattr *ap = info->attrs[AWDL_NL_ATTR_AIRPLAY];

		if (a && !is_valid_ether_addr(nla_data(a))) {
			NL_SET_ERR_MSG_ATTR(info->extack, a,
					    "not a unicast MAC address");
			ret = -EINVAL;
		} else {
			ret = awdl_start(wifi, a ? nla_data(a) : NULL,
					 ap ? !!nla_get_u8(ap) : -1);
		}
	} else if (cmd == AWDL_NL_CMD_SET_ROLE) {
		const struct nlattr *ap = info->attrs[AWDL_NL_ATTR_AIRPLAY];

		if (!ap) {
			NL_SET_ERR_MSG(info->extack, "AIRPLAY missing");
			ret = -EINVAL;
		} else {
			ret = awdl_set_airplay(wifi, nla_get_u8(ap));
		}
	} else if (cmd == AWDL_NL_CMD_STOP) {
		awdl_destroy(wifi, true, AWDL_REASON_REQUEST);
		ret = 0;
	} else {
		ret = 0;
	}
	if (ret)
		goto out;
	ret = -ENOMEM;
	msg = genlmsg_new(NLMSG_DEFAULT_SIZE, GFP_KERNEL);
	if (!msg)
		goto out;
	hdr = genlmsg_put_reply(msg, info, &awdl_genl_family, 0, cmd);
	ret = -EMSGSIZE;
	if (!hdr)
		goto out;
	ret = cmd == AWDL_NL_CMD_GET_PEERS ? awdl_nl_peers(msg, wifi) :
					     awdl_nl_state(msg, wifi);
	if (ret)
		goto out;
	genlmsg_end(msg, hdr);
	ret = genlmsg_reply(msg, info);
	msg = NULL;
out:
	mutex_unlock(&awdl_ctl_lock);
	nlmsg_free(msg);
	return ret;
}

static const struct nla_policy awdl_nl_policy[AWDL_NL_ATTR_MAX + 1] = {
	[AWDL_NL_ATTR_MAC] = NLA_POLICY_ETH_ADDR,
	[AWDL_NL_ATTR_AIRPLAY] = NLA_POLICY_MAX(NLA_U8, 1),
};

static const struct genl_small_ops awdl_nl_ops[] = {
	{ .cmd = AWDL_NL_CMD_START, .doit = awdl_nl_doit,
	  .flags = GENL_ADMIN_PERM },
	{ .cmd = AWDL_NL_CMD_STOP, .doit = awdl_nl_doit,
	  .flags = GENL_ADMIN_PERM },
	{ .cmd = AWDL_NL_CMD_GET_STATE, .doit = awdl_nl_doit,
	  .flags = GENL_ADMIN_PERM },
	{ .cmd = AWDL_NL_CMD_GET_PEERS, .doit = awdl_nl_doit,
	  .flags = GENL_ADMIN_PERM },
	{ .cmd = AWDL_NL_CMD_SET_ROLE, .doit = awdl_nl_doit,
	  .flags = GENL_ADMIN_PERM },
};

static const struct genl_multicast_group awdl_nl_groups[] = {
	{ .name = AWDL_GENL_MCGRP, .flags = GENL_MCAST_CAP_NET_ADMIN },
};

static struct genl_family awdl_genl_family __ro_after_init = {
	.name = AWDL_GENL_NAME,
	.version = AWDL_GENL_VERSION,
	.maxattr = AWDL_NL_ATTR_MAX,
	.policy = awdl_nl_policy,
	.module = THIS_MODULE,
	.small_ops = awdl_nl_ops,
	.n_small_ops = ARRAY_SIZE(awdl_nl_ops),
	.mcgrps = awdl_nl_groups,
	.n_mcgrps = ARRAY_SIZE(awdl_nl_groups),
	.parallel_ops = true,
};

/* Module load and unload: the family exists while the driver is loaded. */
void centauri_t6050_awdl_init(void)
{
	int ret = genl_register_family(&awdl_genl_family);

	if (ret)
		pr_warn("centauri: AWDL control family not registered: %d\n",
			ret);
	else
		WRITE_ONCE(awdl_genl_registered, true);
}

void centauri_t6050_awdl_exit(void)
{
	if (READ_ONCE(awdl_genl_registered)) {
		WRITE_ONCE(awdl_genl_registered, false);
		genl_unregister_family(&awdl_genl_family);
	}
}

/*
 * Open data ring @id. @client is the 10-byte client data that binds it to an
 * interface (see centauri_awdl.h), or NULL for the station's (all zero; the
 * AWDL RX completion ring gets its interface byte).
 */
static int data_ring_open_client(struct centauri_t6050_wifi *wifi,
				 unsigned int id, const u8 *client)
{
	u8 message[0x34 + 10] = { 0 };
	unsigned int vector, offset, size, bit, doorbell, irq;
	bool transfer = false;
	spinlock_t *lock; /* the data lock that guards ring id */
	int ret;

	lockdep_assert_held(&wifi->lock);
	if (wifi->data_failed)
		return -EIO;
	if (id == 76) {
		vector = 192;
		offset = 0x200000;
		size = 2048;
		bit = 0;
		doorbell = 18;
		irq = DATA_TX_VECTOR;
	} else if (id == 14) {
		vector = 206;
		offset = 0x220000;
		size = 256;
		bit = 1;
		doorbell = 11;
		irq = DATA_RX_VECTOR;
	} else if (id == 15) {
		vector = 207;
		offset = 0x240000;
		size = DATA_RX_SLOTS;
		bit = 2;
		doorbell = 11;
		irq = DATA_RX_VECTOR;
	} else if (id == AWDL_RX_CR) {
		vector = AWDL_RX_VECTOR;
		offset = AWDL_RX_OFFSET;
		size = DATA_RX_SLOTS;
		bit = AWDL_RX_BIT;
		doorbell = 11;
		irq = DATA_RX_VECTOR;
	} else if (id == AWDL_TX_CR) {
		vector = AWDL_TX_CR_VECTOR;
		offset = AWDL_TX_CR_OFFSET;
		size = DATA_TX_SLOTS;
		bit = AWDL_TX_CR_BIT;
		doorbell = 18;
		irq = DATA_TX_VECTOR;
	} else if (id >= AWDL_TR_FIRST && id < AWDL_TR_FIRST + AWDL_TR_COUNT) {
		transfer = true;
		vector = id;
		offset = AWDL_TR_OFFSET + (id - AWDL_TR_FIRST) * AWDL_TR_SPAN;
		size = AWDL_TR_SLOTS;
		bit = AWDL_TR_BIT(id - AWDL_TR_FIRST);
		doorbell = 18;
		irq = DATA_TX_VECTOR;
	} else if (id == 24 || id == 25 || id == 12) {
		transfer = true;
		vector = id;
		offset = id == 12 ? 0x520000 : id == 24 ? 0x500000 : 0x540000;
		size = id == 12 ? DATA_RX_SLOTS : DATA_TX_SLOTS;
		bit = id == 12 ? 4 : id == 24 ? 3 : 5;
		doorbell = id == 12 ? 11 : 18;
		irq = id == 12 ? DATA_RX_VECTOR : DATA_TX_VECTOR;
	} else {
		return -EINVAL;
	}
	if (readl(wifi->a.bar + 8) != 2) {
		ret = -EIO;
		goto out;
	}
	if (wifi->data_rings_open & BIT(bit))
		return 0;
	if (wifi->connecting || wifi->scan_request) {
		ret = -EBUSY;
		goto out;
	}
	memset(wifi->a.window + offset, 0, size * 32);
	index_write(wifi, transfer ? 1 : 0, vector, 0);
	index_write(wifi, transfer ? 3 : 2, vector, 0);
	message[0] = transfer ? 1 : 2;
	message[2] = transfer && id == 12 ? 0 : 4;
	put_unaligned_le16(id, message + 4);
	put_unaligned_le16(vector, message + 6);
	put_unaligned_le64(wifi->a.window_dma + offset, message + 8);
	if (transfer) {
		put_unaligned_le64(~0ULL, message + 0x10);
		put_unaligned_le16(size, message + 0x18);
		put_unaligned_le16(id == 12 ? 12 : bit >= AWDL_TR_BIT(0) ?
						   AWDL_TX_CR : 76,
				   message + 0x1a);
		put_unaligned_le16(doorbell, message + 0x1c);
		put_unaligned_le16(id == 12 ? 0x220 : 0, message + 0x1e);
		put_unaligned_le32(16, message + 0x20);
		put_unaligned_le16(irq, message + 0x24);
		if (client)
			memcpy(message + 0x34, client, 10);
	} else {
		put_unaligned_le16(size, message + 0x10);
		put_unaligned_le16(id == 15 || id == AWDL_RX_CR ? 12 : 0xffff,
				   message + 0x12);
		/* Client data: byte 1 = the interface's hardware index */
		if (client)
			memcpy(message + 0x2c, client, 10);
		else if (id == AWDL_RX_CR)
			message[0x2c + 1] = AWDL_HW_INDEX;
		put_unaligned_le16(doorbell, message + 0x14);
		put_unaligned_le32(1, message + 0x18);
		put_unaligned_le16(irq, message + 0x1c);
	}

	ret = alpha_message(wifi, message, (transfer ? 0x34 : 0x2c) + 10);
	if (!ret && readl(wifi->a.bar + 8) != 2)
		ret = -EIO;
	if (ret) {
		/* AWDL's rings (77, 26-33) never take the station's data down */
		if (id != AWDL_TX_CR &&
		    (id < AWDL_TR_FIRST || id >= AWDL_TR_FIRST + AWDL_TR_COUNT))
			wifi->data_failed = true;
		goto out;
	}
	if (transfer && id == 12) {
		unsigned int slot;

		for (slot = 0; slot < size - 1; slot++) {
			u8 *descriptor = wifi->a.window + offset + slot * 16;
			u32 buffer = DATA_RX_BUFFER + slot * 4096;

			memset(wifi->a.window + buffer, 0, 4096);
			put_unaligned_le32(1 | (4096 << 8), descriptor);
			put_unaligned_le64(wifi->a.window_dma + buffer,
					   descriptor + 4);
			put_unaligned_le32(slot + 1, descriptor + 12);
		}
		dma_wmb();
		index_write(wifi, 3, vector, size - 1);
		dma_wmb();
		writel(1, wifi->a.bar + 0x1050);
	}
	/*
	 * Publish the ring to the data paths only now, under their lock, so
	 * that they never see it before it is set up.
	 */
	lock = bit == 2 || bit == 4 || bit == AWDL_RX_BIT ? &wifi->data_rx_lock :
							     &wifi->data_tx_lock;
	spin_lock_bh(lock);
	WRITE_ONCE(wifi->data_rings_open, wifi->data_rings_open | BIT(bit));
	spin_unlock_bh(lock);
out:
	return ret;
}

static int data_ring_open(struct centauri_t6050_wifi *wifi, unsigned int id)
{
	return data_ring_open_client(wifi, id, NULL);
}

static int data_start(struct centauri_t6050_wifi *wifi)
{
	static const unsigned int rings[] = { 76, 15, 12, 25 };
	int ret;

	for (unsigned int i = 0; i < ARRAY_SIZE(rings); i++) {
		ret = data_ring_open(wifi, rings[i]);
		if (ret)
			return ret;
	}
	return 0;
}

static int query_link_status(struct centauri_t6050_wifi *wifi)
{
	size_t size = sizeof(wifi->link_status);
	int ret;

	if (!wifi->configured)
		return -ENETDOWN;
	ret = command_reply(wifi, 20, NULL, 0, wifi->link_status, &size, NULL);
	if (!ret) {
		size = min(size, sizeof(wifi->link_status));
		wifi->link_status_blob.size = size;
		wifi->station_signal_valid =
			link_status_read(wifi->link_status, size,
					 &wifi->station_signal, &wifi->link);
		if (wifi->connected)
			link_info_log(wifi);
	}
	wifi->station_signal_at = jiffies;
	return ret;
}

static int data_stats_show(struct seq_file *m, void *unused)
{
	struct centauri_t6050_wifi *wifi = m->private;
	u32 rx[3], tx[9];

	spin_lock_bh(&wifi->data_rx_lock);
	rx[0] = wifi->data_rx_received;
	rx[1] = wifi->data_rx_reposted;
	rx[2] = wifi->data_rx_bad;
	spin_unlock_bh(&wifi->data_rx_lock);
	spin_lock_bh(&wifi->data_tx_lock);
	tx[0] = wifi->data_tx_submitted;
	tx[1] = wifi->data_tx_completed;
	tx[2] = wifi->data_tx_submitted - wifi->data_tx_completed;
	tx[3] = wifi->data_tx_failed;
	tx[4] = wifi->data_tx_bad;
	tx[5] = wifi->data_tx_coalesced;
	tx[6] = skb_queue_len(&wifi->data_tx_queue);
	tx[7] = wifi->data_tx_capped;
	tx[8] = wifi->data_tx_cap_bypassed;
	spin_unlock_bh(&wifi->data_tx_lock);
	seq_printf(m,
		   "rx received %u reposted %u bad %u\n"
		   "tx submitted %u completed %u in_flight %u failed %u bad %u coalesced %u\n"
		   "tx queued %u capped %u cap_bypassed %u\n",
		   rx[0], rx[1], rx[2], tx[0], tx[1], tx[2], tx[3], tx[4],
		   tx[5], tx[6], tx[7], tx[8]);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(data_stats);

/* debugfs link_info: what the firmware says about the association now. */
static int link_info_show(struct seq_file *s, void *unused)
{
	struct centauri_t6050_wifi *wifi = s->private;
	const struct link_info *info = &wifi->link;
	char line[64];
	unsigned int i;

	mutex_lock(&wifi->lock);
	if (!wifi->connected || READ_ONCE(wifi->stopping)) {
		seq_puts(s, "not associated\n");
		goto out;
	}
	if (query_link_status(wifi)) {
		seq_puts(s, "interface status query failed\n");
		goto out;
	}
	if (!info->valid) {
		seq_puts(s, "no link TLV in the interface status\n");
		goto out;
	}
	seq_printf(s, "phy mode: %u (%s)\n", info->phy_mode,
		   link_phy_name(info->phy_mode));
	link_channel_print(line, sizeof(line), &info->channel);
	seq_printf(s, "channel: %s (width code %u)\n", line,
		   info->channel.width);
	if (wifi->station_signal_valid)
		seq_printf(s, "signal: %d dBm\n", wifi->station_signal);
	seq_printf(s, "mlo links: %u\n", info->mlo_links);
	for (i = 0; i < info->mlo_links; i++) {
		link_channel_print(line, sizeof(line), &info->mlo_channel[i]);
		seq_printf(s, "mlo link %u: %s (width code %u)\n", i, line,
			   info->mlo_channel[i].width);
	}
out:
	mutex_unlock(&wifi->lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(link_info);

/* One line per management-ring packet for an interface other than 0, oldest first. */
static int aci_frames_show(struct seq_file *s, void *unused)
{
	struct centauri_t6050_wifi *wifi = s->private;
	unsigned int n, first;

	mutex_lock(&wifi->lock);
	n = min_t(unsigned int, wifi->aci_frame_count, ACI_FRAME_LOG);
	first = wifi->aci_frame_count - n;
	for (unsigned int i = first; i < wifi->aci_frame_count; i++) {
		const struct aci_frame_record *f =
			&wifi->aci_frames[i % ACI_FRAME_LOG];

		size_t frame = f->size > 0x60 ? f->size - 0x60 : 0;

		/* %ph prints at most 64 bytes: the frame twice, 64 + 32. */
		seq_printf(s, "%u if=%u size=%u hdr=%*phN meta=%*phN frame=%*phN",
			   i, f->header[ACI_HDR_IFIDX], f->size, 24, f->header,
			   32, f->data, (int)min_t(size_t, frame, 64),
			   f->data + 0x60);
		seq_printf(s, "%*phN\n",
			   (int)(frame > 64 ? min_t(size_t, frame - 64, 32) : 0),
			   f->data + 0x60 + 64);
	}
	mutex_unlock(&wifi->lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(aci_frames);

/*
 * What the ACI probe may send. Interface 0 (the station that carries the
 * owner's network) only gets read-only queries. Interfaces 1 (AWDL) and 2
 * (NAN) get their own system commands (configure 1, start 2, stop 3,
 * system capabilities 8 (macOS reads the AWDL defaults this way), set and
 * get interface configuration 12 and 13, interface status 20) and
 * their command groups (5 AWDL, 9 NAN). Interface 4 (the firmware's soft
 * AP, which runs its own beacons and WPA2/SAE handshakes) gets configure,
 * start, stop, set and get interface configuration and interface status,
 * and AciApDisconnectClient (group 19, op 0); its channel switch, low-power
 * and vendor-IE commands stay refused. Connect (2), security (3), scan
 * (1), monitor mode (system 54, 55, 66) and power commands stay refused.
 */
static bool aci_allowed(u8 ifidx, u32 id)
{
	u16 group = id >> 16, op = id & 0xffff;

	if (ifidx == ACI_IF_STATION)
		return group == 0 && (op == 0 || op == 8 || op == 10 ||
				      op == 13 || op == 18 || op == 19 ||
				      op == 20 || op == 50);
	if (ifidx == ACI_IF_AP)
		return (group == 0 && (op == 1 || op == 2 || op == 3 || op == 12 ||
				       op == 13 || op == 20)) ||
		       (group == 19 && op == 0);
	if (ifidx > ACI_IF_MAX)
		return false;
	if (group == 0)
		return op == 1 || op == 2 || op == 3 || op == 8 || op == 12 ||
		       op == 13 || op == 20;
	return (ifidx == 1 && group == 5) || (ifidx == 2 && group == 9);
}

/*
 * Write: u8 interface, u8 0, u16 0, le32 command, payload. The command runs
 * at once. Read: le32 result (0 or -errno), le16 firmware status, le16
 * reply length, reply.
 */
static ssize_t aci_write(struct file *file, const char __user *ubuf,
			 size_t count, loff_t *ppos)
{
	struct centauri_t6050_wifi *wifi = file->private_data;
	u8 *buf;
	size_t reply_size = REPLY_SIZE;
	u32 id;
	u8 ifidx, awdl_mac[ETH_ALEN];
	int ret, level;
	bool awdl_make = false, awdl_remove = false;

	if (!READ_ONCE(aci_debug))
		return -EPERM;
	if (count < 8 || count > 8 + REPLY_SIZE)
		return -EINVAL;
	buf = memdup_user(ubuf, count);
	if (IS_ERR(buf))
		return PTR_ERR(buf);
	ifidx = buf[0];
	id = get_unaligned_le32(buf + 4);
	if (buf[1] || buf[2] || buf[3] || (id & BIT(31)) ||
	    !aci_allowed(ifidx, id)) {
		kfree(buf);
		return -EPERM;
	}
	mutex_lock(&wifi->lock);
	if (READ_ONCE(wifi->stopping) || wifi->command_failed ||
	    !wifi->configured) {
		ret = -ENETDOWN;
		reply_size = 0;
	} else {
		if (ifidx != ACI_IF_STATION)
			wifi->aci_other_if = true;
		ret = 0;
		level = READ_ONCE(awdl);
		/*
		 * awdl: the shared data rings (as wlan0's open does: the RX
		 * free ring 12 serves AWDL too), then AWDL's own, before the
		 * firmware configures the interface, in macOS's order.
		 */
		if (ifidx == 1 && id == 1 && level >= AWDL_RX)
			ret = data_start(wifi);
		if (!ret && ifidx == 1 && id == 1 &&
		    (READ_ONCE(awdl_rx_ring) || level >= AWDL_RX)) {
			ret = data_ring_open(wifi, AWDL_RX_CR);
			dev_info(&wifi->control->pdev->dev,
				 "ACI probe: AWDL RX completion ring %u (vector %u, interface 1): %d\n",
				 AWDL_RX_CR, AWDL_RX_VECTOR, ret);
		}
		if (!ret && ifidx == 1 && id == 1 && level >= AWDL_TX_MC)
			ret = awdl_tr_open(wifi, AWDL_TR_MC, NULL);
		wifi->command_ifidx = ifidx;
		if (!ret)
			ret = command_reply(wifi, id, buf + 8, count - 8,
					    wifi->aci_result + 8, &reply_size,
					    NULL);
		wifi->command_ifidx = ACI_IF_STATION;
		if (!ret && ifidx == 1 && id == 2)
			wifi->aci_awdl_started = jiffies ?: 1;
		/*
		 * awdl: configure makes awdl0 (at awdl >= 1), start brings it
		 * up, stop removes it. Start and stop are followed whatever
		 * awdl is now: it can change at run time.
		 */
		if (!ret && ifidx == AWDL_HW_INDEX) {
			struct net_device *dev = READ_ONCE(wifi->awdl_dev);

			if (id == 1 && count - 8 >= ETH_ALEN && level >= AWDL_RX) {
				awdl_make = true;
				ether_addr_copy(awdl_mac, buf + 8);
			} else if (id == 2) {
				WRITE_ONCE(wifi->awdl_started, true);
				/* awdl_seq: the probe chose its own ff04 */
				wifi->awdl_seq_ok = false;
				/* and its own templates: no SET_ROLE */
				wifi->awdl_tpl_len = 0;
				wifi->awdl_airplay = false;
				wifi->awdl_dps = 0;
				memset(wifi->awdl_seq_cur, 0,
				       sizeof(wifi->awdl_seq_cur));
				eth_zero_addr(wifi->awdl_follow_mac);
				wifi->awdl_follow_len = 0;
				if (dev)
					netif_carrier_on(dev);
				/* awdl_sync: a fresh start follows no one yet */
				wifi->awdl_sync_count = 0;
				wifi->awdl_aw_count = 0;
				eth_zero_addr(wifi->awdl_parent);
				eth_zero_addr(wifi->awdl_root);
				queue_delayed_work(system_percpu_wq,
						   &wifi->awdl_work,
						   AWDL_SYNC_FIRST);
			} else if (id == 3) {
				WRITE_ONCE(wifi->awdl_started, false);
				awdl_remove = true;
			}
		}
		if (ret && ret != -EREMOTEIO)
			reply_size = 0;
	}
	reply_size = min_t(size_t, reply_size, REPLY_SIZE);
	put_unaligned_le32((u32)ret, wifi->aci_result);
	put_unaligned_le16(ret ? wifi->reply_status : 0, wifi->aci_result + 4);
	put_unaligned_le16(reply_size, wifi->aci_result + 6);
	wifi->aci_result_size = 8 + reply_size;
	dev_info(&wifi->control->pdev->dev,
		 "ACI probe: interface %u command %#x: %d (firmware status %u, %zu reply bytes)\n",
		 ifidx, id, ret, ret ? wifi->reply_status : 0, reply_size);
	mutex_unlock(&wifi->lock);
	kfree(buf);
	if (awdl_make) {
		ret = awdl_create(wifi, awdl_mac);
		if (ret)
			dev_warn(&wifi->control->pdev->dev,
				 "AWDL: awdl0 not created: %d\n", ret);
	}
	if (awdl_remove)
		awdl_destroy(wifi, false, AWDL_REASON_REQUEST);
	return count;
}

static ssize_t aci_read(struct file *file, char __user *ubuf, size_t count,
			loff_t *ppos)
{
	struct centauri_t6050_wifi *wifi = file->private_data;
	ssize_t ret;

	mutex_lock(&wifi->lock);
	ret = simple_read_from_buffer(ubuf, count, ppos, wifi->aci_result,
				      wifi->aci_result_size);
	mutex_unlock(&wifi->lock);
	return ret;
}

static const struct file_operations aci_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = aci_read,
	.write = aci_write,
	.llseek = default_llseek,
};

/* One line per event, oldest first: count, id, status, size, header, data. */
static int aci_events_show(struct seq_file *s, void *unused)
{
	struct centauri_t6050_wifi *wifi = s->private;
	unsigned int n, first;

	mutex_lock(&wifi->lock);
	n = min_t(unsigned int, wifi->aci_event_count, ACI_EVENT_LOG);
	first = wifi->aci_event_count - n;
	for (unsigned int i = first; i < wifi->aci_event_count; i++) {
		const struct aci_event_record *e =
			&wifi->aci_events[i % ACI_EVENT_LOG];

		seq_printf(s, "%u id=%#010x if=%u status=%u size=%u hdr=%*phN data=%*phN\n",
			   i, e->id, e->header[ACI_HDR_IFIDX], e->status,
			   e->size, 24, e->header,
			   (int)min_t(size_t, e->size, ACI_EVENT_BYTES),
			   e->data);
	}
	mutex_unlock(&wifi->lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(aci_events);

int centauri_t6050_wifi_register(struct centauri_t6050 *c)
{
	struct centauri_t6050_wifi *wifi;
	u8 address[ETH_ALEN];
	int ret;

	wifi = kzalloc_obj(*wifi);
	if (!wifi)
		return -ENOMEM;
	wifi->control = c;
	mutex_init(&wifi->lock);
	mutex_init(&wifi->awdl_mutex);
	INIT_DELAYED_WORK(&wifi->awdl_work, awdl_worker);
	for (unsigned int i = 0; i < AWDL_TR_COUNT; i++)
		skb_queue_head_init(&wifi->awdl_link[i].pending);
	skb_queue_head_init(&wifi->awdl_rx_frames);
	spin_lock_init(&wifi->data_rx_lock);
	spin_lock_init(&wifi->data_tx_lock);
	skb_queue_head_init(&wifi->data_tx_queue);
	INIT_WORK(&wifi->scan_work, scan_worker);
	INIT_WORK(&wifi->connect_work, connect_worker);
	INIT_WORK(&wifi->link_work, link_worker);
	INIT_DELAYED_WORK(&wifi->ps_work, ps_worker);
	smp_store_release(&c->wifi, wifi);
	ret = centauri_t6050_alpha_resources(c, &wifi->a);
	if (ret)
		goto failed;
	wifi->wiphy = wiphy_new(&wifi_ops, sizeof(struct centauri_t6050_wifi *));
	wifi->netdev = alloc_etherdev(sizeof(struct centauri_t6050_wifi *));
	if (!wifi->wiphy || !wifi->netdev) {
		ret = -ENOMEM;
		goto failed;
	}
	*(struct centauri_t6050_wifi **)wiphy_priv(wifi->wiphy) = wifi;
	*(struct centauri_t6050_wifi **)netdev_priv(wifi->netdev) = wifi;
	netif_napi_add(wifi->netdev, &wifi->rx_napi, rx_poll);
	set_wiphy_dev(wifi->wiphy, &c->pdev->dev);
	wifi->wiphy->interface_modes = BIT(NL80211_IFTYPE_STATION);
	wifi->wiphy->max_scan_ssids = 1;
	/*
	 * cfg80211 refuses a scan whose IEs exceed this. wpa_supplicant 2.11
	 * adds 15 bytes to every scan (Extended Capabilities and an empty
	 * Mesh ID); 512, wl1251's limit for the same reason, leaves room for
	 * optional ones such as WPS or Interworking. The scan command has no
	 * known field for IEs (only channels, options and SSID), so
	 * scan_profile27() drops them.
	 */
	wifi->wiphy->max_scan_ie_len = 512;
	/*
	 * The firmware lists the 6 GHz channels as passive, so each takes the
	 * full listen time: cfg80211 scans 6 GHz after the other bands instead,
	 * on the preferred scanning channels and those the 2.4/5 GHz APs report.
	 */
	wifi->wiphy->flags |= WIPHY_FLAG_SPLIT_SCAN_6GHZ;
	/*
	 * An AP serving several networks on one radio, the rule at 6 GHz,
	 * beacons one of them and describes the others in a multiple-BSSID
	 * element. cfg80211 makes scan entries for those nontransmitted BSSes
	 * only with this set; the firmware joins any of them by its BSSID.
	 */
	wifi->wiphy->support_mbssid = true;
	wifi->wiphy->signal_type = CFG80211_SIGNAL_TYPE_MBM;
	wifi->wiphy->reg_notifier = wifi_regulatory;
	wifi->wiphy->cipher_suites = cipher_suites;
	wifi->wiphy->n_cipher_suites = ARRAY_SIZE(cipher_suites);
	wifi->wiphy->akm_suites = akm_suites;
	wifi->wiphy->n_akm_suites = ARRAY_SIZE(akm_suites);
	/*
	 * A connect request may list every AKM the client's profile allows:
	 * with the default of two, wpa_supplicant leaves out PSK, and its
	 * PMK, when it selected PSK-SHA256 on a profile that also allows SAE.
	 */
	wifi->wiphy->max_num_akm_suites = CFG80211_MAX_NUM_AKM_SUITES;
	wiphy_ext_feature_set(wifi->wiphy,
			      NL80211_EXT_FEATURE_4WAY_HANDSHAKE_STA_PSK);
	wiphy_ext_feature_set(wifi->wiphy, NL80211_EXT_FEATURE_SAE_OFFLOAD);
#ifdef CONFIG_PM
	wifi->wiphy->wowlan = &centauri_t6050_wowlan_support;
#endif

	ret = eth_platform_get_mac_address(&wifi->a.pdev->dev, address);
	if (!ret) {
		eth_hw_addr_set(wifi->netdev, address);
		ether_addr_copy(wifi->wiphy->perm_addr, address);
	} else if (ret == -EPROBE_DEFER) {
		goto failed;
	} else {
		eth_hw_addr_random(wifi->netdev);
		dev_warn(
			&wifi->a.pdev->dev,
			"No valid factory MAC property; using a random address\n");
	}
	/* The bands come from the firmware's reports: start the radio first. */
	ret = radio_start(wifi);
	if (ret) {
		if (ret == -EIO || ret == -ETIMEDOUT)
			c->boot_hw_failed = true;
		dev_err(&c->pdev->dev,
			"Wi-Fi ring/interface setup failed: %d\n", ret);
		goto failed;
	}
	bands_init(wifi);
	ret = wiphy_register(wifi->wiphy);
	if (ret)
		goto failed;
	wifi->registered = true;
	debugfs_create_blob("hw_channels", 0400, wifi->wiphy->debugfsdir,
			    &wifi->hw_channels_blob);
	debugfs_create_blob("system_caps", 0400, wifi->wiphy->debugfsdir,
			    &wifi->system_caps_blob);
	debugfs_create_file("data_stats", 0400, wifi->wiphy->debugfsdir, wifi,
			    &data_stats_fops);
	wifi->link_status_blob.data = wifi->link_status;
	debugfs_create_blob("interface_status", 0400, wifi->wiphy->debugfsdir,
			    &wifi->link_status_blob);
	debugfs_create_file("link_info", 0400, wifi->wiphy->debugfsdir, wifi,
			    &link_info_fops);
	debugfs_create_file("aci", 0600, wifi->wiphy->debugfsdir, wifi,
			    &aci_fops);
	debugfs_create_file("aci_events", 0400, wifi->wiphy->debugfsdir, wifi,
			    &aci_events_fops);
	debugfs_create_file("aci_frames", 0400, wifi->wiphy->debugfsdir, wifi,
			    &aci_frames_fops);
	debugfs_create_file("awdl", 0600, wifi->wiphy->debugfsdir, wifi,
			    &awdl_fops);
	rtnl_lock();
	channels_apply(wifi);
	rtnl_unlock();
	wifi->wdev.wiphy = wifi->wiphy;
	wifi->wdev.iftype = NL80211_IFTYPE_STATION;
	wifi->wdev.netdev = wifi->netdev;
	wifi->netdev->ieee80211_ptr = &wifi->wdev;
	wifi->netdev->netdev_ops = &net_ops;
	wifi->netdev->ethtool_ops = &centauri_ethtool_ops;
	SET_NETDEV_DEV(wifi->netdev, &c->pdev->dev);
	strscpy(wifi->netdev->name, "wlan%d", IFNAMSIZ);
	wifi->netdev->max_mtu = ETH_DATA_LEN;
	/*
	 * TX copies each frame into its ring slot with skb_copy_bits(), which
	 * reads paged data as well as linear, so paged frames need no
	 * linearizing first. No segmentation offload: a slot holds one frame
	 * of at most BUFFER_SIZE bytes.
	 */
	wifi->netdev->hw_features = NETIF_F_SG;
	wifi->netdev->features = NETIF_F_SG;

	ret = register_netdev(wifi->netdev);
	if (ret)
		goto failed;
	if (c->alpha_irqs.count > DATA_RX_VECTOR) {
		wifi->data_irq[0] = pci_irq_vector(c->alpha_irqs.pdev,
						   DATA_TX_VECTOR);
		wifi->data_irq[1] = pci_irq_vector(c->alpha_irqs.pdev,
						   DATA_RX_VECTOR);
	}
	smp_store_release(&wifi->irq_ready, true);
	schedule_work(&wifi->link_work);
	/* The firmware runs: where its crash logs are, for a halt */
	centauri_t6050_crashlog_start(c);
	/* The AWDL control API may use this Wi-Fi now */
	mutex_lock(&awdl_ctl_lock);
	awdl_ctl_wifi = wifi;
	mutex_unlock(&awdl_ctl_lock);

	return 0;
failed:
	centauri_t6050_wifi_unregister(c);
	return ret;
}

/*
 * For the crash logs (centauri_crashlog.c): a copy of the alpha scratch area, host memory the
 * firmware writes. Wi-Fi is registered while the crash-log code may call this.
 */
bool centauri_t6050_wifi_copy_scratch(struct centauri_t6050 *c, void *dst, size_t size)
{
	struct centauri_t6050_wifi *wifi = READ_ONCE(c->wifi);

	if (!wifi || !wifi->a.window || size > CEN_ALPHA_SCRATCH_SIZE)
		return false;
	memcpy(dst, wifi->a.window + CEN_ALPHA_SCRATCH_OFFSET, size);
	return true;
}

void centauri_t6050_wifi_unregister(struct centauri_t6050 *c)
{
	struct centauri_t6050_wifi *wifi = c->wifi;

	if (!wifi)
		return;
	/* The AWDL control API first: a command in progress finishes */
	mutex_lock(&awdl_ctl_lock);
	if (awdl_ctl_wifi == wifi)
		awdl_ctl_wifi = NULL;
	mutex_unlock(&awdl_ctl_lock);
	/* A crash-log copy in progress (it reads the scratch area) finishes first */
	centauri_t6050_crashlog_stop(c);
	WRITE_ONCE(wifi->stopping, true);
	WRITE_ONCE(wifi->connect_abort, true);
	WRITE_ONCE(wifi->scan_abort, true);
	smp_store_release(&c->wifi, NULL);

	for (unsigned int i = 0; i < c->alpha_irqs.count; i++)
		synchronize_irq(pci_irq_vector(c->alpha_irqs.pdev, i));
	if (wifi->netdev && wifi->netdev->reg_state == NETREG_REGISTERED)
		netif_tx_disable(wifi->netdev);
	/*
	 * awdl0 first (its frames ride wlan0's rings), without stopping AWDL:
	 * the firmware goes with this.
	 */
	cancel_delayed_work_sync(&wifi->awdl_work);
	awdl_destroy(wifi, false, AWDL_REASON_RESTART);

	cancel_scan(wifi);
	cancel_work_sync(&wifi->connect_work);
	cancel_work_sync(&wifi->link_work);
	mutex_lock(&wifi->lock);
	cancel_connect_locked(wifi);
	/* stopping already closes data_ready(); wait out a path past it. */
	data_quiesce(wifi);
	mutex_unlock(&wifi->lock);
	data_tx_flush(wifi);
	if (wifi->netdev && wifi->netdev->reg_state == NETREG_REGISTERED)
		unregister_netdev(wifi->netdev);
	if (wifi->registered)
		wiphy_unregister(wifi->wiphy);
	/*
	 * The netdev and wiphy callbacks are gone, and the data paths and the
	 * interrupt are closed: nothing is left to queue these (a command
	 * fault queues the link worker). Stopping ends a run without queuing
	 * either again; ps_work goes first, as its commands can fault.
	 */
	cancel_delayed_work_sync(&wifi->ps_work);
	cancel_work_sync(&wifi->link_work);
	cancel_delayed_work_sync(&wifi->awdl_work);
	skb_queue_purge(&wifi->awdl_rx_frames);
	if (wifi->wiphy)
		wiphy_free(wifi->wiphy);
	if (wifi->netdev)
		free_netdev(wifi->netdev);
	memzero_explicit(wifi, sizeof(*wifi));
	kfree(wifi);
}

#if IS_ENABLED(CONFIG_APPLE_CENTAURI_T6050_KUNIT_TEST)
#include "centauri_wifi_test.c"
#endif
