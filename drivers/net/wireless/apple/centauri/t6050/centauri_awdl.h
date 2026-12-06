/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The N1 firmware's AWDL data path, as macOS 27.3 drives it (AppleWLANPrime,
 * WLANACIAdapter, IO80211DriverKit; airdrop-10-datapath.md has every
 * citation), and as the firmware showed it on 2026-12-06 (airdrop-9 arm E).
 *
 * Interfaces are named by their hardware index, the value of ACI header
 * byte 0x0d and of byte 1 of a ring's open client data: station 0, AWDL 1,
 * NAN 2, NAN data 3, soft AP 4.
 *
 * Data RX completion (32 bytes): le32 at +12 carries in bits 8-10 the
 * hardware index of the interface the frame belongs to (macOS hands it to
 * toWLANInterfaceID()); the rest is as for the station. The frame of an AWDL
 * peer arrives in 802.3 form: DA, SA, a length, LLC/SNAP aa aa 03 00 17 f2
 * 08 00, the AWDL data header 03 04 <le16 sequence> 00 00, then the
 * EtherType and the payload. macOS sends the firmware's GeneralConfig
 * (0xfe08) back unchanged, so addRemoveAwdlLLCHeaderInFw stays 0, and turns
 * the frame into Ethernet on the host (AppleWLANDataRxCompletionQueueAWDL);
 * on TX it builds the same 16 bytes itself
 * (AppleWLANDataTxSubmissionQueueAWDL::dequeuePackets).
 *
 * TX: the descriptor is the station's. Nothing in it names the interface
 * or the peer: a TX transfer ring is bound to both when it is opened. Its
 * client data is the IO80211FlowQueue hash {interface, access category,
 * destination MAC}, sent as {0, hardware index, TID of the AC, AC, MAC}.
 * The multicast ring of AWDL is {0, 1, 6, 3, ff:ff:ff:ff:ff:ff}; a peer's
 * ring carries the peer's MAC. Both complete into AWDL's own TX completion
 * ring, whose client data is {0, 1, 0, ...}.
 */
#ifndef _CENTAURI_AWDL_H
#define _CENTAURI_AWDL_H

#include <linux/etherdevice.h>
#include <linux/ieee80211.h>
#include <linux/if_ether.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/unaligned.h>

#define AWDL_HW_INDEX 1

/* Data RX completion: the interface the frame belongs to. */
static inline unsigned int awdl_completion_ifidx(u32 footer)
{
	return (footer >> 8) & 7;
}

/*
 * AWDL's framing is 16 bytes longer than Ethernet's: the payload starts at
 * AWDL_FRAME_HLEN (addresses, length, LLC/SNAP, AWDL header, EtherType).
 */
#define AWDL_LLC_HLEN 16
#define AWDL_FRAME_HLEN (ETH_HLEN + AWDL_LLC_HLEN)
static const u8 awdl_llc_snap[8] = { 0xaa, 0xaa, 0x03, 0x00, 0x17, 0xf2,
				     0x08, 0x00 };
static const u8 rfc1042_llc_snap[6] = { 0xaa, 0xaa, 0x03, 0x00, 0x00, 0x00 };

/*
 * How many bytes after the addresses a received frame of @len bytes carries
 * before its EtherType: 16 for AWDL's framing, 8 for plain RFC 1042 SNAP,
 * 0 for an Ethernet frame, or -1 for neither.
 */
static inline int awdl_rx_strip(const u8 *frame, unsigned int len)
{
	u16 type;

	if (len < ETH_HLEN)
		return -1;
	type = get_unaligned_be16(frame + 2 * ETH_ALEN);
	if (type >= ETH_P_802_3_MIN)
		return 0;
	if (len >= AWDL_FRAME_HLEN &&
	    !memcmp(frame + ETH_HLEN, awdl_llc_snap, sizeof(awdl_llc_snap)) &&
	    frame[ETH_HLEN + 8] == 0x03 && frame[ETH_HLEN + 9] == 0x04)
		return AWDL_LLC_HLEN;
	if (len >= ETH_HLEN + 8 + 2 &&
	    !memcmp(frame + ETH_HLEN, rfc1042_llc_snap,
		    sizeof(rfc1042_llc_snap)))
		return 8;
	return -1;
}

/*
 * The 30 bytes macOS puts in front of an Ethernet frame's payload on AWDL:
 * the addresses, the 802.3 length (what follows it), the LLC/SNAP, the AWDL
 * data header with a 12-bit sequence, and the frame's own EtherType.
 * @eth is the Ethernet frame of @eth_len bytes.
 */
static inline void awdl_tx_header(u8 *out, const u8 *eth, unsigned int eth_len,
				  u16 sequence)
{
	memcpy(out, eth, 2 * ETH_ALEN);
	put_unaligned_be16(eth_len + AWDL_LLC_HLEN - ETH_HLEN,
			   out + 2 * ETH_ALEN);
	memcpy(out + ETH_HLEN, awdl_llc_snap, sizeof(awdl_llc_snap));
	out[ETH_HLEN + 8] = 0x03;
	out[ETH_HLEN + 9] = 0x04;
	put_unaligned_le16(sequence & 0xfff, out + ETH_HLEN + 10);
	put_unaligned_le16(0, out + ETH_HLEN + 12);
	memcpy(out + ETH_HLEN + 14, eth + 2 * ETH_ALEN, 2);
}

/*
 * The 10-byte client data of a ring-open message: {0, hardware index, TID,
 * AC, MAC}. macOS: AirshipDataTxTransferRing::initWithOptions builds it
 * from the flow queue hash; the TID is ringTypeMap[AC] = {0, 2, 4, 6}.
 */
static inline void awdl_ring_client(u8 *client, unsigned int ac, const u8 *mac)
{
	static const u8 tid[4] = { 0, 2, 4, 6 };

	client[0] = 0;
	client[1] = AWDL_HW_INDEX;
	client[2] = tid[ac & 3];
	client[3] = ac & 3;
	if (mac)
		memcpy(client + 4, mac, ETH_ALEN);
	else
		memset(client + 4, 0, ETH_ALEN);
}

/*
 * The firmware's TX status, byte 12 of a data TX completion entry (the
 * entry's +12 word starts the completion descriptor macOS keeps:
 * AirshipDataPacket::getTxCompletionDescriptor(), status at its byte 0).
 * mapFwTxStatusToHostTxStatus() (WLANACIAdapter, table at 0x180a29328)
 * turns it into the host status; IO80211's stringFromTxStatus() names the
 * error that goes with it. 0, 1 and 0x83 are success.
 */
static inline bool fw_tx_status_ok(u8 status)
{
	return status == 0 || status == 1 || status == 0x83;
}

static inline const char *fw_tx_status_name(u8 status)
{
	switch (status) {
	case 0x00:
	case 0x01:
	case 0x83:
		return "ok";
	case 0x02:
	case 0x43:
	case 0x84:
		return "no-ack";
	case 0x44:
		return "max-retries";
	case 0x45:
	case 0x46:
	case 0x85:
		return "expired";
	case 0x03:
	case 0x42:
	case 0x86:
		return "dropped";
	default:
		return "unknown";
	}
}

/* ACI commands and events on interface 1 (group 5 = AWDL). */
#define AWDL_CMD_OPEN_LINK 0x50000
#define AWDL_CMD_CLOSE_LINK 0x50001
#define AWDL_EVENT_AW 0x8000001c	   /* AciEventAvailabilityWindow */
#define AWDL_EVENT_LINK_OP 0x8000002b /* AciEvenAwdlLinkOpComplete */

/*
 * AciEventAvailabilityWindow, 26 bytes (ACIEventAdapterAWDL::processEvent):
 * le32 firmware time, u8 kind (0, 1, 2), le16 AW sequence, u8 channel,
 * the master's MAC, the sync tree's MAC, le16 -500 when a channel spec
 * follows, le16, le16 channel spec.
 */
#define AWDL_AW_SIZE 26
#define AWDL_AW_KIND 4
#define AWDL_AW_SEQUENCE 5
#define AWDL_AW_CHANNEL 7
#define AWDL_AW_MASTER 8
#define AWDL_AW_SYNC 14

/*
 * AciEvenAwdlLinkOpComplete: the peer's MAC, then the link operation (0,
 * 1, 2: macOS maps them to 1, 3, 6). The status is the ACI header's (0x0e).
 * There is no handle: macOS logs "handle [0]" for every one.
 */
#define AWDL_LINK_OP_SIZE 7

/*
 * AwdlOpenLink (ACIAwdlAdapter::setPEER_CACHE_CONTROL, add): a fixed part of
 * 72 bytes, then TLVs.
 *   0  the peer's MAC
 *   6  its channel sequence, as the air TLV 18 has it: count - 1, a flag
 *      (1: each entry is le16 channel | operating class << 8; 0: one byte
 *      per channel), duplicate count, step count, le16 fill channel
 *  12  up to 16 entries (32 bytes)
 *  44  the peer's HT capabilities element (28 bytes, 802.11 form)
 * TLV 0xff11 (14): its VHT capabilities element (the air TLV 0x11, an
 * 802.11 element container); 0xff0c (47): data path state, which macOS
 * sends for a peer with HE ("heCapable", +0x3c of the request) as a
 * constant: an uninitialized struct (0xaa fill) with one field set, value
 * bytes 27-28 = 00 01 (wlanaci 0x180a18b24). Left out unless asked for.
 */
#define AWDL_LINK_FIXED 72
#define AWDL_LINK_SEQUENCE 6
#define AWDL_LINK_CHANNELS 12
#define AWDL_LINK_HT 44
#define AWDL_LINK_DPS_SIZE 47
#define AWDL_LINK_MAX (AWDL_LINK_FIXED + 4 + 14 + 4 + AWDL_LINK_DPS_SIZE)
#define AWDL_TLV_IE_CONTAINER 0xff11
#define AWDL_TLV_DATA_PATH_STATE 0xff0c

/*
 * Air TLVs of an AWDL action frame (category 127, OUI 00:17:f2, type 8),
 * after AWDL_AIR_HDR bytes (category .. target TX time): u8 type, le16
 * length. 7: enhanced data rate capabilities {le16, le16 HT capabilities,
 * A-MPDU parameters, RX MCS, le16}; 0x11: an 802.11 element container (the
 * VHT capabilities element); 0x12: the channel sequence.
 */
#define AWDL_AIR_SYNC 0x04
#define AWDL_AIR_ELECTION 0x05
#define AWDL_AIR_ELECTION_V2 0x18
#define AWDL_AIR_EDR 0x07
#define AWDL_AIR_IE_CONTAINER 0x11
#define AWDL_AIR_SEQUENCE 0x12
#define AWDL_AIR_HDR 16
#define AWDL_EDR_SIZE 8
#define AWDL_VHT_IE_SIZE 14
#define AWDL_SEQUENCE_MAX (6 + 16 * 2)

/*
 * Build an AwdlOpenLink payload for @mac into @out (AWDL_LINK_MAX bytes) from
 * what the peer's own frames carry: the value of its channel sequence TLV
 * (@seq, @seq_len), of its enhanced data rate TLV (@edr, AWDL_EDR_SIZE
 * bytes, or NULL) and its VHT capabilities element (@vht, 14 bytes, or
 * NULL). With no sequence the peer is assumed on channel 6 in every slot;
 * with no EDR TLV, a one-stream HT20 element. Returns the payload's length.
 */
static inline size_t awdl_link_payload(u8 *out, const u8 *mac, const u8 *seq,
				       size_t seq_len, const u8 *edr,
				       const u8 *vht)
{
	u8 *ht = out + AWDL_LINK_HT;
	size_t size = AWDL_LINK_FIXED;
	unsigned int i, count = 16;

	memset(out, 0, AWDL_LINK_MAX);
	ether_addr_copy(out, mac);
	if (seq && seq_len >= 6 && seq[0] < 16) {
		bool wide = seq[1] == 1 || seq[1] == 3;

		count = seq[0] + 1;
		if (seq_len < 6 + count * (wide ? 2 : 1))
			count = (seq_len - 6) / (wide ? 2 : 1);
		out[AWDL_LINK_SEQUENCE] = count ? count - 1 : 0;
		out[AWDL_LINK_SEQUENCE + 1] = seq[1] == 3;
		out[AWDL_LINK_SEQUENCE + 2] = seq[2];
		out[AWDL_LINK_SEQUENCE + 3] = seq[3];
		memcpy(out + AWDL_LINK_SEQUENCE + 4, seq + 4, 2);
		for (i = 0; i < count; i++) {
			if (seq[1] == 3)
				memcpy(out + AWDL_LINK_CHANNELS + 2 * i,
				       seq + 6 + 2 * i, 2);
			else if (seq[1] == 1)
				/* {flags, channel}: the channel only */
				out[AWDL_LINK_CHANNELS + i] = seq[6 + 2 * i + 1];
			else
				out[AWDL_LINK_CHANNELS + i] = seq[6 + i];
		}
	} else {
		/* 16 slots of channel 6, operating class 81 */
		out[AWDL_LINK_SEQUENCE] = count - 1;
		out[AWDL_LINK_SEQUENCE + 1] = 1;
		out[AWDL_LINK_SEQUENCE + 3] = 3;
		put_unaligned_le16(0xffff, out + AWDL_LINK_SEQUENCE + 4);
		for (i = 0; i < count; i++)
			put_unaligned_le16(6 | 81 << 8,
					   out + AWDL_LINK_CHANNELS + 2 * i);
	}
	ht[0] = WLAN_EID_HT_CAPABILITY;
	ht[1] = 26;
	if (edr) {
		memcpy(ht + 2, edr + 2, 2);	/* HT capabilities info */
		ht[4] = edr[4];			/* A-MPDU parameters */
		ht[5] = edr[5];			/* RX MCS 0-7 */
	} else {
		put_unaligned_le16(0x012c, ht + 2);
		ht[4] = 0x17;
		ht[5] = 0xff;
	}
	if (vht) {
		put_unaligned_le16(AWDL_TLV_IE_CONTAINER, out + size);
		put_unaligned_le16(AWDL_VHT_IE_SIZE, out + size + 2);
		memcpy(out + size + 4, vht, AWDL_VHT_IE_SIZE);
		size += 4 + AWDL_VHT_IE_SIZE;
	}
	return size;
}

/*
 * Host election (macOS 27.3). The N1 does not elect a master by itself the
 * way macOS runs it: IO80211AWDLPeerManager::runElection() picks a parent
 * among the peers on the host, and programChipWithNewMaster() hands it to
 * the firmware with two SetInterfaceConfiguration (0xc) commands on
 * interface 1, each one or two TLVs {le16 tag, le16 length, value}:
 *  1. setAWDL_AWDL_ADVERTISERS: TLV 0xfe00 (AdditionalElectionParameters,
 *     43 bytes) with the parent's timing (below);
 *  2. setAWDL_ELECTION_PARAMS: TLV 0xff05 (19 bytes, the air election TLV)
 *     and 0xfe00 again.
 * (Its op-mode ioctl in between is not implemented by AppleWLANPrime.)
 *
 * 0xfe00 starts from the firmware's default (GetSystemCaps) and gets
 * (ACIAwdlAdapter::setAWDL_AWDL_ADVERTISERS, setAWDL_ELECTION_PARAMS):
 *   8  1 (host election), 9  2,
 *  10  the parent's MAC, 16  1,
 *  17  le32 the firmware time (radiotap TSFT, low 32 bits) at which the
 *      parent's action frame arrived (IO80211AWDLPeer::actionFrameReport:
 *      apple80211_act_frm_hdr +0x30, from timestampFromRadioTapHeader),
 *  21  le32 its TX delay: PHY TX time - target TX time of that frame,
 *  25  le16 its sync TX counter, 27 le16 AW period, 29 le16 AW length
 *      (common), 31 its presence mode, 32 le16 its AW sequence number,
 *      all from its sync parameters TLV (parseAwdlSyncParamsTlv).
 * 0xff05: flags, le16 id, distance to the master (the parent's + 1), a
 * byte left as it was, the master's MAC, le32 master metric, le32 self
 * metric (macOS's default 65: setElectionMetricsToDefault).
 */
#define AWDL_TLV_ELECTION 0xff05
#define AWDL_TLV_ELECTION_EXTRA 0xfe00
#define AWDL_ELECTION_SIZE 19
#define AWDL_ELECTION_EXTRA_SIZE 43
#define AWDL_CMD_SET_CONFIG 0xc

/* Sync parameters (air TLV 4), offsets in its value (OWL, IO80211) */
#define AWDL_SYNC_TX_COUNTER 1
#define AWDL_SYNC_AW_PERIOD 5
#define AWDL_SYNC_AW_LENGTH 13
#define AWDL_SYNC_MASTER 21
#define AWDL_SYNC_PRESENCE 27
#define AWDL_SYNC_AW_SEQUENCE 29
#define AWDL_SYNC_MIN 31
/* Election parameters (air TLV 5): distance 3, master 5, metrics 11, 15 */
#define AWDL_ELECT_MIN 19
/*
 * Election parameters v2 (air TLV 0x18): master 0, sync 6, le32 master
 * counter 12, distance 16, master metric 20, self metric 24 (OWL; IO80211's
 * setElectionParamsToPeer reads the same offsets + 3 for the TLV header).
 */
#define AWDL_ELECT2_MIN 28

/* What the host election needs from a peer's last action frame */
struct awdl_sync_info {
	u8 master[ETH_ALEN];	/* its tree's master (root) */
	u32 master_metric;
	u8 distance;		/* its hops to the master */
	u8 election;		/* 0: none, else the TLV's version (1, 2) */
	u32 tsf;		/* firmware time of the frame */
	u32 tx_delay;
	u16 tx_counter, aw_period, aw_length, aw_sequence;
	u8 presence;
};

/*
 * Fill @info from an AWDL action frame's TLV (@type, @v, @len). Returns
 * true for the sync parameters.
 */
static inline bool awdl_sync_tlv(struct awdl_sync_info *info, u8 type,
				 const u8 *v, u16 len)
{
	switch (type) {
	case AWDL_AIR_SYNC:
		if (len < AWDL_SYNC_MIN)
			return false;
		info->tx_counter = get_unaligned_le16(v + AWDL_SYNC_TX_COUNTER);
		info->aw_period = get_unaligned_le16(v + AWDL_SYNC_AW_PERIOD);
		info->aw_length = get_unaligned_le16(v + AWDL_SYNC_AW_LENGTH);
		info->presence = v[AWDL_SYNC_PRESENCE];
		info->aw_sequence = get_unaligned_le16(v + AWDL_SYNC_AW_SEQUENCE);
		if (!info->election)
			memcpy(info->master, v + AWDL_SYNC_MASTER, ETH_ALEN);
		return true;
	case AWDL_AIR_ELECTION_V2:
		if (len < AWDL_ELECT2_MIN)
			return false;
		memcpy(info->master, v, ETH_ALEN);
		info->distance = min_t(u32, get_unaligned_le32(v + 16), 254);
		info->master_metric = get_unaligned_le32(v + 20);
		info->election = 2;
		return false;
	case AWDL_AIR_ELECTION:
		/* v2 wins when a frame has both */
		if (len < AWDL_ELECT_MIN || info->election == 2)
			return false;
		memcpy(info->master, v + 5, ETH_ALEN);
		info->distance = min_t(u8, v[3], 254);
		info->master_metric = get_unaligned_le32(v + 11);
		info->election = 1;
		return false;
	}
	return false;
}

/*
 * Append macOS's 0xff0c TLV to an AwdlOpenLink payload of @size bytes;
 * returns the new size.
 */
static inline size_t awdl_link_add_dps(u8 *out, size_t size)
{
	put_unaligned_le16(AWDL_TLV_DATA_PATH_STATE, out + size);
	put_unaligned_le16(AWDL_LINK_DPS_SIZE, out + size + 2);
	memset(out + size + 4, 0xaa, AWDL_LINK_DPS_SIZE);
	out[size + 4 + 27] = 0x00;
	out[size + 4 + 28] = 0x01;
	return size + 4 + AWDL_LINK_DPS_SIZE;
}

/* 0xfe00's value for following @parent (see above) */
static inline void awdl_election_extra(u8 *out, const u8 *parent,
				       const struct awdl_sync_info *p)
{
	out[8] = 1;
	out[9] = 2;
	memcpy(out + 10, parent, ETH_ALEN);
	out[16] = 1;
	put_unaligned_le32(p->tsf, out + 17);
	/* macOS: a u16 (advert +4) stored as a u32 */
	put_unaligned_le32(p->tx_delay & 0xffff, out + 21);
	put_unaligned_le16(p->tx_counter, out + 25);
	put_unaligned_le16(p->aw_period, out + 27);
	put_unaligned_le16(p->aw_length, out + 29);
	out[31] = p->presence;
	put_unaligned_le16(p->aw_sequence, out + 32);
}

/* 0xff05's value: in @parent's tree, @self_metric our own */
static inline void awdl_election(u8 *out, const struct awdl_sync_info *p,
				 u32 self_metric)
{
	memset(out, 0, AWDL_ELECTION_SIZE);
	out[3] = p->distance + 1;
	memcpy(out + 5, p->master, ETH_ALEN);
	put_unaligned_le32(p->master_metric, out + 11);
	put_unaligned_le32(self_metric, out + 15);
}

#endif
