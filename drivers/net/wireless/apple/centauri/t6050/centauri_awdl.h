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

/*
 * AciStartInterface on interface 1, as the probe that worked with Apple
 * peers built it (airdrop-13: aci-probe.py start --full --seq default
 * --metric 65, then template --psf minht --mif minht), which is macOS's
 * startAwdlInterface on a fresh start plus our own channel sequence: the
 * prefix 02 06 00 00 00, then {le16 tag, le16 length, value} for
 *   0xfe08 GeneralConfig (3), 0xff05 election (19; self metric at 15),
 *   0xfe00 (43), 0xfe01 (20): the firmware's defaults (its GetSystemCaps
 *       reply on interface 1, values cut back to macOS's lengths);
 *   0xfe02, 0xfe03: the air TLVs the firmware adds to our PSF and MIF;
 *   0xff04: 71 bytes from the start of the default's value, whatever
 *       follows it in the reply included (getAwdlDefaultValuesFromDevice
 *       copies 0x47 bytes), its channel sequence (value offset 33) set to
 *       ff12's channels (awdl_sync_sequence());
 *   0xff12: the channel sequence (38 bytes, awdl_sequence()), sent
 *       explicitly: without it a peer ACKs nothing we send (airdrop-11
 *       arm u3).
 */
#define AWDL_START_PREFIX_LEN 5
#define AWDL_TLV_GENERAL 0xfe08
#define AWDL_TLV_MIF_SYNC 0xfe01
#define AWDL_TLV_PSF_EXTRA 0xfe02
#define AWDL_TLV_MIF_EXTRA 0xfe03
#define AWDL_TLV_SYNC 0xff04
#define AWDL_TLV_SEQUENCE 0xff12
#define AWDL_SYNC_COPY 71
#define AWDL_SEQUENCE_SIZE 38

/*
 * AWDL channel sequences (airdrop-19): 16 slots, one availability window
 * (16 TU) each, counted from the tree's AW sequence. A slot is a channel
 * or 0, idle: the radio serves the station then.
 *
 * The firmware's default is channel 6 in all 16 slots: the 2.4 GHz radio
 * only, which leaves the station's 5/6 GHz radio alone but holds AWDL data
 * to ~0.6 MB/s (20 MHz, and an Apple peer is on 6 in only 2 slots of 16).
 * Apple peers (macOS 27.3, iOS) advertise 6 in slots 0 and 8 and 149 at
 * 80 MHz (operating class 128) in 2 and 10, idle elsewhere (IO80211's
 * "Low Power" state); a Mac sending or receiving a large file moves to
 * 149 in 11 slots (IO80211's "Data + Infra Idle" template: 149 x6,
 * infrastructure x2, 6, 149 x5, infrastructure x2) for as long as it has
 * data for the peer. A Mac uses 149 for data only when the peer's
 * sequence has 149 in some slot
 * (IO80211AWDLPeer::calculateHighestAllowedChannel); a peer on 6 only
 * pins it to 6.
 *
 * AWDL_SEQ_IDLE and AWDL_SEQ_BUSY are those two schedules as macOS builds
 * them on this chip when the station cannot share its channel (6 GHz):
 * idle where the template has the infrastructure channel. Idle slots go
 * to the station; 2.4 GHz and 5 GHz slots run on different radios
 * (LMACs), and the TX CPU moves a peer's queues between them at each
 * change: with channel 6 in the idle slots (4 such changes a cycle, as
 * the Studio's Broadcom part advertises) the N1 TX CPU asserted once
 * under load (hwtdq_mgr.c-767 hwtdq_mgr_set_owner_lmac_for_hwtdq_type,
 * airdrop-19); macOS's busy pattern has 2. With 149 in all 16 slots a
 * 6 GHz station lost its AP's beacons and disconnected within 10 s; with
 * AWDL_SEQ_BUSY it keeps up (RTT ~130 ms while data moves).
 * Measured to a Mac Studio over TCP (MB/s, Mac -> us / us -> Mac): default
 * 0.64 / 0.76, idle 5-9, busy 40-51 / 27-33.
 * 149 stands for the 5 GHz AWDL channel: 149, or 44 where 149 may not be
 * used (IO80211's selectChannelsToUseForAWDL), or none: the default then.
 */
enum {
	AWDL_SEQ_DEFAULT,	/* channel 6 only, as the firmware's default */
	AWDL_SEQ_IDLE,
	AWDL_SEQ_BUSY,
	AWDL_SEQ_FOLLOW,	/* a peer's, awdl_follow_slots() */
};
#define AWDL_SEQ_SLOTS 16
static const u8 awdl_seq_channels[AWDL_SEQ_FOLLOW][AWDL_SEQ_SLOTS] = {
	[AWDL_SEQ_DEFAULT] = { 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6 },
	[AWDL_SEQ_IDLE] = { 6, 0, 149, 0, 0, 0, 0, 0, 6, 0, 149, 0, 0, 0, 0, 0 },
	[AWDL_SEQ_BUSY] = { 149, 149, 149, 149, 149, 149, 0, 0, 6,
			    149, 149, 149, 149, 149, 0, 0 },
};

/*
 * 0xff12's value for @chan (AWDL_SEQ_SLOTS channels, 0 = idle): count - 1,
 * encoding 3 (channel, operating class), duplicate count 0, step count 3,
 * fill 0xffff, then the slots, as Apple peers send it: 2.4 GHz channels in
 * operating class 81 (20 MHz), 5 GHz ones in 128 (80 MHz).
 */
static inline void awdl_sequence(u8 *out, const u8 *chan)
{
	memset(out, 0, AWDL_SEQUENCE_SIZE);
	out[0] = AWDL_SEQ_SLOTS - 1;
	out[1] = 3;
	out[3] = 3;
	put_unaligned_le16(0xffff, out + 4);
	for (unsigned int i = 0; i < AWDL_SEQ_SLOTS; i++) {
		out[6 + 2 * i] = chan[i];
		out[7 + 2 * i] = !chan[i] ? 0 : chan[i] <= 14 ? 81 : 128;
	}
}

/* AWDL_SEQ_* @mode's slots into @out, with @ch5 (149 or 44) for 149 */
static inline void awdl_seq_slots(u8 *out, u8 mode, u8 ch5)
{
	for (unsigned int i = 0; i < AWDL_SEQ_SLOTS; i++)
		out[i] = awdl_seq_channels[mode][i] == 149 ? ch5 :
			 awdl_seq_channels[mode][i];
}

/*
 * Following a peer's channel sequence (airplay-21). When a macOS source
 * streams AirPlay to a sink in solo mode, it moves its AWDL schedule to the
 * channels it picked, in every slot ("RealTimeGroup", e.g. channel 6 x16
 * from a Mac Studio not on Wi-Fi), and the sink follows: a macOS sink
 * copies the sequence of the peer it plays for whenever that peer changes
 * it (IO80211AWDLPeer::updateAwdlChanSeq -> IO80211AWDLPeerManager::
 * followPeerChannelSequence, "P2P-Concur: AirPlay peer .. has changed its
 * channel sequence to .., so following"), slot by slot, a 6 GHz channel
 * it may not use becoming idle. Ours must also keep the N1 and the
 * station alive (airdrop-19):
 *   - only channel 6 and the 5 GHz AWDL channels the regulatory domain
 *     allows at 80 MHz (@ok, @n_ok: 149, 44); any other slot is idle;
 *   - at most AWDL_FOLLOW_5G_MAX slots on 5 GHz and no run of more than
 *     AWDL_FOLLOW_5G_RUN: with 149 in all 16 slots a 6 GHz station lost
 *     its beacons within 10 s; past either limit the slots of macOS's own
 *     wide schedule that leave the station its time (6, 7, 14, 15 idle,
 *     8 channel 6: AWDL_SEQ_BUSY) are put back. Channel 6 in every slot is
 *     fine: it runs on the 2.4 GHz radio and leaves the station's alone
 *     (the firmware's default sequence, RTT 2.4 ms);
 *   - few changes between 2.4 and 5 GHz a cycle: each one moves the
 *     peers' TX queues between the two radios, and 4 a cycle with 5 GHz
 *     in most slots halted the TX CPU once in 1.5 GB (airdrop-19). With
 *     more than AWDL_FOLLOW_BUSY slots on 5 GHz and more than 2 changes,
 *     one 2.4 GHz slot is kept (0 or 8, as macOS's wide schedule, or the
 *     first) and the others go idle; otherwise past AWDL_FOLLOW_SWITCHES
 *     (our own "Low Power" schedule has 4), the band with fewer slots goes
 *     idle, slot 0 apart;
 *   - slot 0 is never idle: an idle one gets channel 6 first, as macOS's
 *     convertAndSetChSeqIntoSyncParams puts the master channel there;
 *     the steps above never idle it, so every limit holds for the result.
 * @seq is the value of the peer's channel sequence TLV (air TLV 0x12):
 * count - 1, encoding (0: a channel per byte; 1: big-endian chanspecs,
 * the channel in the low byte; 3: {channel, operating class}), duplicate
 * count, step count, le16 fill, the slots. Only 16-slot sequences are
 * followed. Returns false when the peer's sequence cannot be read or has
 * no slot left in common with what we may run; @out (AWDL_SEQ_SLOTS) is
 * then undefined.
 */
#define AWDL_FOLLOW_5G_MAX 11
#define AWDL_FOLLOW_5G_RUN 6
#define AWDL_FOLLOW_SWITCHES 4
#define AWDL_FOLLOW_BUSY 4

static inline unsigned int awdl_seq_switches(const u8 *slots)
{
	unsigned int n = 0, i, prev = AWDL_SEQ_SLOTS;

	/* band changes between consecutive non-idle slots, round the cycle */
	for (i = 0; i < 2 * AWDL_SEQ_SLOTS; i++) {
		unsigned int s = i % AWDL_SEQ_SLOTS;

		if (!slots[s])
			continue;
		if (prev < AWDL_SEQ_SLOTS && i >= AWDL_SEQ_SLOTS &&
		    (slots[prev] > 14) != (slots[s] > 14))
			n++;
		prev = s;
	}
	return n;
}

static inline bool awdl_follow_slots(u8 *out, const u8 *seq, size_t len,
				     const u8 *ok, unsigned int n_ok)
{
	unsigned int i, five = 0, two = 0, run = 0, longest = 0, common = 0;
	u8 enc;

	if (len < 6 || seq[0] != AWDL_SEQ_SLOTS - 1)
		return false;
	enc = seq[1];
	if (len < 6 + AWDL_SEQ_SLOTS * (enc == 0 ? 1 : 2) ||
	    (enc != 0 && enc != 1 && enc != 3))
		return false;
	for (i = 0; i < AWDL_SEQ_SLOTS; i++) {
		u8 c = enc == 0 ? seq[6 + i] :
		       enc == 1 ? seq[6 + 2 * i + 1] : seq[6 + 2 * i];
		/* encoding 3: operating classes 131 and up are 6 GHz */
		bool allowed = c == 6 && (enc != 3 || seq[7 + 2 * i] < 131);

		for (unsigned int k = 0; k < n_ok && !allowed; k++)
			allowed = ok[k] && c == ok[k] &&
				  (enc != 3 || seq[7 + 2 * i] < 131);
		out[i] = allowed ? c : 0;
		common += allowed;
	}
	if (!common)
		return false;
	if (!out[0])
		out[0] = 6;
	for (i = 0; i < 2 * AWDL_SEQ_SLOTS; i++) {
		if (out[i % AWDL_SEQ_SLOTS] > 14)
			longest = max(longest, ++run);
		else
			run = 0;
	}
	for (i = 0; i < AWDL_SEQ_SLOTS; i++) {
		five += out[i] > 14;
		two += out[i] && out[i] <= 14;
	}
	if (five > AWDL_FOLLOW_5G_MAX || longest > AWDL_FOLLOW_5G_RUN) {
		static const u8 station[] = { 6, 7, 14, 15 };

		for (i = 0; i < ARRAY_SIZE(station); i++)
			out[station[i]] = 0;
		if (out[8] > 14)
			out[8] = 6;
		five = two = 0;
		for (i = 0; i < AWDL_SEQ_SLOTS; i++) {
			five += out[i] > 14;
			two += out[i] && out[i] <= 14;
		}
	}
	if (five > AWDL_FOLLOW_BUSY && awdl_seq_switches(out) > 2) {
		unsigned int keep = out[0] <= 14 ? 0 :
				    out[8] && out[8] <= 14 ? 8 : AWDL_SEQ_SLOTS;

		for (i = 0; i < AWDL_SEQ_SLOTS; i++) {
			if (!out[i] || out[i] > 14)
				continue;
			if (keep == AWDL_SEQ_SLOTS)
				keep = i;
			else if (i != keep)
				out[i] = 0;
		}
	} else if (awdl_seq_switches(out) > AWDL_FOLLOW_SWITCHES) {
		bool drop5 = five < two;

		for (i = 1; i < AWDL_SEQ_SLOTS; i++)
			if (out[i] && (out[i] > 14) == drop5)
				out[i] = 0;
	}
	return true;
}

/*
 * Put @chan into 0xff04's value @sync (AWDL_SYNC_COPY bytes) as its channel
 * sequence in encoding 0 (one channel per slot), the firmware's own form.
 * The firmware keeps this sequence apart from the one it runs (ff12's) and
 * checks, at the end of every AciStartInterface and
 * AciSetInterfaceConfiguration, that the two name the same primary channel
 * in each of its non-idle slots; a mismatch is an assert (UMAC 0x5312b8,
 * firmware halt). So ff12 never goes without a matching ff04, as macOS's
 * sendAWDLSynchronizationChannelSequence. The ff04 handler takes a sequence
 * only when its stored one has 16 slots and the new one is in encoding 0
 * or 1 (airdrop-6). Returns false when @sync is not in that form.
 */
static inline bool awdl_sync_sequence(u8 *sync, const u8 *chan)
{
	if (sync[33] != AWDL_SEQ_SLOTS - 1 || sync[34] > 1)
		return false;
	sync[34] = 0;
	sync[35] = 0;
	memcpy(sync + 39, chan, AWDL_SEQ_SLOTS);
	return true;
}

/*
 * The air TLVs for 0xfe02/0xfe03 (the probe's "minht" set): a macOS peer
 * caches us (and sends us unicast) only with HT or VHT capabilities
 * ("have HTorVHT:0"), and answers ND/IP only with the data path state:
 *   0x0c data path state, macOS's 47-byte legacy payload: le16 flags
 *        (AWDL_DPS_FLAGS, below), country (3), le16 social channel map (1 channel 6, 2 44,
 *        4 149: 5 with our sequences, 1 with the firmware's), the station's
 *        BSSID and le16 channel (0 on 6 GHz, as macOS), our AWDL address,
 *        le16 4, le32 unicast options 0, le16 extension flags 0x0925,
 *        le16 0, le32 master counter 0, three le32 0;
 *   0x07 HT capabilities (28): le16 0, the HT capabilities element body
 *        (0x006f, A-MPDU 0x1f, RX MCS 0-15);
 *   0x11 the VHT capabilities element in an 802.11 container (14);
 *   0x15 version: 0xa2 (macOS 27.3), device class 1.
 */
#define AWDL_TEMPLATE_SIZE (3 + 47 + 3 + 28 + 3 + 14 + 3 + 2)
/* Where the data path state's flags are in the template */
#define AWDL_TEMPLATE_DPS_FLAGS 3

/*
 * Data path state flags (IO80211AWDLPeerManager::fillLegacyDataPathPayload,
 * macOS 27.3; a peer reads them in
 * IO80211AWDLPeer::parseAwdlDataPathTLVAndTakeAction). Every macOS peer
 * starts from 0x8b03. An AirPlay sink (an Apple TV, a Mac with AirPlay
 * Receiver on; IO80211's "airplaySink" AWDL control from userspace) adds:
 *   0x0040 AirPlay sink (IO80211AWDLPeer::isAirplaySink);
 *   0x0080 follow channel sequence, only with 0x0040: "follow mine": a
 *          source that streams to this sink copies the sink's channel
 *          sequence (setAirPlayState -> followPeerChannelSequence, again at
 *          each change: updateAwdlChanSeq), and the sink keeps its own;
 *   0x0400 AirPlay solo mode (no usable infrastructure network): the
 *          source picks the channels itself (calculateDataChannelsFor-
 *          AirplaySolo) and runs them in every slot ("RealTimeGroup").
 * A source registers AirPlay traffic to a peer only if it has 0x0040 and
 * 0x0400 or 0x0080 (IO80211AWDLPeerManager::airplayToATVAllowed, else "Peer
 * .. is not an Apple TV" and the connect fails before any packet).
 */
#define AWDL_DPS_FLAGS 0x8b03
#define AWDL_DPS_AIRPLAY_SINK 0x0040
#define AWDL_DPS_FOLLOW_ME 0x0080
#define AWDL_DPS_AIRPLAY_SOLO 0x0400
static const u8 awdl_own_vht[AWDL_VHT_IE_SIZE] = {
	0xbf, 0x0c, 0x76, 0xf0, 0xb1, 0x13, 0xfa, 0xff, 0x00, 0x00, 0xfa, 0xff,
	0x00, 0x20 };

static inline u8 *awdl_air_tlv(u8 *out, u8 type, u16 length)
{
	out[0] = type;
	put_unaligned_le16(length, out + 1);
	return out + 3;
}

static inline size_t awdl_template(u8 *out, const u8 *own, const u8 *bssid,
				   u16 infra_channel, const u8 *country,
				   const u8 *vht, u16 social, u16 flags)
{
	u8 *v = out;

	memset(out, 0, AWDL_TEMPLATE_SIZE);
	v = awdl_air_tlv(v, 0x0c, 47);
	put_unaligned_le16(flags, v);
	v[2] = country[0];
	v[3] = country[1];
	put_unaligned_le16(social, v + 5);
	memcpy(v + 7, bssid, ETH_ALEN);
	put_unaligned_le16(infra_channel, v + 13);
	memcpy(v + 15, own, ETH_ALEN);
	put_unaligned_le16(4, v + 21);
	put_unaligned_le16(0x0925, v + 27);
	v += 47;
	v = awdl_air_tlv(v, 0x07, 28);
	put_unaligned_le16(0x006f, v + 2);
	v[4] = 0x1f;
	v[5] = 0xff;
	v[6] = 0xff;
	v += 28;
	v = awdl_air_tlv(v, 0x11, AWDL_VHT_IE_SIZE);
	memcpy(v, vht, AWDL_VHT_IE_SIZE);
	v += AWDL_VHT_IE_SIZE;
	v = awdl_air_tlv(v, 0x15, 2);
	v[0] = 0xa2;
	v[1] = 0x01;
	return v + 2 - out;
}

/*
 * Find TLV @tag in a GetSystemCaps reply (@caps, @size bytes, {le16 tag,
 * le16 length, value} back to back): the value's offset and length, or
 * -1. The first one wins.
 */
static inline int awdl_caps_find(const u8 *caps, size_t size, u16 tag,
				 u16 *length)
{
	size_t pos = 0;

	while (pos + 4 <= size) {
		u16 t = get_unaligned_le16(caps + pos);
		u16 n = get_unaligned_le16(caps + pos + 2);

		if (n > size - pos - 4)
			break;
		if (t == tag) {
			*length = n;
			return pos + 4;
		}
		pos += 4 + n;
	}
	return -1;
}

static inline u8 *awdl_put_tlv(u8 *out, u16 tag, const u8 *value, u16 length)
{
	put_unaligned_le16(tag, out);
	put_unaligned_le16(length, out + 2);
	memcpy(out + 4, value, length);
	return out + 4 + length;
}

#define AWDL_START_MAX                                                       \
	(AWDL_START_PREFIX_LEN + 4 + 3 + 4 + AWDL_ELECTION_SIZE + 4 +         \
	 AWDL_ELECTION_EXTRA_SIZE + 4 + 20 + 2 * (4 + AWDL_TEMPLATE_SIZE) + 4 + \
	 AWDL_SYNC_COPY + 4 + AWDL_SEQUENCE_SIZE)

/*
 * Build the start payload into @out (AWDL_START_MAX bytes) from the
 * firmware's defaults (@caps, @size), the template (@tpl, @tpl_len) and
 * the values of 0xff04 (@sync, AWDL_SYNC_COPY bytes) and 0xff12 (@seq,
 * AWDL_SEQUENCE_SIZE bytes). Returns its length, or 0 when the defaults
 * lack a TLV it needs.
 */
static inline size_t awdl_start_payload(u8 *out, const u8 *caps, size_t size,
					u32 self_metric, const u8 *tpl,
					size_t tpl_len, const u8 *sync,
					const u8 *seq)
{
	static const struct {
		u16 tag, length;
	} copy[] = {
		{ AWDL_TLV_GENERAL, 3 },
		{ AWDL_TLV_ELECTION, AWDL_ELECTION_SIZE },
		{ AWDL_TLV_ELECTION_EXTRA, AWDL_ELECTION_EXTRA_SIZE },
		{ AWDL_TLV_MIF_SYNC, 20 },
	};
	static const u8 prefix[AWDL_START_PREFIX_LEN] = { 0x02, 0x06 };
	u8 *p = out;
	u16 length;
	int at;

	memcpy(p, prefix, sizeof(prefix));
	p += sizeof(prefix);
	for (unsigned int i = 0; i < ARRAY_SIZE(copy); i++) {
		u8 value[AWDL_ELECTION_EXTRA_SIZE];

		at = awdl_caps_find(caps, size, copy[i].tag, &length);
		if (at < 0 || length < copy[i].length)
			return 0;
		memcpy(value, caps + at, copy[i].length);
		if (copy[i].tag == AWDL_TLV_ELECTION)
			put_unaligned_le32(self_metric, value + 15);
		p = awdl_put_tlv(p, copy[i].tag, value, copy[i].length);
	}
	p = awdl_put_tlv(p, AWDL_TLV_PSF_EXTRA, tpl, tpl_len);
	p = awdl_put_tlv(p, AWDL_TLV_MIF_EXTRA, tpl, tpl_len);
	p = awdl_put_tlv(p, AWDL_TLV_SYNC, sync, AWDL_SYNC_COPY);
	p = awdl_put_tlv(p, AWDL_TLV_SEQUENCE, seq, AWDL_SEQUENCE_SIZE);
	return p - out;
}

/*
 * The control API (generic netlink family "centauri_awdl", version 1; the
 * contract userspace codes against is
 * bench/airdrop/integration/KERNEL-API.md). Every command needs
 * CAP_NET_ADMIN.
 */
#define AWDL_GENL_NAME "centauri_awdl"
#define AWDL_GENL_VERSION 2
#define AWDL_GENL_MCGRP "events"
enum {
	AWDL_NL_CMD_UNSPEC,
	AWDL_NL_CMD_START,
	AWDL_NL_CMD_STOP,
	AWDL_NL_CMD_GET_STATE,
	AWDL_NL_CMD_GET_PEERS,
	AWDL_NL_CMD_EVENT,
	AWDL_NL_CMD_SET_ROLE,	/* v2 */
};
enum {
	AWDL_NL_ATTR_UNSPEC,
	AWDL_NL_ATTR_MAC,
	AWDL_NL_ATTR_IFINDEX,
	AWDL_NL_ATTR_IFNAME,
	AWDL_NL_ATTR_RUNNING,
	AWDL_NL_ATTR_REASON,
	AWDL_NL_ATTR_MASTER,
	AWDL_NL_ATTR_PARENT,
	AWDL_NL_ATTR_SYNCED,
	AWDL_NL_ATTR_CHANNEL,
	AWDL_NL_ATTR_RINGS_FREE,
	AWDL_NL_ATTR_PEERS,
	/* v2 */
	AWDL_NL_ATTR_AIRPLAY,
	AWDL_NL_ATTR_FOLLOW,
	AWDL_NL_ATTR_SEQUENCE,
	AWDL_NL_ATTR_DPS_FLAGS,
	__AWDL_NL_ATTR_MAX,
};
#define AWDL_NL_ATTR_MAX (__AWDL_NL_ATTR_MAX - 1)
enum {
	AWDL_NL_PEER_UNSPEC,
	AWDL_NL_PEER_MAC,
	AWDL_NL_PEER_AGE_MS,
	AWDL_NL_PEER_RSSI,
	AWDL_NL_PEER_FRAMES,
	AWDL_NL_PEER_MASTER,
	AWDL_NL_PEER_DISTANCE,
	AWDL_NL_PEER_LINK,
};
/* AWDL_NL_ATTR_REASON: why AWDL stopped (or started) */
enum {
	AWDL_REASON_REQUEST,
	AWDL_REASON_WLAN_DOWN,
	AWDL_REASON_SUSPEND,
	AWDL_REASON_RESTART,
	AWDL_REASON_RECONFIGURE,
};

#endif
