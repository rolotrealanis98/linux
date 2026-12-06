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
 * fills with a constant (left out here).
 */
#define AWDL_LINK_FIXED 72
#define AWDL_LINK_SEQUENCE 6
#define AWDL_LINK_CHANNELS 12
#define AWDL_LINK_HT 44
#define AWDL_LINK_MAX (AWDL_LINK_FIXED + 4 + 14)
#define AWDL_TLV_IE_CONTAINER 0xff11

/*
 * Air TLVs of an AWDL action frame (category 127, OUI 00:17:f2, type 8),
 * after AWDL_AIR_HDR bytes (category .. target TX time): u8 type, le16
 * length. 7: enhanced data rate capabilities {le16, le16 HT capabilities,
 * A-MPDU parameters, RX MCS, le16}; 0x11: an 802.11 element container (the
 * VHT capabilities element); 0x12: the channel sequence.
 */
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

#endif
