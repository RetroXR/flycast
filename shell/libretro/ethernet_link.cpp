/*
	Copyright 2026 RetroXR

	This file is part of Flycast.

    Flycast is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 2 of the License, or
    (at your option) any later version.

    Flycast is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with Flycast.  If not, see <https://www.gnu.org/licenses/>.
 */
// The Broadband Adapter's Ethernet port, cabled to other consoles the frontend
// is running, through the bus the frontend hosts (LinkInterface.h).
//
// The far end is a hub. Every frame this adapter sends goes to every other
// console on the cable, and every frame they send arrives here; the RTL8139's
// own address filter keeps what is meant for it. The wire is the one the
// GameCube's and PlayStation 2's adapters and the Xbox speak ("ethernet": one
// message is one Ethernet II frame from the destination MAC on, no preamble,
// no FCS), so a Dreamcast can share a hub with them and ignore their traffic.
//
// What the bus adds over a socket is a clock. A frame is stamped with the
// SH-4 cycle it lands at and handed to the chip when this console reaches that
// cycle, on the emulation thread, from an SH-4 scheduler event -- so what a
// game hears depends on emulated time alone. The pacing is the GameCube
// adapter's (Dolphin's LinkBBA.cpp) and the PS2's before it: a console
// promises the others not to send anything that lands within the next
// millisecond, may run only as far as every other console has promised, and
// meets the cable twice per promise so consoles a little apart run together
// instead of taking turns.
//
// DHCP is answered inside the console, as a router on the cable would, with an
// address that is this console's alone: 10.x.y.z/8, x.y.z the tail of its MAC.
// No request goes on the cable, so no two consoles ever answer each other. The
// router it names (10.0.0.1, gateway and DNS) lives inside the console too and
// has no uplink: it answers ARP for itself, says "no such name" to every DNS
// question and refuses TCP. Without it a game sits for ever asking who has its
// gateway (Quake III: "Configuring...", 2026-12-08).
//
// Diagnostics, by environment: FLYCAST_ETH_DIAG (how often the console met the
// cable and how long it waited), FLYCAST_ETH_LOG (one decoded line a frame),
// FLYCAST_ETH_AHEAD_US (the promise), FLYCAST_ETH_DNS_ROUTER (every name is
// the router: what a game does past its master server lookup).
#include "ethernet_link.h"
#include "LinkInterface.h"
#include "network/netservice.h"
#include "hw/bba/bba.h"
#include "hw/sh4/sh4_sched.h"
#include "log/Log.h"

#include <algorithm>
#include <chrono>
#include <atomic>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <mutex>
#include <random>
#include <vector>

namespace net::link
{

// Named the same in every core that speaks it.
constexpr const char PROTOCOL[] = "ethernet";
// Ports 0-3 are the controller sockets, as on a GameCube, whose adapter is 4 too.
constexpr unsigned PORT = 4;
constexpr u64 CLOCK_RATE = SH4_MAIN_CLOCK;

// The longest frame a hub passes on, a tagged one included, and the shortest
// the wire pads every frame to.
constexpr size_t FRAME_MAX = 1518;
constexpr size_t FRAME_MIN = 60;
// Frames received and not yet due. Past this the rest wait on the bus, which
// keeps them in order: back-pressure, not loss.
constexpr size_t RX_QUEUE = 512;

// Set by the libretro shell: the interface for as long as a game is loaded.
static std::mutex ifaceMutex;
static retro_link_interface iface;
static bool haveIface;

static u8 mac[6];
static bool haveMac;

void setInterface(const retro_link_interface *link)
{
	std::lock_guard<std::mutex> _(ifaceMutex);
	haveIface = link != nullptr;
	if (link != nullptr)
		iface = *link;
}

const u8 *consoleMac()
{
	if (!haveMac)
	{
		// SEGA's OUI and three random bytes, made per run: every console in a
		// frontend reads the same settings, and two with one MAC cannot talk.
		// The first of the three is also the second byte of this console's IP,
		// so it is never 0 or 255.
		std::random_device rd;
		mac[0] = 0x00;
		mac[1] = 0xd0;
		mac[2] = 0xf1;
		mac[3] = (u8)(1 + rd() % 254);
		mac[4] = (u8)rd();
		mac[5] = (u8)rd();
		haveMac = true;
	}
	return mac;
}

namespace
{

// The router DHCP names: the gateway and DNS server of every console's lease.
// It lives inside each console, as its DHCP server does, and never on the
// cable: nothing behind the hub reaches the Internet, so it answers what a
// router with no uplink would (its own address, and "no such name").
const u8 ROUTER_IP[4] { 10, 0, 0, 1 };
const u8 ROUTER_MAC[6] { 0x00, 0xd0, 0xf1, 0xff, 0xff, 0xfe };

// FLYCAST_ETH_LOG: one line per frame, decoded as far as it says something
// (ARP, IPv4 protocol and ports, a DNS query's name), at most LOG_FRAMES lines
constexpr int LOG_FRAMES = 400;
static int framesLogged;
static bool frameLog;

static void logFrame(const char *dir, const u8 *f, size_t len)
{
	if (!frameLog || framesLogged >= LOG_FRAMES || len < 14)
		return;
	framesLogged++;
	char text[256];
	int n = snprintf(text, sizeof(text), "%02x:%02x:%02x:%02x:%02x:%02x > %02x:%02x:%02x:%02x:%02x:%02x len %d",
			f[6], f[7], f[8], f[9], f[10], f[11], f[0], f[1], f[2], f[3], f[4], f[5], (int)len);
	const u16 type = (u16)(f[12] << 8 | f[13]);
	const u8 *p = f + 14;
	if (type == 0x0806 && len >= 42)
	{
		if (p[7] == 1)
			snprintf(text + n, sizeof(text) - n, " ARP who-has %d.%d.%d.%d tell %d.%d.%d.%d",
					p[24], p[25], p[26], p[27], p[14], p[15], p[16], p[17]);
		else
			snprintf(text + n, sizeof(text) - n, " ARP %d.%d.%d.%d is-at %02x:%02x:%02x:%02x:%02x:%02x",
					p[14], p[15], p[16], p[17], p[8], p[9], p[10], p[11], p[12], p[13]);
	}
	else if (type == 0x0800 && len >= 34)
	{
		const u32 ihl = (p[0] & 0xf) * 4;
		int m = snprintf(text + n, sizeof(text) - n, " IP %d.%d.%d.%d > %d.%d.%d.%d proto %d",
				p[12], p[13], p[14], p[15], p[16], p[17], p[18], p[19], p[9]);
		if ((p[9] == 17 || p[9] == 6) && len >= 14 + ihl + 4)
		{
			const u8 *t = p + ihl;
			const int sport = t[0] << 8 | t[1], dport = t[2] << 8 | t[3];
			int k = snprintf(text + n + m, sizeof(text) - n - m, " %d > %d", sport, dport);
			// A DNS question's name
			if (p[9] == 17 && (dport == 53 || sport == 53) && len >= 14 + ihl + 8 + 13)
			{
				char name[96];
				size_t o = 14 + ihl + 8 + 12, w = 0;
				while (o < len && f[o] != 0 && w + f[o] + 1 < sizeof(name))
				{
					size_t l = f[o++];
					for (size_t i = 0; i < l && o < len; i++)
						name[w++] = (char)f[o++];
					name[w++] = '.';
				}
				name[w] = 0;
				snprintf(text + n + m + k, sizeof(text) - n - m - k, " DNS %s", name);
			}
		}
	}
	else
		snprintf(text + n, sizeof(text) - n, " type %04x", type);
	WARN_LOG(NETWORK, "[Ethernet] %s %s", dir, text);
}

struct Frame
{
	u64 tick;
	std::vector<u8> data;
};

class LinkService final : public modbba::Service
{
public:
	~LinkService() override {
		term();
	}

	bool start() override;
	void stop() override;
	void term() override;
	void stateLoaded() override;

	// No modem behind a Broadband Adapter
	void writeModem(u8 b) override {}
	int readModem() override { return -1; }
	int modemAvailable() override { return 0; }

	void receiveEthFrame(const u8 *frame, u32 size) override;

	int tick();
	void detachFromShell();

private:
	u64 now();
	void rendezvous(u64 now);
	void drain();
	void deliver(u64 now);
	void insert(Frame&& f);
	void arm();
	bool answerDhcp(const u8 *frame, u32 size);
	bool answerRouter(const u8 *frame, u32 size);
	void reply(std::vector<u8>&& frame);

	// The handle, valid while attached. Detached from the shell's thread at
	// unload (which also returns an emulation thread parked in advance), so
	// read through the atomic.
	std::atomic<retro_link_port_t *> handle { nullptr };
	retro_link_interface link {};
	int schedId = -1;

	u64 ahead = 0;
	u64 grain = 0;
	u64 grainAlone = 0;
	u64 gap = 0;
	u64 safe = 0;
	u64 nextRv = 0;
	u64 lastStamp = 0;
	u64 virt = 0;
	u64 lastRaw = 0;
	bool haveRaw = false;
	unsigned peers = 0;
	std::deque<Frame> rx;
	u64 sent = 0;
	u64 received = 0;

	// FLYCAST_ETH_DIAG: how often this console met the cable and how long it
	// waited there, every couple of seconds of wall time
	bool diag = false;
	std::chrono::steady_clock::time_point diagSince;
	u64 diagMeets = 0;
	u64 diagStart = 0;
	double diagWaitMs = 0;
	double diagMaxMs = 0;
};

LinkService *service;

int tickCallback(int tag, int cycles, int jitter, void *arg)
{
	return static_cast<LinkService *>(arg)->tick();
}

bool LinkService::start()
{
	if (handle.load() != nullptr)
		return true;

	retro_link_port_t *h = nullptr;
	{
		std::lock_guard<std::mutex> _(ifaceMutex);
		if (!haveIface)
		{
			static bool told;
			if (!told)
				WARN_LOG(NETWORK, "[Ethernet] the frontend has no link bus; the adapter has nothing plugged in");
			told = true;
			return false;
		}
		link = iface;
		h = link.attach(PORT, PROTOCOL, CLOCK_RATE);
		if (h == nullptr)
		{
			WARN_LOG(NETWORK, "[Ethernet] the frontend refused link port %u", PORT);
			return false;
		}
		// Stored under the lock, so an unload taking the interface away
		// either finds this handle to detach or stops the attach above
		handle = h;
	}

	u64 aheadUs = 1000;
	if (const char *env = std::getenv("FLYCAST_ETH_AHEAD_US"))
	{
		long v = std::strtol(env, nullptr, 10);
		if (v > 0)
		{
			aheadUs = (u64)v;
			WARN_LOG(NETWORK, "[Ethernet] promise %ld us, stretch %ld us (FLYCAST_ETH_AHEAD_US)", v, v / 2);
		}
	}
	ahead = CLOCK_RATE * aheadUs / 1000000;
	grain = std::max<u64>(ahead / 2, 1);
	grainAlone = CLOCK_RATE / 60;
	gap = CLOCK_RATE / 4;
	haveRaw = false;
	virt = safe = nextRv = lastStamp = 0;
	peers = 0;
	sent = received = 0;
	rx.clear();
	diag = std::getenv("FLYCAST_ETH_DIAG") != nullptr;
	frameLog = std::getenv("FLYCAST_ETH_LOG") != nullptr;
	diagSince = std::chrono::steady_clock::now();
	diagMeets = 0;
	diagWaitMs = diagMaxMs = 0;

	const u8 *m = consoleMac();
	WARN_LOG(NETWORK, "[Ethernet] on link port %u as %02x:%02x:%02x:%02x:%02x:%02x, DHCP offers 10.%d.%d.%d/8",
			PORT, m[0], m[1], m[2], m[3], m[4], m[5], m[3], m[4], m[5]);

	if (schedId == -1)
		schedId = sh4_sched_register(0, tickCallback, this);
	// Meet the cable at once: the others are held where this console joined
	// until it says where it stands.
	sh4_sched_request(schedId, 1);
	return true;
}

// The game reset its adapter (GAPS reset). The cable stays plugged in: the
// next thing the game does is bring the chip up again.
void LinkService::stop()
{
	rx.clear();
}

void LinkService::detachFromShell()
{
	retro_link_port_t *h = handle.exchange(nullptr);
	if (h == nullptr)
		return;
	link.detach(h);
	WARN_LOG(NETWORK, "[Ethernet] off the cable (%llu frames sent, %llu received)",
			(unsigned long long)sent, (unsigned long long)received);
}

// The adapter is going away (a hard reset, an unload): leave the bus and the
// scheduler. Runs with the emulation stopped.
void LinkService::term()
{
	detachFromShell();
	if (schedId != -1)
	{
		sh4_sched_unregister(schedId);
		schedId = -1;
	}
	rx.clear();
	peers = 0;
}

// The scheduler's own entries are not in a savestate, and the SH-4 clock just
// jumped: start counting again and meet the cable at once.
void LinkService::stateLoaded()
{
	haveRaw = false;
	nextRv = 0;
	rx.clear();
	if (handle.load() != nullptr && schedId != -1)
		sh4_sched_request(schedId, 1);
}

// The SH-4 clock, kept monotonic across a savestate load or a reset: the bus
// must never see this console go backwards. A jump of more than a quarter
// second either way counts as no time at all.
u64 LinkService::now()
{
	u64 raw = sh4_sched_now64();
	if (!haveRaw)
	{
		haveRaw = true;
		lastRaw = raw;
		return virt;
	}
	if (raw > lastRaw && raw - lastRaw <= gap)
		virt += raw - lastRaw;
	lastRaw = raw;
	return virt;
}

void LinkService::receiveEthFrame(const u8 *frame, u32 size)
{
	logFrame("out", frame, size);
	if (answerDhcp(frame, size) || answerRouter(frame, size))
		return;
	retro_link_port_t *h = handle.load();
	if (h == nullptr || peers < 2 || size < 14 || size > FRAME_MAX)
		// With nobody to hear it, the frame is lost on the wire
		return;

	// Stamped no earlier than the promise last made, which is what lets the
	// other consoles run up to it without asking.
	u64 tick = std::max({ now(), safe, lastStamp });
	lastStamp = tick;

	u8 buf[FRAME_MAX];
	memcpy(buf, frame, size);
	size_t len = size;
	if (len < FRAME_MIN)
	{
		memset(buf + len, 0, FRAME_MIN - len);
		len = FRAME_MIN;
	}
	if (link.send(h, tick, RETRO_LINK_BROADCAST, buf, len))
		sent++;
}

int LinkService::tick()
{
	if (handle.load() == nullptr)
		return 0;
	u64 t = now();
	if (t >= nextRv)
		rendezvous(t);
	deliver(t);

	t = now();
	u64 next = nextRv;
	if (!rx.empty())
		next = std::min(next, rx.front().tick);
	u64 delta = next > t ? next - t : 1;
	return (int)std::min<u64>(delta, SH4_MAIN_CLOCK);
}

void LinkService::rendezvous(u64 t)
{
	retro_link_port_t *h = handle.load();
	if (h == nullptr)
		return;
	const bool linked = peers >= 2;
	const u64 g = linked ? grain : grainAlone;
	const u64 a = linked ? ahead : grainAlone;

	// Published before anything is read: a console parked on this one's
	// promise cannot move until it has been told the promise moved. Blocks,
	// on the emulation thread, until the others have promised far enough.
	safe = std::max(safe, t + a);
	u32 wake = RETRO_LINK_WAKE_NONE;
	auto before = std::chrono::steady_clock::now();
	link.advance(h, t, safe, t + g, &wake);
	if (diag)
	{
		auto after = std::chrono::steady_clock::now();
		double ms = std::chrono::duration<double, std::milli>(after - before).count();
		if (diagMeets == 0)
			diagStart = t;
		diagMeets++;
		diagWaitMs += ms;
		diagMaxMs = std::max(diagMaxMs, ms);
		double span = std::chrono::duration<double>(after - diagSince).count();
		if (span >= 2.0)
		{
			WARN_LOG(NETWORK, "[Ethernet] diag: %.2f s wall, %.3f s emulated, %llu meets, waited %.0f ms (max %.1f), peers %u, sent %llu, received %llu",
					span, (double)(t - diagStart) / CLOCK_RATE, (unsigned long long)diagMeets, diagWaitMs, diagMaxMs,
					peers, (unsigned long long)sent, (unsigned long long)received);
			diagSince = after;
			diagMeets = 0;
			diagWaitMs = diagMaxMs = 0;
		}
	}

	unsigned count = 0;
	if (link.peers(h, &count) < 0)
		count = 0;
	if (count < 2)
		count = 0;
	if (count != peers)
		WARN_LOG(NETWORK, "[Ethernet] the cable now joins %u console(s)%s", count ? count : 1,
				count >= 2 ? "" : " -- nothing on the other end");
	peers = count;
	drain();
	nextRv = t + g;
}

void LinkService::insert(Frame&& f)
{
	auto at = std::upper_bound(rx.begin(), rx.end(), f.tick,
			[](u64 t, const Frame& e) { return t < e.tick; });
	rx.insert(at, std::move(f));
}

void LinkService::drain()
{
	retro_link_port_t *h = handle.load();
	if (h == nullptr)
		return;
	u8 buf[FRAME_MAX];
	while (rx.size() < RX_QUEUE)
	{
		size_t len = sizeof(buf);
		u64 tick = 0;
		unsigned from = 0;
		if (!link.recv(h, &tick, &from, buf, &len))
			break;
		if (len < 14)
			continue;
		insert(Frame{ tick, std::vector<u8>(buf, buf + len) });
	}
}

void LinkService::deliver(u64 t)
{
	while (!rx.empty() && rx.front().tick <= t)
	{
		Frame f = std::move(rx.front());
		rx.pop_front();
		logFrame("in ", f.data.data(), f.data.size());
		// The chip drops it itself when its receiver is off, as the hardware does
		if (bba_link_deliver(f.data.data(), (u32)f.data.size()))
			received++;
	}
}

void LinkService::arm()
{
	if (schedId != -1)
		sh4_sched_request(schedId, 1);
}

static void put16(u8 *p, u16 v) { p[0] = v >> 8; p[1] = (u8)v; }
static u16 get16(const u8 *p) { return (u16)(p[0] << 8 | p[1]); }

static u16 ipChecksum(const u8 *p, size_t len)
{
	u32 sum = 0;
	for (size_t i = 0; i + 1 < len; i += 2)
		sum += get16(p + i);
	while (sum >> 16)
		sum = (sum & 0xffff) + (sum >> 16);
	return (u16)~sum;
}

// A DHCP request, answered here and never put on the cable. Returns false for
// anything else.
bool LinkService::answerDhcp(const u8 *frame, u32 size)
{
	constexpr u32 ETH = 14;
	if (size < ETH + 20 + 8 + 240 || get16(frame + 12) != 0x0800)
		return false;
	const u8 *ip = frame + ETH;
	const u32 ihl = (ip[0] & 0xf) * 4;
	if ((ip[0] >> 4) != 4 || ihl < 20 || ip[9] != 17 || size < ETH + ihl + 8 + 240)
		return false;
	const u8 *udp = ip + ihl;
	if (get16(udp + 2) != 67)
		return false;
	const u8 *req = udp + 8;
	if (req[0] != 1 || memcmp(req + 236, "\x63\x82\x53\x63", 4) != 0)
		return true;	// not a BOOTREQUEST; still nothing for the cable
	if (handle.load() == nullptr)
		return true;

	// The message type: a discover gets an offer, anything else an ack
	u8 type = 0;
	const u8 *opt = req + 240;
	const u8 *end = frame + size;
	while (opt < end && *opt != 255)
	{
		if (*opt == 0) { opt++; continue; }
		if (opt + 2 > end || opt + 2 + opt[1] > end)
			break;
		if (opt[0] == 53 && opt[1] >= 1)
			type = opt[2];
		opt += 2 + opt[1];
	}
	if (type != 1 && type != 3)
	{
		INFO_LOG(NETWORK, "[Ethernet] DHCP message %d ignored", type);
		return true;
	}

	// The address follows the chip's MAC as the request carries it, which is
	// the console's own unless a savestate from another run put its own back.
	const u8 *m = req + 28;
	const u8 client[4] { 10, m[3], m[4], m[5] };
	const u8 *router = ROUTER_IP;
	const u8 *routerMac = ROUTER_MAC;

	std::vector<u8> out(ETH + 20 + 8 + 300, 0);
	u8 *eth = out.data();
	memset(eth, 0xff, 6);	// broadcast: the client has no address yet
	memcpy(eth + 6, routerMac, 6);
	put16(eth + 12, 0x0800);

	u8 *rep = eth + ETH + 20 + 8;
	rep[0] = 2;		// BOOTREPLY
	rep[1] = 1;		// Ethernet
	rep[2] = 6;
	memcpy(rep + 4, req + 4, 4);	// xid
	memcpy(rep + 10, req + 10, 2);	// flags
	memcpy(rep + 16, client, 4);	// yiaddr
	memcpy(rep + 20, router, 4);	// siaddr
	memcpy(rep + 28, req + 28, 16);	// chaddr
	memcpy(rep + 236, "\x63\x82\x53\x63", 4);
	u8 *o = rep + 240;
	auto add = [&o](u8 code, std::initializer_list<u8> bytes) {
		*o++ = code;
		*o++ = (u8)bytes.size();
		for (u8 b : bytes)
			*o++ = b;
	};
	add(53, { (u8)(type == 1 ? 2 : 5) });
	add(54, { 10, 0, 0, 1 });
	add(51, { 0, 1, 0x51, 0x80 });	// 24 h
	add(58, { 0, 1, 0x51, 0x80 });
	add(59, { 0, 1, 0x51, 0x80 });
	add(1, { 255, 0, 0, 0 });
	add(28, { 10, 255, 255, 255 });
	add(3, { 10, 0, 0, 1 });
	add(6, { 10, 0, 0, 1 });
	*o++ = 255;

	const u16 udpLen = 8 + 300;
	u8 *uh = eth + ETH + 20;
	put16(uh, 67);
	put16(uh + 2, 68);
	put16(uh + 4, udpLen);	// checksum left 0: none

	u8 *ih = eth + ETH;
	ih[0] = 0x45;
	put16(ih + 2, 20 + udpLen);
	ih[8] = 64;
	ih[9] = 17;
	memcpy(ih + 12, router, 4);
	memset(ih + 16, 0xff, 4);
	put16(ih + 10, ipChecksum(ih, 20));

	WARN_LOG(NETWORK, "[Ethernet] DHCP %s: 10.%d.%d.%d/8", type == 1 ? "offer" : "ack", m[3], m[4], m[5]);
	reply(std::move(out));
	return true;
}

// Handed to the chip as if it came off the wire, at once
void LinkService::reply(std::vector<u8>&& frame)
{
	insert(Frame{ now(), std::move(frame) });
	arm();
}

// What the console says to its router. An ARP for it is answered with the
// router's MAC, a DNS query with "no such name", and anything else sent to the
// router's MAC (somewhere off the LAN) is dropped, as by a router with no
// uplink. Returns false for traffic meant for the cable.
bool LinkService::answerRouter(const u8 *frame, u32 size)
{
	constexpr u32 ETH = 14;
	if (size < ETH)
		return false;
	const u16 type = get16(frame + 12);

	if (type == 0x0806 && size >= ETH + 28)
	{
		const u8 *arp = frame + ETH;
		if (get16(arp + 6) != 1 || memcmp(arp + 24, ROUTER_IP, 4) != 0)
			return false;
		std::vector<u8> out(ETH + 28, 0);
		memcpy(out.data(), frame + 6, 6);
		memcpy(out.data() + 6, ROUTER_MAC, 6);
		put16(out.data() + 12, 0x0806);
		u8 *r = out.data() + ETH;
		memcpy(r, arp, 6);			// htype, ptype, hlen, plen
		put16(r + 6, 2);			// reply
		memcpy(r + 8, ROUTER_MAC, 6);
		memcpy(r + 14, ROUTER_IP, 4);
		memcpy(r + 18, arp + 8, 10);	// the asker's MAC and IP
		static bool told;
		if (!told)
			WARN_LOG(NETWORK, "[Ethernet] the router answers ARP for 10.0.0.1");
		told = true;
		reply(std::move(out));
		return true;
	}

	if (memcmp(frame, ROUTER_MAC, 6) != 0)
		return false;
	// Sent to the router: a DNS question gets "no such name", the rest is lost
	if (type == 0x0800 && size >= ETH + 20 + 8 + 12)
	{
		const u8 *ip = frame + ETH;
		const u32 ihl = (ip[0] & 0xf) * 4;
		const u8 *udp = ip + ihl;
		if (ip[9] == 17 && ihl >= 20 && size >= ETH + ihl + 8 + 12
				&& memcmp(ip + 16, ROUTER_IP, 4) == 0 && get16(udp + 2) == 53)
		{
			const u32 qLen = std::min<u32>(get16(udp + 4) - 8, size - ETH - ihl - 8);
			const u8 *q = udp + 8;
			// FLYCAST_ETH_DNS_ROUTER: every name is the router (an experiment:
			// what a game does past its master server lookup)
			static const bool toRouter = std::getenv("FLYCAST_ETH_DNS_ROUTER") != nullptr;
			const u8 answer[16] { 0xc0, 0x0c, 0, 1, 0, 1, 0, 0, 0, 60, 0, 4, 10, 0, 0, 1 };
			const u32 dnsLen = qLen + (toRouter ? sizeof(answer) : 0);
			std::vector<u8> out(ETH + 20 + 8 + dnsLen, 0);
			u8 *eth = out.data();
			memcpy(eth, frame + 6, 6);
			memcpy(eth + 6, ROUTER_MAC, 6);
			put16(eth + 12, 0x0800);
			u8 *d = eth + ETH + 20 + 8;
			memcpy(d, q, qLen);		// the question, echoed
			d[2] = 0x80 | (q[2] & 0x01);	// a response, recursion desired as asked
			d[3] = 0x80 | (toRouter ? 0 : 3);	// recursion available, NXDOMAIN
			put16(d + 6, toRouter ? 1 : 0);
			if (toRouter)
				memcpy(d + qLen, answer, sizeof(answer));
			put16(d + 8, 0);
			put16(d + 10, 0);
			u8 *uh = eth + ETH + 20;
			put16(uh, 53);
			memcpy(uh + 2, udp, 2);
			put16(uh + 4, (u16)(8 + dnsLen));
			u8 *ih = eth + ETH;
			ih[0] = 0x45;
			put16(ih + 2, (u16)(20 + 8 + dnsLen));
			ih[8] = 64;
			ih[9] = 17;
			memcpy(ih + 12, ROUTER_IP, 4);
			memcpy(ih + 16, ip + 12, 4);
			put16(ih + 10, ipChecksum(ih, 20));
			reply(std::move(out));
			return true;
		}
	}
	// A TCP connection to the router is refused, so a game fails at once
	if (type == 0x0800 && size >= ETH + 20 + 20)
	{
		const u8 *ip = frame + ETH;
		const u32 ihl = (ip[0] & 0xf) * 4;
		const u8 *tcp = ip + ihl;
		if (ip[9] == 6 && ihl >= 20 && size >= ETH + ihl + 20 && (tcp[13] & 0x02) && !(tcp[13] & 0x04))
		{
			std::vector<u8> out(ETH + 20 + 20, 0);
			u8 *eth = out.data();
			memcpy(eth, frame + 6, 6);
			memcpy(eth + 6, ROUTER_MAC, 6);
			put16(eth + 12, 0x0800);
			u8 *ih = eth + ETH;
			ih[0] = 0x45;
			put16(ih + 2, 40);
			ih[8] = 64;
			ih[9] = 6;
			memcpy(ih + 12, ip + 16, 4);
			memcpy(ih + 16, ip + 12, 4);
			put16(ih + 10, ipChecksum(ih, 20));
			u8 *th = ih + 20;
			memcpy(th, tcp + 2, 2);
			memcpy(th + 2, tcp, 2);
			u32 seq = (u32)tcp[4] << 24 | tcp[5] << 16 | tcp[6] << 8 | tcp[7];
			seq++;
			th[8] = seq >> 24; th[9] = (u8)(seq >> 16); th[10] = (u8)(seq >> 8); th[11] = (u8)seq;
			th[12] = 5 << 4;
			th[13] = 0x14;	// RST, ACK
			// The checksum over the pseudo-header
			u32 sum = 0;
			for (int i = 0; i < 8; i += 2)
				sum += get16(ih + 12 + i);
			sum += 6 + 20;
			for (int i = 0; i < 20; i += 2)
				sum += get16(th + i);
			while (sum >> 16)
				sum = (sum & 0xffff) + (sum >> 16);
			put16(th + 16, (u16)~sum);
			WARN_LOG(NETWORK, "[Ethernet] the router refused a TCP connection to port %d", get16(tcp + 2));
			reply(std::move(out));
			return true;
		}
	}
	static int dropped;
	if (dropped++ < 8)
		WARN_LOG(NETWORK, "[Ethernet] dropped a frame for the router (nothing behind it)");
	return true;
}

}	// namespace

modbba::Service *createService()
{
	if (service == nullptr)
		service = new LinkService();
	return service;
}

void detachAll()
{
	std::lock_guard<std::mutex> _(ifaceMutex);
	haveIface = false;
	if (service != nullptr)
		service->detachFromShell();
}

}	// namespace net::link
