/*
	Copyright 2025 flyinghead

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
#include "netservice.h"
#include "picoppp.h"
#include "dcnet.h"
#include "emulator.h"
#include "cfg/option.h"
#ifdef LIBRETRO
#include "../../shell/libretro/ethernet_link.h"
#endif

namespace net::modbba
{

enum class Kind { None, PicoTcp, DCNet, Link };

static Service *service;
static Kind kind = Kind::None;

static Kind wanted()
{
#ifdef LIBRETRO
	// The frontend's link bus: other consoles it runs, cabled through a hub
	if (config::BBALink)
		return Kind::Link;
#endif
	return config::UseDCNet ? Kind::DCNet : Kind::PicoTcp;
}

bool start()
{
	Kind want = wanted();
	if (service == nullptr || kind != want)
	{
		if (service != nullptr)
		{
			// The link service lives as long as the core: it is never deleted
			if (kind == Kind::Link)
				service->term();
			else
				delete service;
		}
		switch (want)
		{
#ifdef LIBRETRO
		case Kind::Link:
			service = link::createService();
			break;
#endif
		case Kind::DCNet:
			service = new DCNetService();
			break;
		default:
			service = new PicoTcpService();
			break;
		}
		kind = want;
	}
	return service->start();
}

void stop() {
	if (service != nullptr)
		service->stop();
}

void term() {
	if (service != nullptr)
		service->term();
}

void stateLoaded() {
	if (service != nullptr)
		service->stateLoaded();
}

void writeModem(u8 b) {
	verify(service != nullptr);
	service->writeModem(b);
}
int readModem() {
	verify(service != nullptr);
	return service->readModem();
}
int modemAvailable() {
	verify(service != nullptr);
	return service->modemAvailable();
}

void receiveEthFrame(const u8 *frame, u32 size) {
	start();
	service->receiveEthFrame(frame, size);
}

}
