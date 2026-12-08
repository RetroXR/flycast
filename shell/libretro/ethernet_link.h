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
// The Broadband Adapter cabled to the frontend's link bus (ethernet_link.cpp).
#pragma once
#include "types.h"

struct retro_link_interface;

namespace net::modbba {
class Service;
}

namespace net::link
{

// The frontend's link interface while a game is loaded, or nullptr
void setInterface(const retro_link_interface *link);
// The adapter's network service (one per core instance, never deleted)
modbba::Service *createService();
// Leave the bus now, from any thread: also returns an emulation thread parked
// waiting on a peer, so an unload must do it before stopping the machine.
void detachAll();
// This console's MAC on the cable: SEGA's OUI and a tail made once per run
const u8 *consoleMac();

}
