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
#include <libretro.h>

class Serializer;
class Deserializer;

namespace net::modbba {
class Service;
}

namespace net::link
{

// Asks the frontend for its link bus, giving it the port list (retro_load_game)
bool init(retro_environment_t env);
// Attaches the adapter's port, or detaches it, to match the options: in
// retro_load_game and retro_reset only. Returns whether it is attached.
bool sync(bool wanted);
bool attached();
// The SH-4 cycles every retro_run covers while attached
u64 span();

// Around the emulation of one retro_run while attached: the frame-start
// advance, the tick the run ends at, and the frame-end publish
void frameStart();
u64 frameEndTick();
void frameEnd();

// The console was reset (retro_reset): its SH-4 clock starts again
void reset();
// The link state, appended to the core's savestate
void serialize(Serializer& ser);
void deserialize(Deserializer& deser);
size_t serializeSize();

// The adapter's network service (one per core instance, never deleted)
modbba::Service *createService();
// Leave the bus (retro_unload_game, retro_deinit)
void detachAll();
// This console's MAC on the cable: SEGA's OUI and a tail made once per run,
// or n.n.n when the option sets n (1-254)
const u8 *consoleMac();
void setMacTail(unsigned n);

}
