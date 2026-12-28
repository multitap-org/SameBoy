#ifndef LINK_SIO_H
#define LINK_SIO_H

/* The Game Boy link cable over the frontend's link bus
 * (RETRO_ENVIRONMENT_GET_LINK_INTERFACE, experimental; libretro_link.h),
 * protocol "gb-sio" as RetroArch's libretro-common/link/PROTOCOLS.md defines
 * it. Two instances of this core, each one console, exchange the serial port
 * through the frontend instead of the two Game Boys of one instance
 * (emulated_devices == 2, which keeps its own local cable).
 *
 * While the port is attached every retro_run covers one fixed span of
 * emulated time (LINK_SIO_SPAN) instead of running to a vblank, as the
 * interface asks, and the picture shown is the last one finished in it. */

#include <stdbool.h>
#include <Core/gb.h>
#include "libretro.h"

/* retro_init: asks the frontend for the interface (false: no link). */
bool link_sio_init(retro_environment_t environ_cb, retro_log_printf_t log);
/* retro_load_game, once the Game Boy is set up: attaches the port and takes
 * over its serial callbacks. False when the frontend gives no link or this
 * console can't use it (a Super Game Boy). */
bool link_sio_attach(GB_gameboy_t *gb);
/* retro_unload_game. */
void link_sio_detach(void);
bool link_sio_attached(void);
/* retro_reset. */
void link_sio_reset(void);
/* retro_run while attached: one span, with the link's advances. */
void link_sio_run_frame(void);

#endif
