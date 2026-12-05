/* asterix.h -- ASTERIX output for dump1090 (Categories 021, 023 and 247).
 *
 * This module implements UDP output of Eurocontrol ASTERIX surveillance
 * data alongside the classic dump1090 outputs:
 *
 *   - Category 021 v2.1 "ADS-B Target Reports" (Part 12).  One record is
 *     transmitted for every accepted DF17/DF18 message that carries new
 *     target data (position, velocity or identification).  No records are
 *     duplicated: a record only contains the items that the received
 *     squitter actually provides.
 *
 *   - Category 023 v1.2 "CNS/ATM Ground Station and Service Status" (Part 16).
 *     Minimal implementation (a placeholder / heartbeat): two periodic
 *     reports are sent -- a Ground Station Status report (type 1) and a
 *     Service Status report (type 2), see asterix.c for the contents.
 *
 *   - Category 247 v1.2 "Version Number Exchange" (Part 20).  Periodic
 *     announcement of the versions of the categories transmitted by this
 *     station (21 v2.1, 23 v1.2, 247 v1.2).
 *
 * Each ASTERIX block is transmitted as a single UDP datagram (the "frame
 * mode" of real ADS-B ground stations).
 *
 * Reference documents:
 *   - EUROCONTROL, "SURVEILLANCE DATA EXCHANGE, Part 12: Category 021
 *     ADS-B Messages", ed. 2.1 (2011-05-01).
 *   - EUROCONTROL, "SURVEILLANCE DATA EXCHANGE, Part 16: Category 023
 *     CNS/ATM Ground Station and Service Status Reports", ed. 1.2 (2009).
 *   - EUROCONTROL, "SURVEILLANCE DATA EXCHANGE, Part 20: Category 247
 *     Version Number Exchange", ed. 1.2 (2008).
 *
 * Copyright (C) 2012 by Salvatore Sanfilippo <antirez@gmail.com>
 * ASTERIX additions: BSD licensed as the original dump1090, see LICENSE.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are
 * met:
 *
 *  *  Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *
 *  *  Redistributions in binary form must reproduce the above copyright
 *     notice, this list of conditions and the following disclaimer in the
 *     documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 * A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 * HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#ifndef ASTERIX_H
#define ASTERIX_H

#ifdef __cplusplus
extern "C" {
#endif

struct modesMessage;

/* Initialize the module according to the Modes.asterix_* configuration
 * fields (see dump1090.h).  If Modes.asterix_out is NULL the module is
 * disabled and every other function becomes a cheap no-op.
 * Exits with an error message if the configured address is invalid. */
void asterixInit(void);

/* True if the ASTERIX output is enabled (--asterix-out given). */
int asterixEnabled(void);

/* Per-message hook: called by useModesMessage() for every accepted
 * Mode S message.  Emits a Cat 021 record when the message carries
 * ADS-B (DF17/DF18 extended squitter) target data. */
void asterixOnModeSMessage(struct modesMessage *mm);

/* Periodic tasks: Cat 023 heartbeat and Cat 247 version announcement.
 * Called from backgroundTasks(); internally rate-limited by the
 * Modes.asterix_cat23_interval / Modes.asterix_cat247_interval periods. */
void asterixPeriodicTasks(void);

/* In-process packet hook: called for every ASTERIX block right before it
 * is sent on UDP.  category is 21, 23 or 247.  This allows the C++
 * wrapper (and any embedding application) to consume the very same
 * ASTERIX stream without touching the network. */
typedef void (*asterix_packet_hook_t)(const unsigned char *data, int len,
                                      int category, void *context);
void asterixSetPacketHook(asterix_packet_hook_t hook, void *context);

/* Counters, exported for the C++ wrapper and for statistics. */
extern long long asterix_stat_cat21;    /* Cat 021 blocks sent */
extern long long asterix_stat_cat23;    /* Cat 023 blocks sent */
extern long long asterix_stat_cat247;   /* Cat 247 blocks sent */
extern long long asterix_stat_bytes;   /* Total ASTERIX payload bytes */

#ifdef __cplusplus
}
#endif

#endif
