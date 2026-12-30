/* ==========================================================================
 * bran_rpc.c -- Discord Rich Presence (v1.1.0; r48 THE 10-SECOND FLOOR;
 * r46 THE FOUR-RULE STATE MACHINE + THE TRUTH POLL + THE RIG TRACE;
 * r45 THE LIVENESS TRUTH + THE REFERENCE RECONNECT + AUDIO ONLY)
 * --------------------------------------------------------------------------
 * THE r48 FIELD ORDER ("I've been doing research on my own and I've
 * found the hard limit for Discord: Nothing more or nothing less than
 * 10 seconds. ... a stopwatch that ticks at however many seconds I set
 * it to. ... 9 seconds was too little, RPC didn't react. RPC always
 * perfectly reacted with 10 seconds. That's the new limit. Keep the 4
 * second cooldown for RPC closes, though. That's apparently the only
 * limit that's bypassable.").  The two r47 field logs that came with
 * it: every frame echoed, the third and later frames inside 20s never
 * shown -- the r47 4.5s floor was reading the documented 5-per-20s
 * budget, which is not what the client enforces.  NOW: a regular
 * SET_ACTIVITY waits BP_RPC_MIN_GAP_MS (10s) after the previous one;
 * the goodbye (a quit / an RPC-off) keeps its own BP_RPC_CLOSE_GAP_MS
 * (4.5s); a cover-only frame waits for a quiet slot.  The r46 four-rule machine is unchanged -- at every legal slot
 * the frame carries the CURRENT state, so changes closer together than
 * the floor collapse into their latest state (never a stale one).  The
 * mock (rpc_mock.c) enforces the field's numbers; the matrix models
 * them.  See the constants below for the logs' arithmetic.
 * --------------------------------------------------------------------------
 * THE r46 FIELD ORDER ("RPC still forgets to update after the cooldown: I
 * open a file, pause after a second, it sometimes doesn't show that it's
 * paused on Discord at all.  I don't think you enforced the: pending
 * changes + cooldown persist = wait until cooldown is over, then send
 * the current state to RPC / no pending changes + cooldown persist = do
 * nothing / pending changes + cooldown over = send to discord, start
 * cooldown again / no pending changes + cooldown over = wait until
 * changes, then send current state to RPC rules very well ... might the
 * current state be wrong?  Is BranPlayer sometimes not accepting changes
 * that were made to audio (pausing, unpausing, seeking, even closing the
 * player)? ... The rig doesn't show much.  You need to add more debug
 * rpc to the log.").  The r45 loop HELD those rules in its hold loop, but
 * every hole this round was a state the machine never saw:
 *   1. THE END OF A TRACK NEVER RE-SAMPLED (WM_PLAYBACK_END zeroes
 *      is_playing/is_paused and tells the taskbar, not the presence) --
 *      a finished track stayed "Listening to ..." with a bar that ran
 *      past the end until the next open or the quit (bench M12: the 30s
 *      mp3 ended, the wire kept PLAYING for 6 more seconds, no clear).
 *   2. THE QUIT WAS HEARD LAST: WM_CLOSE told the presence only after
 *      StopPlayback and the WM_DESTROY teardown -- and the RAM-census
 *      join alone holds that teardown for 2s in the rig lanes -- so the
 *      machine, still waiting out a cooldown for a pause, SENT THE PAUSED
 *      FRAME FOR A SESSION THAT NO LONGER EXISTED two seconds after the
 *      window was gone, and the goodbye clear followed 4s later (bench
 *      M11: pause at 1s, close at 2s -> PAUSED on the wire at 4.1s).
 *   3. THE HOLD LOOP WAS BLIND INSIDE THE COOLDOWN: the blank timer (a
 *      stop) resolved only at the top of the outer loop; a stop landing
 *      inside a 4s hold let the old frame go out at the slot.
 * THE r46 MACHINE (bp_rpc_thread, THE FOUR RULES): ONE iteration = ONE
 * decision from the TOP on every wake -- drain, resolve the blank timer,
 * POLL THE PLAYER'S TRUTH, pick the want, then the four rules by
 * construction: not pending -> wait for a change; pending and the
 * cooldown is not over -> wait (in drain slices), then LOOP (the re-pick
 * at the top is what makes "the CURRENT state" literal); pending and the
 * slot is legal -> the 120ms latest-wins debounce, then send and restart
 * the cooldown.  There is no inner loop to go stale in.  THE TRUTH POLL:
 * every tick the thread reads the player's own flags (type, is_playing,
 * is_paused -- plain scalars) and, when they disagree with the want
 * outside the transition window, asks the UI thread to re-sample
 * (WM_APP+112 -> bp_rpc_update("truth")).  Whatever path forgets to
 * sample -- this round's END, or any future one -- the presence follows
 * the player within one tick.  The position is polled too (a seek that
 * never sampled, >5s off its anchor).  THE RIG TRACE (BRAN_RPC_TRACE,
 * rig lanes only; the public exe carries none of these strings): every
 * sample (with its caller), every want change, every hold decision with
 * its reason, every send, every inbound frame, every confirmation, and a
 * STATE line every 5 seconds -- "the rig doesn't show much" is over.
 * THE FIELD CLAMPS ARE COMPLETE: details, state and large_text all meet
 * Discord's 2-character minimum (Music Presence's field record: "Discord
 * requiring the text to be 2 characters or longer" -- a single-character
 * title stopped their status updating) or are omitted.
 *
 * Included by player_win32.c (single TU with the player's helpers:
 * stat_emit, g_app, declog_basename, g_load_result, g_set, speed_effective,
 * bp_thread_named, jpeg_decode/jpeg_image_free, png_crc32/png_write_chunk
 * -- both #included BEFORE this file, both reused by the r38 art shrink).
 * The wire floor is the r36 client, byte-for-byte in spirit: kernel32
 * named-pipe I/O + the DOCUMENTED opcode table (op 0 HANDSHAKE / op 1
 * FRAME / op 2 CLOSE / op 3 PING -> op 4 PONG).
 *
 * THE r45 FIELD ORDER ("RPC is still very buggy.  Half of the time RPC
 * doesn't respond at all.  Are there more limits to RPC that BranPlayer
 * is forgetting?  Is the 4 second cooldown not accurate?  Please do
 * extensive research for the discord RPC cooldown / how it works and
 * fix accordingly.  Remove logging from the v1.1.0 public github exe
 * completely.  Remove videos appearing on RPC completely.  RPC is only
 * for audio and audio files (currently)").  THE RESEARCH (every source
 * cited in changelogs/v1.1.0_r45_*.txt) found NO forgotten limit -- the
 * official Game SDK number is "5 updates per 20 seconds" and the 4s
 * floor is right -- and found that the dark periods were SELF-INFLICTED
 * by three r38-r43 designs that the instant-echo bench mock could never
 * expose.  Each was reproduced on the bench against the r44 rig this
 * round, and each is gone:
 *   1. THE FALSE ZOMBIE (r43): two echoes slower than 800ms declared a
 *      healthy pipe dead -> 30s dark.  The reference client (discord/
 *      discord-rpc) never treats a late reply as death; the official
 *      hard-mode doc endorses the echo as a VALIDATION ("Can be used to
 *      validate messages such as the Presence"), not a deadline.  NOW:
 *      the echo confirms (2s wait + the late-echo credit); the pipe is
 *      dead only on EVIDENCE (an OS error, a server CLOSE, or TOTAL
 *      inbound silence for 10s with a send outstanding).
 *   2. THE FLAT 30s BACKOFF (r38): built on a "2 connections per
 *      minute" limit that only the unofficial docs.discord.food states
 *      -- the official RPC page documents no connection limit at all.
 *      Discord restarts its IPC server on every refresh/update (staff,
 *      discord-rpc #215) and each restart cost 30s.  NOW: the reference
 *      client's exponential backoff (1s, doubling to 60s, reset on
 *      READY; a 4002 CLOSE parks it at the cap).  The 5s boot handshake
 *      patience (which lost the race whenever Discord and BranPlayer
 *      launched together) is 15s for every attempt.
 *   3. THE UNBOUNDED ART HOLD (r41): the first frame waited for the
 *      cover upload with no bound -- a slow host held the presence dark
 *      for up to wininet's full timeouts.  NOW: bounded at 2s; the
 *      default cover serves and the landed URL follows as one frame.
 * THE AUDIO-ONLY GATE (the field's order): a container with a video
 * stream (mp4/mkv/webm) never publishes a presence; wav/mp3/opus and
 * audio-only MP4 (m4a) do.  The exit goodbye skips its clear when the
 * session never showed an activity.  THE PUBLIC EXE: built without
 * BRAN_TELEM from this round (no telemetry code at all); see
 * tools/build_win.sh.
 *
 * THE r39 FIELD ORDER ("RPC is still delayed.  Sometimes covers appear
 * but most of the time they don't.  When covers don't appear, I just
 * have to reload the track and it appears.  I don't think covers should
 * cache, because sometimes they would just disappear completely, and
 * can't reupload them because they're cached.  Discord still throttles
 * -- research as much as you can.  Do not reuse catbox.moe links;
 * remove the service entirely from uploading."):
 *
 *   1. "Discord still throttles" -> THE RESEARCH, and it found the REAL
 *      limit the r38 round declared fictional.  THREE SOURCES AGREE:
 *      (a) the official Game SDK docs (discord-api-docs game-sdk.mdx,
 *          UpdateActivity): "This has a rate limit of 5 updates per
 *          20 seconds.";
 *      (b) Discord staff, discord-api-docs issue #668 (Aug 2018,
 *          still open history): the activity rate limit is enforced
 *          AFTER the frames arrive -- "It's not the SDK itself that
 *          handles the rate limit stuff ... it's handled in JS/API
 *          land" INSIDE the Discord client; over the limit "the public
 *          presence stops updating and then is emptied", recovering
 *          only once calls STOP for a while (the docs of that era said
 *          "one update per 15 seconds"; the Game SDK era documents
 *          5-per-20s);
 *      (c) discord-music-presence, a live music-presence project whose
 *          users hit it in the field (issue #825, Jun 2026): spamming
 *          track changes -> "the presence gets stuck on the last entry
 *          before the rate limit"; their fix: "Status updates are now
 *          limited to 1 every 4 seconds."
 *      THE r38 WIRE WAS OVER THE LIMIT BY CONSTRUCTION: a 120ms
 *      debounce + a 150ms gap can put ~60 SET_ACTIVITY frames in the
 *      first 20 seconds, and the 2.5s pause heartbeat ALONE is 8-per-
 *      20s.  The Discord client answered exactly as documented: it
 *      silently swallowed the frames -- the field's "RPC is still
 *      delayed / covers appear sometimes but most of the time they
 *      don't" (the cover frame is the SECOND frame seconds after the
 *      boot frame -- the one the limiter eats), and "reload the track
 *      and it appears" (the reload happens AFTER the 20s window slid,
 *      so the first frame of the new burst lands).  NOW: a hard 4s
 *      minimum spacing between SET_ACTIVITY frames -- 5-per-20s BY
 *      CONSTRUCTION, the exact number the field-proven fix uses.
 *      Latest-wins across the whole window: a burst collapses into ONE
 *      frame, 4s late at the WORST, never queued 20s deep.  Everything
 *      lands; nothing is swallowed.
 *
 *   2. "I don't think covers should cache -- they would just disappear
 *      completely, and can't reupload them because they're cached" ->
 *      THE PERSISTENT CACHE IS GONE (the whole rpc_art_cache apparatus:
 *      the file, the day-stamps, the 21-day stale probe).  Every
 *      session uploads its covers fresh: a URL that serves is at most
 *      hours old, never weeks -- a host that expires links can never
 *      leave a dead URL latched onto the profile, because there is no
 *      latch.  A fresh BranPlayer boot re-uploads the same art and
 *      gets a brand-new link (the "reload and it appears" behavior,
 *      now guaranteed instead of lucky).  The r38 leftover cache file
 *      (%LOCALAPPDATA%\BranPlayer\rpc_art_cache) is deleted at boot.
 *      What survives: the in-memory slot for the CURRENT track (the
 *      re-send path needs the landed URL), the shrink, the per-session
 *      failure set (a host that said no does not get hammered on every
 *      skip), and the wininet worker.
 *
 *   3. "Remove the service [catbox.m] entirely from uploading.  Do not
 *      reuse catbox.moe links." -> catbox is OUT of the chain and OUT
 *      of the code (the whole recipe-1 reqtype/fileToUpload lane is
 *      deleted, not just de-listed).  THE MEASURED FIELD THIS ROUND
 *      (bench network, plain multipart "file" field): envs.sh is the
 *      ONLY anonymous host left that answers a plain-text direct URL
 *      AND serves it inline as a real image (image/png, inline
 *      content-disposition, ~2.6s for a 1.4MB PNG).  0x0.st, ttm.sh,
 *      catbox, litterbox and gofile: connection timeouts; temp.sh and
 *      qu.ax answer direct-looking links but SERVE AN HTML VIEWER
 *      (text/html -- blank on Discord, the tmpfiles.org disease);
 *      pixeldrain wants an API key; uguu's DNS is gone; x0.at says
 *      "Service down".  THE CHAIN: envs.sh, one host, no catbox
 *      anywhere.  A dead envs.sh day = the default cover + the session
 *      failure set (no storm); the standing r38 rule survives: swap
 *      g_art_hosts_default[] the day a new host is measured.
 *
 * THE CARRIED r38 FIXES (still the design): the flat 30s reconnect
 * backoff + 15s READY patience (the 2-connections-per-minute budget is
 * the only documented TRANSPORT limit -- over-limit connections get
 * DELAYED, not dropped: userdoccers docs/discord.food topics/rpc),
 * the 10s absent-poll, the reconnect state re-send, the exit ACK wait
 * + the LAST GASP on a fresh pipe, the pause re-anchor heartbeat (now
 * at the 4s limit cadence, 10s once the user has looked for 30s), the
 * seek-settle window, the speed-scaled bar math.
 *
 * THE THREAD MODEL (r39): unchanged from r38.  The UI thread never
 * touches the pipe or wininet.  bp_rpc_update() samples (pos, tick,
 * rate, title, artist, art hash) into a latest-wins slot under
 * g_rpc_cs and kicks; the RPC thread owns the pipe (DRAIN -> PICK ->
 * LIMIT-PACED SEND -> WAIT 250ms, PING answered in the same tick); a
 * separate ART worker owns wininet (queued uploads, latest-wins, one
 * at a time, bounded timeouts) and posts the landed URL back into the
 * slot, kicking a re-send.  Everything on the wire is computed from
 * the anchor AT SEND TIME, so a paced hold is still pixel-exact when
 * it lands.
 * ========================================================================== */

#include <wininet.h>   /* the r37 art upload: the ONE new import
                       * (wininet has been in the link set since r30;
                       * r37 added it to the import gate allowlist) */

/* the application id this client identifies as (the field's own, saved
 * where it cannot be lost: here + the push description + the changelog) */
#define BP_RPC_APPID "1586588828603387967"

/* the listening activity's identity: type 2 renders the profile header
 * as "Listening to <the portal app name>" */
#define BP_RPC_TYPE 2

/* the art assets.  BOTH are external https URLs (the Discord RPC
 * assets officially accept them); the field's blank cover is the
 * DEFAULT (no embedded art / upload declined), the repo icon is the
 * small badge on every frame. */
#define BP_RPC_LARGE_URL \
    "https://raw.githubusercontent.com/msterbranplayz1/BranPlayer" \
    "/main/rpc_blankalbumcover.png"
#define BP_RPC_SMALL_URL \
    "https://raw.githubusercontent.com/msterbranplayz1/BranPlayer" \
    "/main/branplayer_icon.png"
#define BP_RPC_SMALL_TEXT "BranPlayer"

#define BP_RPC_DEBOUNCE_MS  120   /* latest-wins: a scrub drag / speed ramp
                                   * collapses into ONE frame; the r46
                                   * machine measures it from the tick the
                                   * key last MOVED (a change inside the
                                   * window re-arms it) */

/* THE r47 FLOOR: 4.5 SECONDS (r38-r46: 4.0).  The documented limit is
 * the Game SDK's "5 updates per 20 seconds" and 4.0s is its exact
 * quotient -- which put EVERY frame on the EDGE of Discord's own
 * limiter clock.  THE FIELD LOG (r46, v1.1.0 rig, Dec 2026): five
 * frames sent, every one ECHOED by Discord's main process, and the
 * profile showed only the first two -- the frames at 4313ms spacing
 * displayed; the three at EXACTLY 4000ms spacing (a seek, a pause, the
 * goodbye) were silently discarded.  A frame that arrives at the
 * limiter's own boundary is a coin flip on Discord's clock (the echo
 * latencies in that log run 16-31ms; the arrival jitter is tens of ms)
 * -- r45's "half of the time RPC doesn't respond at all" was the same
 * coin.  4.5s keeps every 20s window at FOUR frames (2s of slack
 * against the window, 500ms against the edge) and a change still lands
 * within ~4.5s.  The mock enforces the field's shape (rpc_mock.c:
 * LIMITER_DROP for a frame under 4.2s after the previous one -- the
 * r46 rig trips it, this client never does).
 * THE r48 READING OF THE SAME LOG (and of the two r47 logs of Dec 29):
 * the 4313ms frame displayed because it followed a SHOWN frame by more
 * than the real floor, not because it cleared a 4.0s edge -- every
 * discarded frame in the three logs (eight of them) came 4.0-6.05s
 * after its predecessor.  The floor was never the quotient of the
 * documented budget; it is the number the field measured, next.
 * (Two SHOWN frames in those logs -- a pause 5.2s after the open, an
 * unpause 6.9s after a shown pause -- also sit under 10s; the dev side
 * first fitted a window of two shown frames per 20s to them, which
 * calls all twenty marks -- and the field's Dec 30 log refutes it: a
 * goodbye landed as the THIRD frame inside 20s, 5.84s after its
 * predecessor.  The two marks stay on the open board as the field's to
 * reinterpret; the measured number is the rule.) */
#define BP_RPC_MIN_GAP_MS   10000  /* r48: THE FLOOR -- the field's own
                                    * measurement on the real client
                                    * ("Nothing more or nothing less than 10
                                    * seconds"; a stopwatch paced at 9s: "RPC
                                    * didn't react", at 10s: "RPC always
                                    * perfectly reacted"; the Dec 30 field
                                    * log: seven frames 9.94-10.66s apart,
                                    * every one landed).  A regular
                                    * SET_ACTIVITY goes out only this long
                                    * after the previous one.  Covers a state
                                    * change, a seek, a new track, a
                                    * cover-only frame, a mid-session clear --
                                    * everything but the goodbye. */

/* r48: THE CLOSE KEEPS ITS OWN COOLDOWN ("Keep the 4 second cooldown for
 * RPC closes, though.  That's apparently the only limit that's
 * bypassable."): the goodbye CLEAR a quit sends is not held to the 10s
 * floor -- the field measured a 4s cooldown as enough, and both r47
 * field logs show a goodbye 4.5s after its predecessor landing.  The
 * value stays at r47's 4500ms (never under the measured 4s; the r46
 * log's goodbye at exactly 4000ms did not land).  The goodbye is the
 * clear the QUIT sends -- the pipe closes right behind it -- so the
 * loop's CLEAR want, the exit block's clear and the last-gasp's clear
 * ride this floor; a mid-session clear (the end of a track) is a
 * regular frame and rides the 10s floor. */
#define BP_RPC_CLOSE_GAP_MS 4500

/* r48: THE COVER-ONLY FRAME'S SLOT.  A cover landing changes nothing a
 * listener reads, and under the 10s floor every frame costs the next
 * one its wait: a cover frame at the first legal moment would hold a
 * pause made a second later for the whole floor.  So the cover-only
 * frame waits for a QUIET slot -- this long since the last send (two
 * floors) -- and leaves the first one after every frame to the user.
 * A pause, a seek or a new track meanwhile simply carries the cover
 * with it (one frame, the current state).  A cover that lands after a
 * quiet stretch goes out at once. */
#define BP_RPC_ART_GAP_MS  (2 * BP_RPC_MIN_GAP_MS)   /* two floors */

#define BP_RPC_TICK_MS      250   /* the drain loop's wait                   */
#define BP_RPC_BLANK_MS     450   /* r42: a blank sample holds this long
                                   * before clearing -- the between-tracks
                                   * gap never clears (one transition
                                   * frame); a real stop clears after it */
/* THE r45 LIVENESS TRUTH ("RPC is still very buggy.  Half of the time
 * RPC doesn't respond at all.  Are there more limits to RPC that
 * BranPlayer is forgetting?").  THE RESEARCH THIS ROUND (the official
 * docs + the reference client, discord/discord-rpc) found the r43
 * echo verifier was a FALSE-POSITIVE MACHINE on the real Discord:
 *   (a) the reference client NEVER treats a late reply as a dead pipe
 *       -- it writes a command and polls; a pipe is dead only when the
 *       OS says so (Read/Peek fail) or the server sends op-2 CLOSE;
 *   (b) the official docs document NO echo deadline at all -- the
 *       nonce is "unique string used once for replies from the
 *       server", nothing more;
 *   (c) the real Discord is an Electron app: every SET_ACTIVITY echo
 *       is a main-process -> renderer -> main-process round trip, and
 *       its latency rides the client's load -- the r43 bound (800ms,
 *       "the real server answers in ~100ms") was measured against the
 *       BENCH MOCK, which echoes instantly.  Two replies slower than
 *       800ms -- routine on a busy client -- and r43 declared the pipe
 *       a ZOMBIE, dropped it, and went DARK for the 30s flat backoff:
 *       the field's "half of the time RPC doesn't respond at all".
 * THE RULE NOW: a late echo is a LATE ECHO, never a verdict.  The
 * frame stays pending and re-sends at the next legal slot (idempotent
 * -- the same state, a fresh nonce).  The pipe is declared dead only
 * on EVIDENCE: an OS pipe error, a server CLOSE, or TOTAL inbound
 * silence (no echo, no ERROR, no Discord PING -- nothing at all) for
 * BP_RPC_SILENCE_MS while a send is outstanding: a server that reads
 * nothing and says nothing is indistinguishable from a dead one, and
 * a reconnect is the only rational answer.  A healthy-but-busy
 * Discord answers SOMETHING (its own periodic PING alone resets the
 * clock) and is never declared dead. */
#define BP_RPC_ECHO_MS      2000    /* the echo wait per send: bounded well
                                    * inside the 4s floor, so the wait can
                                    * never delay the next legal slot      */
#define BP_RPC_SILENCE_MS   10000   /* TOTAL inbound silence with a send
                                    * outstanding -> the pipe is dead     */
/* r48: THE DEAD LINE CAN NEVER LAND ON A RETRY SLOT.  The silence is
 * counted from the FIRST send after Discord's last word (the unanswered
 * streak -- see the loop), and under a 10s floor the r46 re-send of an
 * unanswered frame is due exactly BP_RPC_MIN_GAP_MS after it -- the
 * same instant a 10s dead line would expire.  Which of the two fired
 * first was a matter of loop ticks: on the bench the same swallowed
 * echo was re-sent on the same pipe in one run and the pipe dropped
 * for it in the next.  A send now gets the floor to be answered AND
 * the re-send at that slot gets its echo wait: the verdict is due only
 * after BP_RPC_DEAD_MS of the streak.  A pipe that says nothing at all
 * is dropped ~2s after its re-send's echo wait (bench A7: ~12s, where
 * r45's rule said ~10s); a pipe that answers, however late, is never
 * dropped.  BP_RPC_SILENCE_MS is the floor of the line (the knob). */
#define BP_RPC_DEAD_MS \
    ((BP_RPC_SILENCE_MS > BP_RPC_MIN_GAP_MS + BP_RPC_ECHO_MS) \
         ? BP_RPC_SILENCE_MS : BP_RPC_MIN_GAP_MS + BP_RPC_ECHO_MS)

/* THE r45 RECONNECT (the reference client's policy, discord-rpc
 * src/backoff.h: exponential with jitter, 0.5s -> 60s, RESET on every
 * successful READY).  The r38-r44 flat 30s came from a "2 connections
 * per minute" transport limit that the CURRENT official RPC page does
 * not document at all (the RPC page has no rate-limit section; the
 * only rate limit Discord documents for this path is the Game SDK's
 * "5 updates per 20 seconds" and the RPC CLOSE event code 4002 "Rate
 * limited").  Every mid-session pipe loss -- Discord resets its IPC
 * server on its own schedule -- cost the field a flat 30s of dark.
 * NOW: the first reconnect follows in ~1s, doubling to a 60s cap, so a
 * transient reset costs one second and a Discord that is truly down
 * is still polled gently.  A 4002 CLOSE (the documented rate-limit
 * verdict) backs off from the cap. */
#define BP_RPC_BACKOFF_MIN_MS  1000
#define BP_RPC_BACKOFF_MAX_MS  60000

#define BP_RPC_HS_MS       15000     /* handshake patience, EVERY attempt:
                                      * READY carries the user object, which
                                      * Discord's renderer supplies -- a
                                      * client still booting answers late,
                                      * and the r44 5s boot patience lost
                                      * the race every time both apps
                                      * launched together                */
#define BP_RPC_ABSENT_MS    10000    /* no discord-ipc at all: gentle poll */
#define BP_RPC_GASP_HS_MS   4000     /* the exit last-gasp handshake       */
#define BP_RPC_EXIT_ACK_MS  3000     /* wait for Discord's clear ACK (the
                                      * r44 700ms armed a last-gasp -- a
                                      * SECOND connection -- on every slow
                                      * answer; the goodbye wait outlasts
                                      * the echo wait by a second so a slow
                                      * answer keeps the goodbye on the
                                      * SAME pipe; r48: the 4.5s close
                                      * cooldown + this ack sit inside the 13s
                                      * join) */
#define BP_RPC_GASP_ACK_MS  3000     /* the gasp's ack wait                */

/* THE r45 BOUNDED ART HOLD.  r41 held a track's FIRST frame until the
 * cover upload's verdict -- unbounded, so a slow or unreachable host
 * (wininet's timeouts run 8s + 20s + 12s) held the presence DARK for
 * up to ~40s per track: the field's "doesn't respond at all" whenever
 * envs.sh was slow from their box.  NOW the hold is bounded: after
 * BP_RPC_ART_HOLD_MS the frame goes out with the default cover, and
 * the landed URL follows as ONE more frame in the next legal slot
 * (the floor keeps it legal).  A no-art or already-landed track is
 * never held. */
#define BP_RPC_ART_HOLD_MS 2000

/* THE r46 RIG TRACE ("The rig doesn't show much.  You need to add more
 * debug rpc to the log.").  BRAN_RPC_TRACE is defined by the RIG lanes
 * only (scripts/build_win_dev.sh: rig, rig_zd) -- every sample, every
 * want change, every hold decision and its reason, every send, every
 * inbound frame, every confirmation, and a STATE line every
 * BP_RPC_TRACE_MS.  The public and devship lanes compile the macro to
 * nothing, so none of these strings exist in the GitHub exe. */
#define BP_RPC_TRACE_MS 5000
#ifdef BRAN_RPC_TRACE
#define RPCLOG(...) stat_emit(__VA_ARGS__)
#else
#define RPCLOG(...) do {} while (0)
#endif
/* the UI-thread re-sample request (the truth poll's message) */
#define WM_RPC_RESAMPLE (WM_APP + 112)

/* art limits: the upload stash cap (a >8MB "cover" is almost certainly
 * a mis-tagged scan), the shrink threshold + target, the per-session
 * failure set, the worker timeouts.  (r39: the persistent cache and its
 * stale-age machinery are GONE -- every session uploads fresh.) */
#define BP_ART_MAX_BYTES   (8 * 1024 * 1024)
#define BP_ART_SHRINK_MIN  (1024 * 1024)   /* > this AND jpeg -> shrink    */
#define BP_ART_SHRINK_PX   512            /* the long side target         */
#define BP_ART_FAIL_MAX    16
#define BP_ART_TMO_CONN_MS 8000
#define BP_ART_TMO_SEND_MS 20000

/* the DOCUMENTED opcode table (discord-rpc src/rpc_connection.h) */
#define RPC_OP_HANDSHAKE 0
#define RPC_OP_FRAME     1
#define RPC_OP_CLOSE     2
#define RPC_OP_PING      3
#define RPC_OP_PONG      4

/* inbound scratch: PING payloads must be echoed whole; close/error
 * bodies logged to a sane cap.  Thread-owned (only the RPC thread
 * reads the pipe). */
#define RPC_INBUF 4096
static char g_rpc_in[RPC_INBUF];
static DWORD g_rpc_gle;         /* the last pipe error, for the log */
static volatile LONG g_rpc_gasp; /* the exit last-gasp is LIVE: its waits
                                  * run legally with g_rpc_run already 0 */

/* the UI-thread snapshot: everything a wire frame needs, PLUS the live
 * anchor.  pos_ms is the CONTENT position at tick_ms; while playing
 * the thread derives the true now-position as
 *      live_pos = pos_ms + (now - tick_ms) * rate
 * (so a send is exact however late it lands); while paused the
 * snapshot's pos simply IS the frozen truth (and the r41 envelope
 * carries no timestamps while paused -- the bar does not exist, so it
 * can never be wrong). */
typedef struct {
    int      valid;                 /* 0 = no activity (cleared) */
    int      playing;
    char     title[280];            /* UTF-8, JSON-escaped at build time */
    char     artist[280];           /* UTF-8; "" = omit the state line */
    char     album[280];            /* r44: the cover's hover text (TALB) */
    int64_t  pos_ms;                /* content position at tick_ms */
    int64_t  dur_ms;                /* content duration (ms), 0 unknown */
    double   rate;                  /* effective speed (1.0 = normal) */
    DWORD    tick_ms;               /* GetTickCount() at the sample */
    char     art_hash[65];          /* sha256 of the embedded cover, ""=none */
} bp_rpc_act_t;

/* the send-comparison key: two snapshots produce the same frame when
 * all of these match.  anchor_key is the wall-clock-invariant form of
 * (pos, tick): while playing pos advances exactly with the wall clock
 * scaled by rate (pos - tick*rate is constant across re-samples of the
 * same timeline), so the settle re-samples after a seek cost NOTHING
 * unless the pipeline landed somewhere else than the commit published
 * -- in which case the anchor moved and ONE corrective frame goes out. */
typedef struct {
    int      valid;
    int      playing;
    int64_t  anchor_key;
    int64_t  dur_ms;
    double   rate;
    int      art_gen;               /* 0 = default cover, else slot gen */
    char     title[280];
    char     artist[280];
    char     album[280];
    char     art_hash[65];
} bp_rpc_key_t;

static bp_rpc_act_t g_rpc_want;     /* latest wanted (UI thread writes) */
static bp_rpc_key_t g_rpc_have;     /* the key of the last SENT frame */
static int          g_rpc_have_any; /* any frame sent this connection */
static CRITICAL_SECTION g_rpc_cs;
static int             g_rpc_cs_init;
static HANDLE          g_rpc_evt;   /* kick: a new want / shutdown */
static HANDLE          g_rpc_thread;
static int             g_rpc_thread_alive;
static volatile LONG   g_rpc_run;
static int             g_rpc_writes;    /* rig census */
static int             g_rpc_conns;     /* rig census */
static int             g_rpc_sent_ever;  /* an activity ever hit the wire
                                          * this thread's life (the exit
                                          * last-gasp gate) -- thread-owned */
static int             g_rpc_attempt;    /* handshake attempts ever: #1 is
                                          * the boot (short patience), the
                                          * rest are reconnects (long)  */
static int             g_rpc_absent_logged;
static DWORD           g_rpc_last_send;    /* wire spacing (the cooldown) */
/* r45: THE LIVENESS STATE.  outstanding = a SET_ACTIVITY is on the wire
 * with no echo yet (the change stays pending).  last_inbound = the tick
 * of the LAST frame read from Discord of ANY kind (an echo, an ERROR, a
 * PING).  dead = the pipe was declared dead by the silence rule (the
 * exit path skips its clear attempt on it). */
static int             g_rpc_outstanding;  /* r45: a send awaits its echo */
static DWORD           g_rpc_last_inbound; /* r45: last frame FROM Discord */
static DWORD           g_rpc_silent_since; /* r48: the FIRST send after
                                            * Discord's last word -- the
                                            * unanswered streak the dead
                                            * line is counted from (a
                                            * re-send does not move it;
                                            * any inbound frame clears it) */
static int             g_rpc_dead;         /* r45: the silence rule fired */
static int             g_rpc_unacked_log;  /* r45: the nonce of the last
                                            * unacked send already logged
                                            * (one stat per nonce, not per
                                            * re-send) */
/* r45: the reconnect backoff (the reference client's exponential
 * policy): the NEXT delay after a pipe loss / handshake failure. */
static DWORD           g_rpc_backoff_ms;
static int             g_rpc_backoff_set;
/* r45: the bounded art hold -- the tick the CURRENT want's art verdict
 * began pending (0 = not holding). */
static DWORD           g_rpc_art_hold_since;
static int             g_rpc_art_hold_log;      /* r46: the expiry stat, once per hold */
/* r46: THE DEBOUNCE CLOCK -- the tick the picked key last MOVED.  The
 * send waits BP_RPC_DEBOUNCE_MS from THAT tick (latest-wins: a change
 * inside the window re-arms it), instead of the r45 one-shot flag. */
static DWORD           g_rpc_change_tick;
static int             g_rpc_prev_set;
static bp_rpc_key_t    g_rpc_prev_key;          /* the last picked key */
/* r46: the truth poll's bookkeeping (one re-sample request per tick) */
static DWORD           g_rpc_truth_req_tick;
static DWORD           g_rpc_clear_tick;   /* an explicit clear (close/stop/off): the "player started, want is blank" direction is INTENTIONAL for 1.5s after it -- the player's own teardown follows the clear */
static volatile LONG   g_rpc_goodbye;    /* r48: the pending clear is the GOODBYE (a quit / an RPC-off) -- it rides BP_RPC_CLOSE_GAP_MS; a valid want clears it */
static int             g_rpc_clear_stat;        /* the r41 goodbye-wait stat, once per goodbye whichever path delivers it (the loop's hold, or the exit block) */
static DWORD           g_rpc_trace_tick;        /* the 5s STATE line */
static DWORD           g_rpc_truth_fixes;       /* census: corrections asked */
/* r45: THE LATE-ECHO CREDIT.  A re-send of an unchanged want carries
 * a fresh nonce but the SAME key; an echo for ANY nonce sent for that
 * key confirms it.  out_min..out_max is the nonce range sent since the
 * outstanding key was set; the drains copy every op-1 echo's nonce into
 * g_rpc_echo_nonce and the loop credits it.  (Without this, a Discord
 * answering in >2s would never be "confirmed" and the client would
 * re-send the same state every slot forever.) */
static int             g_rpc_out_min, g_rpc_out_max;
static bp_rpc_key_t    g_rpc_out_key;
static int             g_rpc_out_key_set;
static char            g_rpc_echo_nonce[48];   /* the last drained echo */
/* the art slot: the landed upload URL for the CURRENT track's art (the
 * only URL state that survives the r39 no-cache round).  gen bumps on
 * every post so the thread re-sends even when want itself did not move.
 * A track change or a reload replaces it with a fresh upload -- the
 * field's "reload and it appears", guaranteed instead of lucky. */
typedef struct {
    char     hash[65];
    char     url[256];
    int      gen;
} bp_art_slot_t;
static DWORD           g_rpc_blank_since;  /* r42: the transition
                                            * debounce clock -- a session
                                            * ended; the clear publishes
                                            * only if nothing new opens
                                            * within BP_RPC_BLANK_MS */
static bp_art_slot_t g_art_slot;

/* the session failure set (hosts that said no do not get hammered on
 * every track skip -- the default cover serves instead) */
static char g_art_failed[BP_ART_FAIL_MAX][65];
static int  g_art_failed_n;

/* the upload queue: item = the worker's live job, pending = the
 * latest-wins overflow slot (a track skip during an upload). */
typedef struct {
    int      state;                 /* 0 empty, 1 queued, 2 busy */
    char     hash[65];
    uint8_t *bytes;                 /* owned by the slot */
    int      size;
} bp_art_item_t;
static bp_art_item_t g_art_item;
static bp_art_item_t g_art_pending;
static volatile LONG g_art_abandoned;  /* r42: a quit left the art worker
                                        * inside wininet owning its own
                                        * buffer -- the process must end
                                        * hard (no DLL detach under a
                                        * live wininet call) */
static HANDLE        g_art_evt;
static HANDLE        g_art_thread;
static volatile LONG g_art_run;
static volatile LONG g_art_gen;     /* bumped on every art install */

/* the seek-settle window (armed by the seek commit, drained by the
 * anim timer): re-sample the anchor a few times so the RPC bar lands
 * wherever the seek pipeline ACTUALLY lands, not where the commit
 * predicted. */
static DWORD g_rpc_settle_until;
static DWORD g_rpc_settle_next;

/* ---- small utilities ---------------------------------------------------- */

/* wall-clock unix ms (the timestamp domain Discord renders from) */
static int64_t rpc_wall_ms(void) {
    FILETIME ft;
    GetSystemTimeAsFileTime(&ft);
    ULARGE_INTEGER u;
    u.LowPart  = ft.dwLowDateTime;
    u.HighPart = ft.dwHighDateTime;
    return (int64_t)(u.QuadPart / 10000) - 11644473600000LL;
}

/* ---- the r45 reconnect backoff (the reference client's policy) ----------
 * rpc_backoff_next() doubles the delay each call (1s -> 60s cap);
 * rpc_backoff_reset() returns to the floor -- called on every READY.
 * rpc_backoff_sleep() sleeps one delay in 250ms steps (shutdown-aware)
 * with +-20% jitter, and returns the delay it used for the stat. */
static void rpc_backoff_reset(void) { g_rpc_backoff_set = 0; }

static DWORD rpc_backoff_next(void) {
    DWORD d = g_rpc_backoff_set ? g_rpc_backoff_ms * 2
                                : BP_RPC_BACKOFF_MIN_MS;
    if (d > BP_RPC_BACKOFF_MAX_MS) d = BP_RPC_BACKOFF_MAX_MS;
    g_rpc_backoff_ms = d;
    g_rpc_backoff_set = 1;
    return d;
}

static DWORD rpc_backoff_sleep(DWORD ms) {
    int r = (int)(GetTickCount() & 0xFF) - 128;      /* -128..127   */
    long j = (long)ms * r / 128 / 5;                 /* +-20% of ms */
    long d = (long)ms + j;
    if (d < 250) d = 250;
    for (int i = 0; i < (int)(d / 250) + 1 && g_rpc_run; i++) Sleep(250);
    return (DWORD)d;
}

/* the server hung up with a CLOSE: pull the documented close-event code
 * out of the body (a 4002 "Rate limited" parks the backoff at its cap
 * -- the ONE rate-limit verdict the RPC docs document). */
static void rpc_note_close(const char *body) {
    const char *p = strstr(body, "\"code\":");
    if (!p) return;
    int code = atoi(p + 7);
    if (code == 4002) {
        g_rpc_backoff_ms = BP_RPC_BACKOFF_MAX_MS;
        g_rpc_backoff_set = 1;
    }
}

/* r45: copy the nonce out of a drained op-1 frame (an ERROR echo is
 * never a credit: it stays empty).  Called by both drains. */
static void rpc_note_echo_nonce(const char *body) {
    g_rpc_echo_nonce[0] = 0;
    if (strstr(body, "\"evt\":\"ERROR")) return;
    const char *p = strstr(body, "\"nonce\":\"");
    if (!p) return;
    p += 9;
    int i = 0;
    while (p[i] && p[i] != '"' && i < (int)sizeof g_rpc_echo_nonce - 1) i++;
    memcpy(g_rpc_echo_nonce, p, (size_t)i);
    g_rpc_echo_nonce[i] = 0;
}

/* r45: credit a LATE echo -- the drained nonce falls inside the range
 * sent for the outstanding key -> that key is CONFIRMED (the sends
 * after the first carried the same state). */
static void rpc_credit_late_echo(void) {
    if (!g_rpc_outstanding || !g_rpc_out_key_set || !g_rpc_echo_nonce[0])
        return;
    int n = atoi(g_rpc_echo_nonce);
    g_rpc_echo_nonce[0] = 0;
    if (n < g_rpc_out_min || n > g_rpc_out_max) return;
    g_rpc_outstanding = 0;
    g_rpc_unacked_log = 0;
    g_rpc_have = g_rpc_out_key;         /* CONFIRMED by the late echo */
    g_rpc_have_any = 1;
    if (g_rpc_have.valid)
        stat_emit("rpc: activity %s '%s' (late echo credited, nonce %d)",
                  g_rpc_have.playing ? "PLAYING" : "PAUSED",
                  g_rpc_have.title, n);
    else
        stat_emit("rpc: activity CLEARED (late echo credited, nonce %d)",
                  n);
}

/* ---------------------------------------------------------------------------
 * SHA-256 (FIPS 180-4), compact -- the art dedupe key.  A collision serves
 * the wrong cached URL; the birthday math at 256-bit is beyond concern;
 * the cache key is a pure function of the cover bytes.
 * ------------------------------------------------------------------------ */
typedef struct {
    uint32_t h[8];
    uint64_t len;
    uint8_t  buf[64];
    int      buflen;
} bp_sha_t;

static void bp_sha_init(bp_sha_t *s) {
    static const uint32_t k[8] = {
        0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
        0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u };
    for (int i = 0; i < 8; i++) s->h[i] = k[i];
    s->len = 0; s->buflen = 0;
}

#define BP_ROTR(x,n) (((x) >> (n)) | ((x) << (32 - (n))))

static void bp_sha_block(bp_sha_t *s, const uint8_t *p) {
    static const uint32_t kk[64] = {
        0x428a2f98u,0x71374491u,0xb5c0fbcfu,0xe9b5dba5u,0x3956c25bu,
        0x59f111f1u,0x923f82a4u,0xab1c5ed5u,0xd807aa98u,0x12835b01u,
        0x243185beu,0x550c7dc3u,0x72be5d74u,0x80deb1feu,0x9bdc06a7u,
        0xc19bf174u,0xe49b69c1u,0xefbe4786u,0x0fc19dc6u,0x240ca1ccu,
        0x2de92c6fu,0x4a7484aau,0x5cb0a9dcu,0x76f988dau,0x983e5152u,
        0xa831c66du,0xb00327c8u,0xbf597fc7u,0xc6e00bf3u,0xd5a79147u,
        0x06ca6351u,0x14292967u,0x27b70a85u,0x2e1b2138u,0x4d2c6dfcu,
        0x53380d13u,0x650a7354u,0x766a0abbu,0x81c2c92eu,0x92722c85u,
        0xa2bfe8a1u,0xa81a664bu,0xc24b8b70u,0xc76c51a3u,0xd192e819u,
        0xd6990624u,0xf40e3585u,0x106aa070u,0x19a4c116u,0x1e376c08u,
        0x2748774cu,0x34b0bcb5u,0x391c0cb3u,0x4ed8aa4au,0x5b9cca4fu,
        0x682e6ff3u,0x748f82eeu,0x78a5636fu,0x84c87814u,0x8cc70208u,
        0x90befffau,0xa4506cebu,0xbef9a3f7u,0xc67178f2u };
    uint32_t w[64];
    for (int i = 0; i < 16; i++)
        w[i] = ((uint32_t)p[i*4] << 24) | ((uint32_t)p[i*4+1] << 16)
             | ((uint32_t)p[i*4+2] << 8) | (uint32_t)p[i*4+3];
    for (int i = 16; i < 64; i++) {
        uint32_t s0 = BP_ROTR(w[i-15],7) ^ BP_ROTR(w[i-15],18) ^ (w[i-15] >> 3);
        uint32_t s1 = BP_ROTR(w[i-2],17) ^ BP_ROTR(w[i-2],19) ^ (w[i-2] >> 10);
        w[i] = w[i-16] + s0 + w[i-7] + s1;
    }
    uint32_t a=s->h[0], b=s->h[1], c=s->h[2], d=s->h[3];
    uint32_t e=s->h[4], f=s->h[5], g=s->h[6], h=s->h[7];
    for (int i = 0; i < 64; i++) {
        uint32_t S1 = BP_ROTR(e,6) ^ BP_ROTR(e,11) ^ BP_ROTR(e,25);
        uint32_t ch = (e & f) ^ (~e & g);
        uint32_t t1 = h + S1 + ch + kk[i] + w[i];
        uint32_t S0 = BP_ROTR(a,2) ^ BP_ROTR(a,13) ^ BP_ROTR(a,22);
        uint32_t mj = (a & b) ^ (a & c) ^ (b & c);
        uint32_t t2 = S0 + mj;
        h=g; g=f; f=e; e=d+t1; d=c; c=b; b=a; a=t1+t2;
    }
    s->h[0]+=a; s->h[1]+=b; s->h[2]+=c; s->h[3]+=d;
    s->h[4]+=e; s->h[5]+=f; s->h[6]+=g; s->h[7]+=h;
}

static void bp_sha_update(bp_sha_t *s, const uint8_t *p, size_t n) {
    s->len += (uint64_t)n * 8;
    while (n > 0) {
        int take = 64 - s->buflen;
        if ((size_t)take > n) take = (int)n;
        memcpy(s->buf + s->buflen, p, (size_t)take);
        s->buflen += take;
        p += take; n -= take;
        if (s->buflen == 64) { bp_sha_block(s, s->buf); s->buflen = 0; }
    }
}

static void bp_sha_final(bp_sha_t *s, uint8_t out[32]) {
    uint64_t bits = s->len;
    uint8_t pad = 0x80;
    bp_sha_update(s, &pad, 1);
    pad = 0;
    while (s->buflen != 56) bp_sha_update(s, &pad, 1);
    uint8_t lenb[8];
    for (int i = 0; i < 8; i++) lenb[i] = (uint8_t)(bits >> (56 - i * 8));
    memcpy(s->buf + 56, lenb, 8);   /* the length bytes close the last block */
    bp_sha_block(s, s->buf);
    s->buflen = 0;
    for (int i = 0; i < 8; i++) {
        out[i*4]   = (uint8_t)(s->h[i] >> 24);
        out[i*4+1] = (uint8_t)(s->h[i] >> 16);
        out[i*4+2] = (uint8_t)(s->h[i] >> 8);
        out[i*4+3] = (uint8_t)(s->h[i]);
    }
}

/* sha256 -> 64-char lowercase hex into out[65] */
static void bp_sha256_hex(const uint8_t *p, int n, char *out /*[65]*/) {
    bp_sha_t s;
    uint8_t d[32];
    bp_sha_init(&s);
    bp_sha_update(&s, p, (size_t)n);
    bp_sha_final(&s, d);
    static const char hx[] = "0123456789abcdef";
    for (int i = 0; i < 32; i++) {
        out[i*2]   = hx[d[i] >> 4];
        out[i*2+1] = hx[d[i] & 15];
    }
    out[64] = 0;
}

/* ---- the frame writer (r36 wire floor) ------------------------------------ */

static int rpc_send_frame(HANDLE h, int op, const char *json) {
    int len = (int)strlen(json);
    if (len < 0 || len > 0x00FFFFFF) return 0;
    char buf[4096];
    if (len + 8 > (int)sizeof buf) return 0;   /* our payloads are small */
    buf[0] = (char)(op & 0xFF);         buf[1] = (char)((op >> 8) & 0xFF);
    buf[2] = (char)((op >> 16) & 0xFF); buf[3] = (char)((op >> 24) & 0xFF);
    buf[4] = (char)(len & 0xFF);        buf[5] = (char)((len >> 8) & 0xFF);
    buf[6] = (char)((len >> 16) & 0xFF);buf[7] = (char)((len >> 24) & 0xFF);
    memcpy(buf + 8, json, (size_t)len);
    DWORD wr = 0;
    int ok = WriteFile(h, buf, (DWORD)len + 8, &wr, NULL)
             && wr == (DWORD)len + 8;
    if (!ok) g_rpc_gle = GetLastError();
    return ok;
}

/* read one inbound frame's header; returns the op via *op_out and the
 * length, or -1 when the pipe is gone. */
static int rpc_read_hdr(HANDLE h, int *op_out) {
    char hdr[8];
    DWORD rd = 0;
    if (!ReadFile(h, hdr, 8, &rd, NULL) || rd != 8) {
        g_rpc_gle = GetLastError();
        return -1;
    }
    int len = (int)((unsigned char)hdr[4] | ((unsigned char)hdr[5] << 8)
                    | ((unsigned char)hdr[6] << 16)
                    | ((unsigned char)hdr[7] << 24));
    int op  = (int)((unsigned char)hdr[0] | ((unsigned char)hdr[1] << 8)
                    | ((unsigned char)hdr[2] << 16)
                    | ((unsigned char)hdr[3] << 24));
    if (len < 0 || len > 1 << 20) {
        g_rpc_gle = ERROR_HANDLE_EOF;
        return -1;
    }
    *op_out = op;
    return len;
}

/* drain one inbound frame BODY into g_rpc_in (whole if it fits -- a
 * PONG must echo the PING payload verbatim; oversize bodies are drained
 * in chunks through a scratch and only their head kept for the log).
 * 0 when the pipe is gone. */
static int rpc_read_body(HANDLE h, int len) {
    int got = 0;
    char chunk[1024];
    while (len > 0) {
        char  *dst;
        DWORD  want, rd = 0;
        if (got < RPC_INBUF - 1) {
            int space = RPC_INBUF - 1 - got;
            want = (DWORD)(space < len ? space : len);
            dst = g_rpc_in + got;
        } else {
            want = len > (int)sizeof chunk ? (DWORD)sizeof chunk
                                           : (DWORD)len;
            dst = chunk;
        }
        if (!ReadFile(h, dst, want, &rd, NULL) || rd == 0) {
            g_rpc_gle = GetLastError();
            return 0;
        }
        if (dst == g_rpc_in + got) got += (int)rd;  /* head: kept     */
        len -= (int)rd;                             /* tail: dropped */
    }
    g_rpc_in[got] = 0;
    return 1;
}

/* drain inbound frames without blocking and handle each per the real
 * opcode table: op-3 PING -> op-4 PONG (same payload), op-2 CLOSE ->
 * logged + declared lost, op-1 ERROR events logged, echoes and PONGs
 * consumed.  0 ONLY for a dead pipe. */
static int rpc_drain(HANDLE h) {
    for (;;) {
        DWORD avail = 0;
        if (!PeekNamedPipe(h, NULL, 0, NULL, &avail, NULL)) {
            g_rpc_gle = GetLastError();
            return 0;
        }
        if (avail < 8) return 1;
        int op = 0;
        int len = rpc_read_hdr(h, &op);
        if (len < 0) return 0;
        if (!rpc_read_body(h, len)) return 0;
        g_rpc_last_inbound = GetTickCount();   /* r45: the pipe SAID something */
        g_rpc_silent_since = 0;                /* r48: the streak ends */
        RPCLOG("rpc: inbound op=%d len=%d '%.120s'", op, len, g_rpc_in);
        if (op == RPC_OP_PING) {
            if (!rpc_send_frame(h, RPC_OP_PONG, g_rpc_in)) return 0;
        } else if (op == RPC_OP_CLOSE) {
            stat_emit("rpc: server CLOSE '%.180s'", g_rpc_in);
            rpc_note_close(g_rpc_in);          /* r45: a 4002 parks the backoff */
            g_rpc_gle = ERROR_PIPE_NOT_CONNECTED;
            return 0;                            /* Discord hung up */
        } else if (op == RPC_OP_FRAME) {
            rpc_note_echo_nonce(g_rpc_in);   /* r45: a late echo's nonce */
            if (strstr(g_rpc_in, "\"evt\":\"ERROR"))
                stat_emit("rpc: server ERROR '%.180s'", g_rpc_in);
        }
    }
}

/* THE r38 EXIT ACK (root cause #3): drain frames for up to timeout_ms
 * looking for a command reply that carries needle (the exit clear's
 * nonce -- Discord answers every SET_ACTIVITY with the echoed nonce).
 * PINGs are answered on the way through; a CLOSE is a dead pipe.  1
 * when the ack arrived (Discord PROCESSED the clear), 0 on timeout or
 * a dead pipe -- a pipe that takes bytes but never answers is exactly
 * the zombie the last-gasp exists for. */
static int rpc_drain_scan(HANDLE h, const char *needle,
                          DWORD timeout_ms) {
    DWORD t0 = GetTickCount();
    for (;;) {
        DWORD avail = 0;
        if (!PeekNamedPipe(h, NULL, 0, NULL, &avail, NULL)) {
            g_rpc_gle = GetLastError();
            return 0;
        }
        if (avail >= 8) {
            int op = 0;
            int len = rpc_read_hdr(h, &op);
            if (len < 0) return 0;
            if (!rpc_read_body(h, len)) return 0;
            g_rpc_last_inbound = GetTickCount();   /* r45 */
            g_rpc_silent_since = 0;                /* r48 */
            RPCLOG("rpc: inbound (scan) op=%d len=%d '%.120s'", op, len, g_rpc_in);
            if (op == RPC_OP_PING) {
                if (!rpc_send_frame(h, RPC_OP_PONG, g_rpc_in)) return 0;
            } else if (op == RPC_OP_CLOSE) {
                stat_emit("rpc: server CLOSE '%.180s'", g_rpc_in);
                rpc_note_close(g_rpc_in);          /* r45 */
                g_rpc_gle = ERROR_PIPE_NOT_CONNECTED;
                return 0;
            } else if (op == RPC_OP_FRAME) {
                rpc_note_echo_nonce(g_rpc_in);   /* r45 */
                if (strstr(g_rpc_in, "\"evt\":\"ERROR")) {
                    /* r44: an ERROR echo carries the nonce TOO -- a
                     * needle match inside an ERROR frame is a REJECTION,
                     * not a confirmation (the server answered, but the
                     * update was refused: an over-long field, a bad
                     * asset... the clamp should make this unreachable;
                     * the discrimination is the safeguard that would
                     * catch whatever slips past it).  -1 = rejected. */
                    if (strstr(g_rpc_in, needle)) return -1;
                    stat_emit("rpc: server ERROR '%.180s'", g_rpc_in);
                }
                if (strstr(g_rpc_in, needle)) return 1;
            }
        }
        if (GetTickCount() - t0 > timeout_ms) return 0;
        Sleep(25);
    }
}

/* r46: A WAIT THE PIPE SURVIVES.  The cooldown and debounce waits run in
 * <=BP_RPC_TICK_MS slices with the pipe DRAINED between slices -- a PING
 * is answered, a server CLOSE is seen, a late echo is credited, and any
 * kick (a new want, a stop, the quit) ends the wait early.  Returns 0
 * only for a dead pipe.  The caller loops back to the top of the machine
 * afterwards and RE-PICKS: the wait never "delivers" the frame it was
 * waiting for -- the next decision is made from the state as of then
 * (rule 1 by construction). */
static int rpc_wait_slices(HANDLE h, DWORD ms) {
    DWORD t0 = GetTickCount();
    for (;;) {
        DWORD el = GetTickCount() - t0;
        if (el >= ms) return 1;
        DWORD slice = ms - el;
        if (slice > BP_RPC_TICK_MS) slice = BP_RPC_TICK_MS;
        DWORD w = WaitForSingleObject(g_rpc_evt, slice);
        if (!rpc_drain(h)) return 0;
        rpc_credit_late_echo();
        if (w == WAIT_OBJECT_0) return 1;         /* a kick: re-decide now */
        if (GetTickCount() - t0 >= ms) return 1;
    }
}

/* read the handshake reply, bounded (r36 truthful parser: op 1 +
 * "evt":"READY" is the only success; ERROR/CLOSE are logged as what
 * they are; a PING mid-handshake is answered while waiting).  r45: ONE
 * patience (BP_RPC_HS_MS) for every attempt -- READY's user object
 * comes from Discord's renderer, so a client still booting answers
 * late. */
static int rpc_read_ready(HANDLE h, DWORD timeout_ms) {
    DWORD t0 = GetTickCount();
    for (;;) {
        /* shutdown aborts a patient wait mid-handshake: the quit path
         * must never wait out a 15s reconnect patience to join the
         * thread.  THE ONE EXCEPTION is the exit LAST GASP, which runs
         * entirely AFTER g_rpc_run fell -- its flag keeps the wait
         * alive (the r38 bench caught the first draft aborting the
         * gasp's own handshake in flight). */
        if (!g_rpc_run && !g_rpc_gasp) return 0;
        DWORD avail = 0;
        if (!PeekNamedPipe(h, NULL, 0, NULL, &avail, NULL)) {
            g_rpc_gle = GetLastError();
            return 0;
        }
        if (avail >= 8) {
            int op = 0;
            int len = rpc_read_hdr(h, &op);
            if (len < 0) return 0;
            if (!rpc_read_body(h, len)) return 0;
            g_rpc_last_inbound = GetTickCount();   /* r45 */
            g_rpc_silent_since = 0;                /* r48 */
            if (op == RPC_OP_PING) {
                if (!rpc_send_frame(h, RPC_OP_PONG, g_rpc_in)) return 0;
            } else if (op == RPC_OP_CLOSE) {
                /* r45: a CLOSE at the handshake is a VERDICT (4000
                 * invalid client id / 4002 rate limited / 4004 invalid
                 * version) -- the code rides the stat and a 4002 parks
                 * the backoff at its cap */
                stat_emit("rpc: server CLOSE at handshake '%.180s'",
                          g_rpc_in);
                rpc_note_close(g_rpc_in);
                return 0;
            } else if (op == RPC_OP_FRAME) {
                if (strstr(g_rpc_in, "\"evt\":\"READY\"")) return 1;
                if (strstr(g_rpc_in, "\"evt\":\"ERROR")) {
                    stat_emit("rpc: server ERROR '%.180s'", g_rpc_in);
                    return 0;
                }
            }
        }
        if (GetTickCount() - t0 > timeout_ms) return 0;
        Sleep(25);
    }
}

/* connect to the first live discord-ipc-N (N = 0..9); ERROR_PIPE_BUSY
 * gets a WaitNamedPipeW + one retry. */
static HANDLE rpc_connect(void) {
    for (int n = 0; n < 10; n++) {
        wchar_t path[64];
        _snwprintf(path, 64, L"\\\\.\\pipe\\discord-ipc-%d", n);
        HANDLE h = CreateFileW(path, GENERIC_READ | GENERIC_WRITE,
                               0, NULL, OPEN_EXISTING,
                               SECURITY_SQOS_PRESENT | SECURITY_IDENTIFICATION,
                               NULL);
        if (h != INVALID_HANDLE_VALUE) {
            RPCLOG("rpc: pipe open discord-ipc-%d", n);
            return h;
        }
        if (GetLastError() == ERROR_PIPE_BUSY) {
            if (WaitNamedPipeW(path, 500)) {
                h = CreateFileW(path, GENERIC_READ | GENERIC_WRITE,
                                0, NULL, OPEN_EXISTING,
                                SECURITY_SQOS_PRESENT | SECURITY_IDENTIFICATION,
                                NULL);
                if (h != INVALID_HANDLE_VALUE) return h;
            }
        }
    }
    return INVALID_HANDLE_VALUE;
}

/* JSON-escape src into dst (dst always NUL-terminated; truncation-safe) */
static void rpc_json_escape(const char *src, char *dst, int cap) {
    int o = 0;
    for (const unsigned char *p = (const unsigned char *)src;
         *p && o < cap - 8; p++) {
        unsigned char c = *p;
        if (c == '"' || c == '\\') {
            dst[o++] = '\\'; dst[o++] = (char)c;
        } else if (c == '\n') { dst[o++] = '\\'; dst[o++] = 'n'; }
        else if (c == '\r') { dst[o++] = '\\'; dst[o++] = 'r'; }
        else if (c == '\t') { dst[o++] = '\\'; dst[o++] = 't'; }
        else if (c < 0x20) {
            o += _snprintf(dst + o, 8, "\\u%04x", c);
        } else {
            dst[o++] = (char)c;      /* UTF-8 passes through untouched */
        }
    }
    dst[o] = 0;
}

/* ---- the envelope (r41: THE ONE-FRAME PROTOCOL) ----------------------------
 * THE r37 MATH (kept, playing only): everything is computed AT SEND TIME
 * from the live anchor, so a debounced or cooldown-held frame lands
 * pixel-exact whenever it goes out.
 *   live_pos = pos + (now - tick) * rate
 *   elapsed  = live_pos / rate          (bar-time: the label runs with rate)
 *   start    = wall_ms() - elapsed
 *   end      = start + dur / rate       (the bar's full width follows rate)
 * While PLAYING the frame carries (start,end): Discord renders the
 * moving bar itself from the absolutes -- no refresh calls needed, the
 * bar is always right.  While PAUSED the frame carries NO timestamps
 * at all: the bar does not exist while paused ("completely freeze the
 * bar (or get rid of the bar)" -- the field's own option), so it can
 * never creep, never be wrong, and the paused wire makes ZERO calls
 * ("it doesn't call discord for nothing").  On UNPAUSE one frame with
 * a fresh anchor re-creates the bar, correct by construction -- and
 * because the paused wire was silent, the resume's limiter window is
 * always near-empty, so the unpause ALWAYS registers (the r39/r40
 * complaint's root cause was the pause heartbeat spending the budget
 * that the resume needed).
 * THE STATE LINE (r41): the artist ONCE while playing (an omitted key
 * when there is none -- prints nothing; a zero-width space would
 * render an invisible line and invite renderer quirks), "Paused" when
 * paused.  large_text (the hover text) is GONE -- the r39 envelope
 * printed the artist TWICE (state + hover), the field's "two lines of
 * the same artist".  THE NAME KEY IS GONE (r36; "name":"BranPlayer"
 * rendered into the description slot when state was absent); the
 * header keeps rendering the portal app name.
 * ------------------------------------------------------------------------- */
/* r44: THE FIELD CLAMP.  Discord's activity fields are documented as
 * strings the SDKs validate to 2..128 characters (the binding era:
 * "set_activity() now raises ActivityError when state or details is
 * outside 2 to 128 characters") -- a longer field makes the SERVER
 * REJECT the whole update.  Our tags run to 511 bytes, so every field
 * is clamped to 128 BYTES at the envelope, cut at a UTF-8 boundary
 * (never mid-sequence: back off to a lead byte, and never split a
 * surrogate).  A 128-byte UTF-8 cut can shorten to fewer *characters*
 * than 128 -- always legal -- and the 2-char minimum is met by any
 * field we bother to send. */
static void rpc_clamp_u8(const char *src, char *dst, int cap) {
    int n = (int)strlen(src);
    if (n <= cap) { memcpy(dst, src, (size_t)n + 1); return; }
    /* walk WHOLE UTF-8 characters while they fit inside cap -- a
     * sequence is included only when its last byte lands inside the
     * budget, so a cut never splits a character */
    int cut = 0, used = 0;
    while (used < cap && src[used]) {
        unsigned char lead = (unsigned char)src[used];
        int seq = lead >= 0xF0 ? 4 : lead >= 0xE0 ? 3
                : lead >= 0xC0 ? 2 : 1;
        if (used + seq > cap) break;    /* the whole char will not fit */
        used += seq;
        cut = used;
    }
    memcpy(dst, src, (size_t)cut);
    dst[cut] = 0;
    /* trim a trailing space from the cut (cosmetic) */
    while (cut > 0 && dst[cut-1] == ' ') dst[--cut] = 0;
}

static int rpc_send_activity(HANDLE h, const bp_rpc_act_t *a, int nonce,
                             const char *art_url) {
    if (!a->valid) {
        char json[256];
        int n = _snprintf(json, sizeof json,
            "{\"cmd\":\"SET_ACTIVITY\",\"nonce\":\"%d\","
            "\"args\":{\"pid\":%lu,\"activity\":null}}",
            nonce, (unsigned long)GetCurrentProcessId());
        if (n <= 0 || n >= (int)sizeof json) return 0;
        return rpc_send_frame(h, RPC_OP_FRAME, json);
    }
    /* r44: every field is CLAMPED to Discord's documented 2..128
     * characters (a longer field makes the server reject the update
     * -- the r44 safeguard) before escaping */
    char t_c[132], al_c[132];
    rpc_clamp_u8(a->title,  t_c,  128);
    rpc_clamp_u8(a->album,  al_c, 128);   /* (the state is clamped below,
                                           * COMPOSED -- the r45 fix) */
    char esc_t[300], esc_al[300];
    rpc_json_escape(t_c, esc_t, sizeof esc_t);
    rpc_json_escape(al_c, esc_al, sizeof esc_al);
    /* THE r44 STATE LINE: the artist survives the pause, joined by a
     * plain ASCII hyphen -- "Artist - Paused" (the field's order: no
     * em dashes; the r42 "--" read as one).  While playing: the
     * artist alone (omitted when the file carries none -- an omitted
     * key prints NOTHING).  While PAUSED: "Artist - Paused", and
     * "Paused" alone without an artist.  (Discord's layout gives the
     * activity exactly two text lines -- details + state -- so
     * Title/Artist/Paused compresses to title on line one, artist +
     * Paused sharing line two.) */
    /* r45: THE STATE IS COMPOSED FIRST, THEN CLAMPED.  The r44 clamp
     * ran on the artist alone and THEN appended " - Paused" -- a
     * 128-byte artist became a 137-byte paused state, a frame Discord
     * rejects.  The r44 bench never saw it (the mp3 parked at EOF under
     * wine, so the pause frame never landed); the r45 fake-wave bench
     * landed it and the mock's 2..128 validation caught it (A8).  A
     * state under 2 characters is omitted (the documented minimum). */
    char state_raw[600];
    if (a->playing)          snprintf(state_raw, sizeof state_raw, "%s",
                                      a->artist);
    else if (a->artist[0])   snprintf(state_raw, sizeof state_raw,
                                      "%s - Paused", a->artist);
    else                     snprintf(state_raw, sizeof state_raw, "Paused");
    char s_c[132];
    rpc_clamp_u8(state_raw, s_c, 128);
    char esc_s[300];
    rpc_json_escape(s_c, esc_s, sizeof esc_s);
    char state_part[680];
    if (s_c[0] && s_c[1])
        _snprintf(state_part, sizeof state_part, ",\"state\":\"%s\"", esc_s);
    else
        state_part[0] = 0;
    /* r46: THE 2-CHARACTER MINIMUM, EVERYWHERE.  Music Presence's field
     * record: "Fixed an issue with the Discord status not updating when
     * the artist name, song title or album name is a single unicode
     * character ... Discord requiring the text to be 2 characters or
     * longer" -- a frame carrying a 1-character field does not just lose
     * that field, the WHOLE UPDATE is refused and the profile keeps the
     * previous activity.  r45 guarded the state alone.  details and
     * large_text are guarded the same way now: under 2 characters, the
     * key is omitted (every one of them is optional in the schema). */
    char details_part[320];
    if (t_c[0] && t_c[1])
        _snprintf(details_part, sizeof details_part,
                  ",\"details\":\"%s\"", esc_t);
    else
        details_part[0] = 0;
    /* THE r41 BAR: timestamps ride ONLY while playing.  The bar is
     * Discord's own rendering of absolute (start,end) -- while playing
     * it moves itself, pixel-exact, no refresh calls needed; while
     * paused the keys are OMITTED and the bar simply does not exist --
     * completely frozen by absence, never inaccurate (the field's
     * "get rid of the bar, then show the bar WHEN unpaused" option).
     * On unpause ONE frame re-anchors and the bar reappears correct. */
    char ts_part[160];
    ts_part[0] = 0;
    if (a->playing) {
        double rate = a->rate > 0.05 ? a->rate : 1.0;
        DWORD now = GetTickCount();
        double live = (double)a->pos_ms
                    + (double)(int64_t)(now - a->tick_ms) * rate;
        if (live < 0) live = 0;
        double elapsed = live / rate;
        if (a->dur_ms > 0) {
            double dur_s = (double)a->dur_ms / rate;
            if (elapsed > dur_s) elapsed = dur_s;
            int64_t start = rpc_wall_ms() - (int64_t)elapsed;
            if (start < 0) start = 0;
            _snprintf(ts_part, sizeof ts_part,
                      ",\"timestamps\":{\"start\":%lld,\"end\":%lld}",
                      (long long)start,
                      (long long)(start + (int64_t)dur_s));
        } else {
            int64_t start = rpc_wall_ms() - (int64_t)elapsed;
            if (start < 0) start = 0;
            _snprintf(ts_part, sizeof ts_part,
                      ",\"timestamps\":{\"start\":%lld}",
                      (long long)start);
        }
    }
    /* THE r44 COVER HOVER: large_text returns as the ALBUM name
     * ("when hovering over the large_image it should show the album
     * name") -- the artist is NOT repeated (the r41 dedupe holds:
     * the artist prints once, in the state line); the album tag is
     * its own fact and the hover is its home.  No album tag = the
     * key stays omitted (the hover prints nothing). */
    char esc_img[600];
    rpc_json_escape(art_url, esc_img, sizeof esc_img);
    char large_text_part[340];
    _snprintf(large_text_part, sizeof large_text_part,
              (al_c[0] && al_c[1]) ? ",\"large_text\":\"%s\"" : "",
              esc_al);
    char json[2048];
    int n = _snprintf(json, sizeof json,
        "{\"cmd\":\"SET_ACTIVITY\",\"nonce\":\"%d\","
        "\"args\":{\"pid\":%lu,\"activity\":{"
        "\"type\":%d%s%s%s,"
        "\"assets\":{"
        "\"large_image\":\"%s\"%s,"
        "\"small_image\":\"%s\","
        "\"small_text\":\"%s\""
        "}}}}",
        nonce, (unsigned long)GetCurrentProcessId(),
        BP_RPC_TYPE, details_part, state_part, ts_part,
        esc_img, large_text_part,
        BP_RPC_SMALL_URL, BP_RPC_SMALL_TEXT);
    if (n <= 0 || n >= (int)sizeof json) return 0;
    return rpc_send_frame(h, RPC_OP_FRAME, json);
}

/* the send key: two snapshots render the same frame iff all of this
 * matches (see the struct comment for the anchor invariant). */
static void rpc_key_of(const bp_rpc_act_t *a, int art_gen,
                       bp_rpc_key_t *k) {
    memset(k, 0, sizeof *k);
    k->valid   = a->valid;
    k->playing = a->playing;
    k->dur_ms  = a->dur_ms;
    k->rate    = a->rate > 0.05 ? a->rate : 1.0;
    /* while playing, pos advances 1:1 with the wall clock scaled by
     * rate -- (pos - tick*rate) is the invariant; while paused the
     * frozen pos itself is the invariant.  (tick*rate is kept as an
     * int64 product to stay exact.) */
    if (a->playing)
        k->anchor_key = a->pos_ms
            - (int64_t)((double)a->tick_ms * k->rate);
    else
        k->anchor_key = a->pos_ms;
    k->art_gen  = art_gen;
    snprintf(k->title,     sizeof k->title,     "%s", a->title);
    snprintf(k->artist,    sizeof k->artist,    "%s", a->artist);
    snprintf(k->album,     sizeof k->album,     "%s", a->album);
    snprintf(k->art_hash,  sizeof k->art_hash,  "%s", a->art_hash);
}

/* r47: THE ANCHOR TOLERANCE.  Two PLAYING keys whose anchors differ
 * by less than BP_RPC_ANCHOR_TOL_MS are the SAME state.  The seek-settle
 * window re-samples at +200/+500/+800/+1100ms and each sample's anchor
 * jitters by tens of ms against the last (the field log: -30196346 ->
 * -30196421 -> -30196375, a 75ms wobble) -- under an exact compare every
 * wobble was a "change" and bought a redundant frame at the next slot:
 * a whole Discord update spent on an invisible 75ms bar shift.  A real
 * correction (the servo landing seconds away from the target) still
 * differs by more than the tolerance and still gets its frame. */
#define BP_RPC_ANCHOR_TOL_MS 2000
static int rpc_anchor_eq(int64_t a, int64_t b) {
    int64_t d = a - b;
    if (d < 0) d = -d;
    return d <= BP_RPC_ANCHOR_TOL_MS;
}
static int rpc_key_eq(const bp_rpc_key_t *x, const bp_rpc_key_t *y) {
    return x->valid == y->valid && x->playing == y->playing
        && rpc_anchor_eq(x->anchor_key, y->anchor_key)
        && x->dur_ms == y->dur_ms
        && x->rate == y->rate && x->art_gen == y->art_gen
        && strcmp(x->title, y->title) == 0
        && strcmp(x->artist, y->artist) == 0
        && strcmp(x->album, y->album) == 0
        && strcmp(x->art_hash, y->art_hash) == 0;
}

/* r48: 1 when two VALID keys differ in NOTHING but the cover URL (the
 * art generation) -- the cover-landed re-send, the one frame nobody
 * reads.  Such a frame waits for a QUIET slot (BP_RPC_ART_GAP_MS since
 * the last send) so it can never take the slot a pause, a seek or a
 * new track needs. */
static int rpc_key_art_only(const bp_rpc_key_t *x, const bp_rpc_key_t *y) {
    bp_rpc_key_t a, b;
    if (!x->valid || !y->valid) return 0;
    a = *x; b = *y;
    a.art_gen = b.art_gen = 0;
    return rpc_key_eq(&a, &b);
}

/* r46 trace helpers: a key in words, and WHICH fields two keys differ
 * in (the "why is this pending" line the field's reports never had). */
static const char *rpc_key_desc(const bp_rpc_key_t *k, char *buf,
                                int cap) {
    if (!k->valid) { snprintf(buf, cap, "CLEAR"); return buf; }
    snprintf(buf, cap, "%s '%.48s'%s", k->playing ? "PLAYING" : "PAUSED",
             k->title, k->art_gen ? " (cover)" : "");
    return buf;
}

static void rpc_key_diff(const bp_rpc_key_t *x, const bp_rpc_key_t *y,
                         char *buf, int cap) {
    int n = 0;
    buf[0] = 0;
    if (x->valid != y->valid)
        n += _snprintf(buf + n, cap - n, "%svalid", n ? "+" : "");
    if (x->playing != y->playing)
        n += _snprintf(buf + n, cap - n, "%splaying", n ? "+" : "");
    if (!rpc_anchor_eq(x->anchor_key, y->anchor_key))
        n += _snprintf(buf + n, cap - n, "%sanchor(%lld->%lld)",
                       n ? "+" : "", (long long)y->anchor_key,
                       (long long)x->anchor_key);
    if (x->dur_ms != y->dur_ms)
        n += _snprintf(buf + n, cap - n, "%sdur", n ? "+" : "");
    if (x->rate != y->rate)
        n += _snprintf(buf + n, cap - n, "%srate", n ? "+" : "");
    if (x->art_gen != y->art_gen)
        n += _snprintf(buf + n, cap - n, "%sart_gen(%d->%d)",
                       n ? "+" : "", y->art_gen, x->art_gen);
    if (strcmp(x->title, y->title))
        n += _snprintf(buf + n, cap - n, "%stitle", n ? "+" : "");
    if (strcmp(x->artist, y->artist))
        n += _snprintf(buf + n, cap - n, "%sartist", n ? "+" : "");
    if (strcmp(x->album, y->album))
        n += _snprintf(buf + n, cap - n, "%salbum", n ? "+" : "");
    if (strcmp(x->art_hash, y->art_hash))
        n += _snprintf(buf + n, cap - n, "%sart_hash", n ? "+" : "");
    if (!n) snprintf(buf, cap, "same");
}

/* r46: THE TRUTH POLL.  The presence must follow the PLAYER, not the
 * last sample somebody remembered to take.  Every tick the RPC thread
 * reads the player's own flags -- g_app.type / is_playing / is_paused
 * are plain scalars the UI thread writes; an aligned 32-bit read is
 * atomic on every Windows ABI -- and compares them with the want:
 *   - a VALID/PLAYING disagreement outside the transition window means
 *     the player changed and NOBODY SAMPLED (the r46 END bug: a track
 *     finished, WM_PLAYBACK_END zeroed the flags, the presence stayed
 *     "Listening to ..." with a runaway bar).  The thread cannot sample
 *     itself (the tags and the art bytes belong to the UI thread), so it
 *     asks: PostMessage(WM_RPC_RESAMPLE) -> bp_rpc_update("truth").
 *   - a PLAYING position >5s off its own anchor means a seek that never
 *     sampled; the same request re-anchors the bar.
 * Inside the blank window (a stop with a next file still loading) the
 * want lags the truth BY DESIGN, and the poll stays out of it.  One
 * request per tick at most; a UI thread that is busy answers when it
 * can -- the next tick asks again if the disagreement persists. */
static void rpc_truth_poll(void) {
    if (!g_app.hwnd_main) return;
    bp_rpc_act_t want;
    EnterCriticalSection(&g_rpc_cs);
    want = g_rpc_want;
    int blank = (g_rpc_blank_since != 0);
    LeaveCriticalSection(&g_rpc_cs);
    if (blank) return;                 /* the transition window owns this */
    int is_video = (g_app.type == MEDIA_MP4 && g_app.video_track != NULL);
    int truth_valid = (g_app.type != MEDIA_NONE && g_app.is_playing
                       && !is_video);
    int truth_playing = (truth_valid && !g_app.is_paused);
    DWORD now = GetTickCount();
    const char *why = NULL;
    if (truth_valid != (want.valid != 0)) {
        if (truth_valid && (DWORD)(now - g_rpc_clear_tick) < 1500)
            return;                 /* the quit/stop's own clear: the teardown follows */
        why = truth_valid ? "player started, want is blank"
                          : "player stopped, want still shows a track";
    }
    else if (truth_valid && truth_playing != (want.playing != 0))
        why = truth_playing ? "player resumed, want still paused"
                            : "player paused, want still playing";
    else if (truth_valid && truth_playing && g_app.audio_sample_rate > 0
             && now - want.tick_ms > 3000) {
        double rate = want.rate > 0.05 ? want.rate : 1.0;
        double expect = (double)want.pos_ms
                      + (double)(int64_t)(now - want.tick_ms) * rate;
        int64_t truth = (int64_t)g_app.playback_sample * 1000
                      / g_app.audio_sample_rate;
        if (expect - (double)truth > 5000.0
            || (double)truth - expect > 5000.0)
            why = "player position is >5s off the want's anchor (an unsampled seek)";
    }
    if (!why) return;
    if (now - g_rpc_truth_req_tick < BP_RPC_TICK_MS) return;   /* asked already */
    g_rpc_truth_req_tick = now;
    g_rpc_truth_fixes++;
    RPCLOG("rpc: truth poll: %s -- asking the UI thread to re-sample",
           why);
    PostMessage(g_app.hwnd_main, WM_RPC_RESAMPLE, 0, 0);
}

/* ---- the art URL state (r39: no cache, by the field's order) ---------------
 * The r38 persistent cache (%LOCALAPPDATA%\BranPlayer\rpc_art_cache,
 * "<hash> <url> <day>" lines) is GONE: the field reported covers that
 * "disappear completely" and "can't reupload because they're cached"
 * -- the host let a link expire younger than the stale threshold and
 * the latch served a dead URL forever.  Nothing persists now: every
 * session uploads its art fresh (the URL on the wire is at most hours
 * old), the in-memory slot holds only the CURRENT track's landed URL,
 * and the failure set remembers only this session's dead-hash verdicts.
 * The r38-era cache file is deleted at boot so no dead link outlives
 * the round.
 */
static int rpc_art_failed(const char *hash) {
    for (int i = 0; i < g_art_failed_n; i++)
        if (strcmp(g_art_failed[i], hash) == 0) return 1;
    return 0;
}

static void rpc_art_fail(const char *hash) {
    if (g_art_failed_n >= BP_ART_FAIL_MAX) {
        memmove(g_art_failed, g_art_failed + 1,
                (size_t)(BP_ART_FAIL_MAX - 1) * sizeof g_art_failed[0]);
        g_art_failed_n--;
    }
    snprintf(g_art_failed[g_art_failed_n], 65, "%s", hash);
    g_art_failed_n++;
}

/* delete an r38-era cache file if one lingers on the box (best-effort,
 * once per boot; a file that does not exist costs one stat query) */
static void rpc_art_cache_purge(void) {
    wchar_t la[1024] = {0};
    if (!SUCCEEDED(SHGetFolderPathW(NULL, CSIDL_LOCAL_APPDATA,
                                    NULL, 0, la)) || !la[0]) {
        if (!GetEnvironmentVariableW(L"LOCALAPPDATA", la, 1024)) return;
    }
    wchar_t wp[1100];
    _snwprintf(wp, 1100, L"%s\\BranPlayer\\rpc_art_cache", la);
    if (DeleteFileW(wp)) {
        stat_emit("rpc: art cache purged (the r39 no-cache round -- "
                  "no dead URLs left to serve)");
    }
}

/* ---------------------------------------------------------------------------
 * THE r39 HOST CHAIN (the "remove the service entirely from uploading"
 * order -- catbox is OUT, links and all).  The measured field this
 * round (bench network, December 2026):
 *   envs.sh     ~2.6s/1.4MB   -- THE ONE LEFT: plain-text URL answer,
 *                              serves image/png INLINE with an open
 *                              CORS + no-store (an 0x0-family host;
 *                              POST multipart "file")
 *   0x0.st      --            -- connection timeout from this bench
 *   ttm.sh      --            -- connection timeout
 *   catbox.moe  --            -- REMOVED BY THE FIELD'S ORDER (and its
 *                              endpoint was dark here anyway, 60s+)
 *   litterbox   --            -- catbox's sister, same darkness
 *   gofile.io   --            -- connection timeout
 *   temp.sh     ~2.8s upload  -- DISQUALIFIED: serves the file as an
 *                              HTML viewer page (text/html = blank on
 *                              Discord -- the tmpfiles.org disease)
 *   qu.ax       json answer   -- DISQUALIFIED: same HTML-viewer serving
 *   pixeldrain  --            -- DISQUALIFIED: demands an API key
 *   uguu.se     --            -- DISQUALIFIED: DNS is gone
 *   x0.at       --            -- "Service down at the moment"
 * The chain is ONE host: envs.sh.  A miss lands the hash in the session
 * failure set (the default cover serves; no storm).  The standing r38
 * rule survives: swap g_art_hosts_default[] the day a new host is
 * measured live (one multipart "file" field, plain-text URL answer,
 * image/* inline serving).
 * BRAN_RPC_ART=<url> replaces the whole chain with one endpoint (the
 * bench's hermetic responder); BRAN_RPC_ART=off disables uploads.
 * ------------------------------------------------------------------------ */
typedef struct {
    const char *name;      /* for the stats                              */
    const char *endpoint;  /* the POST endpoint                          */
    DWORD       recv_tmo;  /* the answer-read bound (ms)                 */
} bp_art_host_t;

static const bp_art_host_t g_art_hosts_default[] = {
    { "envs.sh",  "https://envs.sh", 12000 },
};

#define BP_ART_HOST_N ((int)(sizeof g_art_hosts_default \
                             / sizeof g_art_hosts_default[0]))

/* the env override (BRAN_RPC_ART=http...) collapses the chain to ONE
 * dynamic endpoint a static table cannot hold -- the bench responder.
 * BRAN_RPC_ART_FALLBACK_TEST=1 (bench-only) replaces the chain with
 * an INSTANTLY-DEAD host, so the battery proves the failure path: one
 * logged miss, the default cover, the hash in the session failure set,
 * no retry storm.  Called once per upload attempt by the worker;
 * returns the host count written into out[] (0 = uploads disabled). */
static char g_art_env_ep[512];
static int rpc_art_chain(bp_art_host_t *out, int cap) {
    char env[512];
    DWORD n = GetEnvironmentVariableA("BRAN_RPC_ART_FALLBACK_TEST",
                                      env, sizeof env);
    if (n > 0 && n < sizeof env && env[0] == '1' && cap >= 1) {
        out[0].name = "dead";
        out[0].endpoint = "http://127.0.0.1:1/upload";   /* refused */
        out[0].recv_tmo = 3000;
        return 1;
    }
    n = GetEnvironmentVariableA("BRAN_RPC_ART", env, sizeof env);
    if (n > 0 && n < sizeof env) {
        if (!_stricmp(env, "off") || !strcmp(env, "0")) return 0;
        if (_strnicmp(env, "http", 4) == 0) {
            if (cap < 1) return 0;
            snprintf(g_art_env_ep, sizeof g_art_env_ep, "%s", env);
            out[0].name = "override";
            out[0].endpoint = g_art_env_ep;
            out[0].recv_tmo = 25000;
            return 1;
        }
    }
    int hn = BP_ART_HOST_N;
    if (hn > cap) hn = cap;
    for (int i = 0; i < hn; i++) out[i] = g_art_hosts_default[i];
    return hn;
}

/* the filename extension the (possibly shrunk) art carries -- the host
 * names the file by it and Discord sniffs by content anyway. */
static const char *rpc_art_ext(const uint8_t *p, int n) {
    if (n >= 8 && p[0] == 0x89 && p[1] == 'P' && p[2] == 'N'
        && p[3] == 'G') return ".png";
    if (n >= 3 && p[0] == 0xFF && p[1] == 0xD8 && p[2] == 0xFF)
        return ".jpg";
    if (n >= 12 && memcmp(p, "RIFF", 4) == 0
        && memcmp(p + 8, "WEBP", 4) == 0) return ".webp";
    if (n >= 4 && memcmp(p, "GIF8", 4) == 0) return ".gif";
    return ".jpg";
}

/* ---- hand-rolled URL parse (no new imports) ------------------------------ */
static int rpc_url_parse(const char *url, char *host, int host_cap,
                        char *path, int path_cap, int *port, int *secure) {
    if (_strnicmp(url, "http", 4) != 0) return 0;
    *secure = (_strnicmp(url, "https", 5) == 0);
    const char *hp = url + (*secure ? 8 : 7);
    if (!*hp) return 0;
    const char *slash = strchr(hp, '/');
    size_t hl = slash ? (size_t)(slash - hp) : strlen(hp);
    if (hl == 0 || hl >= (size_t)host_cap) return 0;
    memcpy(host, hp, hl); host[hl] = 0;
    *port = *secure ? INTERNET_DEFAULT_HTTPS_PORT
                    : INTERNET_DEFAULT_HTTP_PORT;
    char *colon = strrchr(host, ':');
    if (colon && colon > host
        && colon - host == (int)strspn(host, "0123456789.")
        && colon[1]) {
        *port = atoi(colon + 1);
        *colon = 0;
    }
    snprintf(path, path_cap, "%s", slash ? slash : "/");
    return 1;
}

/* ---- the WinInet upload ----------------------------------------------------
 * POST a multipart form (one "file" field -- the 0x0-family shape the
 * r39 chain is made of; catbox's reqtype/fileToUpload recipe is
 * deleted with the service) and return the direct URL the host
 * answers with, PLAIN-TEXT (envs.sh measured exactly that shape).
 * Runs on the ART worker ONLY -- the pipe loop and the UI thread
 * never wait on wininet.  Timeouts bound every phase; any failure =
 * 0 + a stat.
 * ------------------------------------------------------------------------- */
static int rpc_art_http_upload(const bp_art_host_t *host,
                               const uint8_t *data, int size,
                               char *url_out, int url_cap) {
    char url_host[256]; char url_path[512];
    int port = 0, secure = 0;
    if (!rpc_url_parse(host->endpoint, url_host, sizeof url_host,
                       url_path, sizeof url_path, &port, &secure))
        return 0;
    /* the multipart body: one heap buffer, the art bytes inline */
    static const char *BND = "----BranPlayerArt7d4e9f1a";
    char head[760];
    const char *ext = rpc_art_ext(data, size);
    int hl = 0;
    /* envs.sh (and the bench override): one "file" field */
    hl = _snprintf(head, sizeof head,
        "--%s\r\n"
        "Content-Disposition: form-data; name=\"file\"; "
        "filename=\"cover%s\"\r\n"
        "Content-Type: application/octet-stream\r\n\r\n",
        BND, ext);
    if (hl <= 0) return 0;
    const char *tail_fmt = "\r\n--%s--\r\n";
    int tail_len = (int)strlen(BND) + 10;
    int tail_cap = tail_len + 16;
    char *tail = (char *)malloc((size_t)tail_cap);
    int tl = tail ? _snprintf(tail, tail_cap, tail_fmt, BND) : 0;
    int body_len = hl + size + tl;
    char *body = (char *)malloc((size_t)body_len);
    if (!tail || !body || tl <= 0) { free(tail); free(body); return 0; }
    memcpy(body, head, (size_t)hl);
    memcpy(body + hl, data, (size_t)size);
    memcpy(body + hl + size, tail, (size_t)tl);
    free(tail);
    int ok = 0;
    HINTERNET hOpen = NULL, hConn = NULL, hReq = NULL;
    do {
        hOpen = InternetOpenA(
            "Mozilla/5.0 (Windows NT 10.0; Win64; x64) BranPlayer/1.1.0",
            INTERNET_OPEN_TYPE_PRECONFIG, NULL, NULL, 0);
        if (!hOpen) break;
        DWORD tmo = BP_ART_TMO_CONN_MS;
        InternetSetOptionA(hOpen, INTERNET_OPTION_CONNECT_TIMEOUT,
                           &tmo, sizeof tmo);
        tmo = BP_ART_TMO_SEND_MS;
        InternetSetOptionA(hOpen, INTERNET_OPTION_SEND_TIMEOUT,
                           &tmo, sizeof tmo);
        tmo = host->recv_tmo;
        InternetSetOptionA(hOpen, INTERNET_OPTION_RECEIVE_TIMEOUT,
                           &tmo, sizeof tmo);
        hConn = InternetConnectA(hOpen, url_host, (INTERNET_PORT)port,
                                 NULL, NULL, INTERNET_SERVICE_HTTP,
                                 0, 0);
        if (!hConn) break;
        DWORD flags = INTERNET_FLAG_RELOAD | INTERNET_FLAG_NO_CACHE_WRITE;
        if (secure) flags |= INTERNET_FLAG_SECURE;
        hReq = HttpOpenRequestA(hConn, "POST", url_path, NULL, NULL,
                                NULL, flags, 0);
        if (!hReq) break;
        char hdrs[160];
        int hn = _snprintf(hdrs, sizeof hdrs,
            "Content-Type: multipart/form-data; boundary=%s\r\n", BND);
        if (hn <= 0) break;
        /* THE SINGLE-BUFFER SEND (the r37 wine lesson): the whole
         * multipart body rides HttpSendRequestA's lpOptional.  The
         * headers-only send + InternetWriteFile lane never delivers a
         * body under wine (the request goes out with the declared
         * length and an empty stream); the single-buffer call is
         * portable both ways and our bodies are capped at 8MB. */
        if (!HttpSendRequestA(hReq, hdrs, -1, body, (DWORD)body_len))
            break;
        DWORD status = 0, slen = sizeof status;
        if (!HttpQueryInfoA(hReq,
                HTTP_QUERY_STATUS_CODE | HTTP_QUERY_FLAG_NUMBER,
                &status, &slen, NULL) || status != 200) {
            stat_emit("rpc: art host %s status %lu",
                      host->name, (unsigned long)status);
            break;
        }
        /* the answer body: one short line, the direct URL */
        int got = 0;
        for (;;) {
            DWORD rd = 0;
            if (!InternetReadFile(hReq, url_out + got, url_cap - 1 - got,
                                  &rd)) break;
            if (rd == 0) break;
            got += (int)rd;
            if (got >= url_cap - 1) break;
        }
        url_out[got] = 0;
        /* trim whitespace both ends */
        char *p = url_out;
        while (*p == ' ' || *p == '\r' || *p == '\n') p++;
        memmove(url_out, p, (size_t)got + 1);
        int L = (int)strlen(url_out);
        while (L > 0 && (url_out[L-1] == '\r' || url_out[L-1] == '\n'
                         || url_out[L-1] == ' '))
            url_out[--L] = 0;
        if (_strnicmp(url_out, "http", 4) == 0 && L >= 16 && L < url_cap)
            ok = 1;
        else
            stat_emit("rpc: art host %s answered junk '%.80s'",
                      host->name, url_out);
    } while (0);
    if (hReq) InternetCloseHandle(hReq);
    if (hConn) InternetCloseHandle(hConn);
    if (hOpen) InternetCloseHandle(hOpen);
    free(body);
    if (!ok) g_rpc_gle = GetLastError();
    return ok;
}

/* ---------------------------------------------------------------------------
 * THE r38 SHRINK (the "a lot quicker" second prong): a cover over 1MB is
 * (when JPEG -- the overwhelmingly common big format) decoded with the
 * in-tree jpegdec (the TU already links it for the SMTC thumbnails),
 * area-averaged down to a 512px long side, and re-encoded as a
 * stored-deflate PNG (the SMTC encoder's CRC + chunk machinery reused;
 * color type 2, no compression -- ~800KB worst case for photographic
 * noise).  A 3MB poster uploads as ~800KB.  Non-JPEG big art (huge PNG
 * scans, webp, gif) rides as-is up to the 8MB cap: no decoder in-tree.
 * The dedupe HASH stays the ORIGINAL bytes' hash -- only the uploaded
 * payload shrinks.
 * ------------------------------------------------------------------------ */

/* RGB PNG (color type 2, 8-bit, stored-deflate IDAT).  Reuses the TU's
 * png_crc32 + png_write_chunk (defined in player_win32.c long before
 * this file is included).  Returns a malloc'd buffer + size. */
static uint8_t *rpc_png_rgb(const uint8_t *rgb, int w, int h,
                            int *out_size) {
    int raw_size = h * (1 + w * 3);
    int num_blocks = (raw_size + 65534) / 65535;
    int deflate_size = raw_size + num_blocks * 5;
    int zlib_size = 2 + deflate_size + 4;
    int total = 8 + 25 + (12 + zlib_size) + 12;
    uint8_t *out = (uint8_t *)malloc((size_t)total);
    uint8_t *raw = (uint8_t *)malloc((size_t)raw_size);
    uint8_t *deflate = (uint8_t *)malloc((size_t)deflate_size);
    uint8_t *zlib = (uint8_t *)malloc((size_t)zlib_size);
    if (!out || !raw || !deflate || !zlib) {
        free(out); free(raw); free(deflate); free(zlib);
        return NULL;
    }
    int pos = 0;
    /* PNG signature */
    static const uint8_t sig[8] = {137,80,78,71,13,10,26,10};
    memcpy(out, sig, 8); pos += 8;
    /* IHDR: w, h, 8-bit, color type 2 (truecolor RGB) */
    uint8_t ihdr[13];
    ihdr[0] = (w >> 24) & 0xFF; ihdr[1] = (w >> 16) & 0xFF;
    ihdr[2] = (w >> 8) & 0xFF;  ihdr[3] = w & 0xFF;
    ihdr[4] = (h >> 24) & 0xFF; ihdr[5] = (h >> 16) & 0xFF;
    ihdr[6] = (h >> 8) & 0xFF;  ihdr[7] = h & 0xFF;
    ihdr[8] = 8;   /* bit depth */
    ihdr[9] = 2;   /* color type: truecolor */
    ihdr[10] = 0; ihdr[11] = 0; ihdr[12] = 0;
    pos = png_write_chunk(out, pos, "IHDR", ihdr, 13);
    /* raw scanlines: filter byte 0 + w*3 */
    for (int y = 0; y < h; y++) {
        raw[y * (1 + w * 3)] = 0;
        memcpy(raw + y * (1 + w * 3) + 1, rgb + (size_t)y * w * 3,
               (size_t)w * 3);
    }
    /* stored-deflate blocks */
    int dpos = 0, remaining = raw_size, offset = 0;
    while (remaining > 0) {
        int block_size = remaining > 65535 ? 65535 : remaining;
        deflate[dpos++] = (remaining <= 65535) ? 0x01 : 0x00;
        deflate[dpos++] = block_size & 0xFF;
        deflate[dpos++] = (block_size >> 8) & 0xFF;
        deflate[dpos++] = (~block_size) & 0xFF;
        deflate[dpos++] = ((~block_size) >> 8) & 0xFF;
        memcpy(deflate + dpos, raw + offset, (size_t)block_size);
        dpos += block_size; offset += block_size; remaining -= block_size;
    }
    /* zlib wrapper + adler32 */
    zlib[0] = 0x78; zlib[1] = 0x01;
    memcpy(zlib + 2, deflate, (size_t)dpos);
    uint32_t s1 = 1, s2 = 0;
    for (int i = 0; i < raw_size; i++) {
        s1 = (s1 + raw[i]) % 65521;
        s2 = (s2 + s1) % 65521;
    }
    uint32_t adler = (s2 << 16) | s1;
    zlib[2 + dpos]     = (adler >> 24) & 0xFF;
    zlib[2 + dpos + 1] = (adler >> 16) & 0xFF;
    zlib[2 + dpos + 2] = (adler >> 8) & 0xFF;
    zlib[2 + dpos + 3] = adler & 0xFF;
    pos = png_write_chunk(out, pos, "IDAT", zlib, 2 + dpos + 4);
    pos = png_write_chunk(out, pos, "IEND", NULL, 0);
    free(raw); free(deflate); free(zlib);
    *out_size = pos;
    return out;
}

/* area-average downscale of an RGB888 buffer to a long-side cap */
static uint8_t *rpc_art_scale_rgb(const uint8_t *src, int w, int h,
                                 int max_px, int *ow, int *oh) {
    int long_side = w > h ? w : h;
    if (long_side <= max_px) { *ow = w; *oh = h; return NULL; }
    int dw = (w * max_px) / long_side; if (dw < 1) dw = 1;
    int dh = (h * max_px) / long_side; if (dh < 1) dh = 1;
    uint8_t *dst = (uint8_t *)malloc((size_t)dw * dh * 3);
    if (!dst) { *ow = 0; *oh = 0; return NULL; }
    for (int dy = 0; dy < dh; dy++) {
        int sy0 = (int)((int64_t)dy * h / dh);
        int sy1 = (int)((int64_t)(dy + 1) * h / dh);
        if (sy1 <= sy0) sy1 = sy0 + 1;
        if (sy1 > h) sy1 = h;
        for (int dx = 0; dx < dw; dx++) {
            int sx0 = (int)((int64_t)dx * w / dw);
            int sx1 = (int)((int64_t)(dx + 1) * w / dw);
            if (sx1 <= sx0) sx1 = sx0 + 1;
            if (sx1 > w) sx1 = w;
            uint64_t r = 0, g = 0, b = 0;
            uint64_t n = 0;
            for (int y = sy0; y < sy1; y++) {
                const uint8_t *row = src + (size_t)y * w * 3;
                for (int x = sx0; x < sx1; x++) {
                    r += row[x * 3]; g += row[x * 3 + 1];
                    b += row[x * 3 + 2]; n++;
                }
            }
            uint8_t *d = dst + ((size_t)dy * dw + dx) * 3;
            d[0] = (uint8_t)(n ? (r + n / 2) / n : 0);
            d[1] = (uint8_t)(n ? (g + n / 2) / n : 0);
            d[2] = (uint8_t)(n ? (b + n / 2) / n : 0);
        }
    }
    *ow = dw; *oh = dh;
    return dst;
}

/* prepare the upload payload: as-is, or (big jpeg) decoded + scaled +
 * re-encoded.  *owned tells the caller to free *out. */
static void rpc_art_prepare(const uint8_t *src, int n,
                             const uint8_t **out, int *out_n,
                             int *owned) {
    *out = src; *out_n = n; *owned = 0;
    if (n <= BP_ART_SHRINK_MIN) return;                    /* small: as-is */
    if (!(n >= 3 && src[0] == 0xFF && src[1] == 0xD8
                    && src[2] == 0xFF)) return;             /* not a jpeg  */
    jpeg_image_t img;
    memset(&img, 0, sizeof img);
    if (jpeg_decode(src, (size_t)n, &img) != 0 || !img.rgb
        ||  img.width <= 0 || img.height <= 0
        || (img.components != 1 && img.components != 3)) {
        jpeg_image_free(&img);                             /* as-is       */
        return;
    }
    int iw = img.width, ih = img.height;
    int dw = 0, dh = 0;
    uint8_t *scaled = rpc_art_scale_rgb(img.rgb, iw, ih,
                                        BP_ART_SHRINK_PX, &dw, &dh);
    jpeg_image_free(&img);
    if (!scaled || dw <= 0 || dh <= 0) { free(scaled); return; }
    int pn = 0;
    uint8_t *png = rpc_png_rgb(scaled, dw, dh, &pn);
    free(scaled);
    if (!png || pn <= 0 || pn >= n) { free(png); return; }  /* no win */
    *out = png; *out_n = pn; *owned = 1;
    stat_emit("rpc: art shrunk (%d -> %d bytes, jpeg decoded to "
              "%dx%d -> %dpx png)", n, pn, iw, ih, BP_ART_SHRINK_PX);
}

/* the art gate (r41, the "appear ONCE, complete" order): a want whose
 * art hash is neither landed-in-slot, failed, nor upload-disabled is
 * NOT READY -- its frame holds until the worker's verdict, so the
 * FIRST frame of a track carries its finished cover (landed URL or the
 * default when the upload failed / there was no art at all).  One
 * frame, complete, exactly what Discord should render.  A no-art want
 * is always ready (the default cover needs no upload). */
static int rpc_art_ready(const char *hash) {
    if (!hash || !hash[0]) return 1;      /* no art: default cover */
    if (g_art_slot.gen > 0 && strcmp(g_art_slot.hash, hash) == 0)
        return 1;                         /* the URL landed */
    if (rpc_art_failed(hash)) return 1;   /* failed: default cover */
    if (!g_art_thread) return 1;          /* worker down: default cover */
    bp_art_host_t chain[2];
    if (rpc_art_chain(chain, 2) == 0) return 1;   /* uploads off */
    return 0;                              /* queued / in flight: HOLD */
}

/* ---- the art worker ---------------------------------------------------------
 * One thread for all wininet work.  The UI queues the newest job (a
 * skip during an upload swaps the pending slot, never blocks the UI);
 * the worker resolves it: EVERY job prepares the payload (the r38
 * shrink for big JPEGs) and POSTs it FRESH to the host chain (envs.sh;
 * BRAN_RPC_ART replaces the chain; a miss lands the hash in the
 * session failure set and the default cover serves).  The landed URL
 * posts into the art slot (bumping gen -- the pending frame's hold
 * releases and the FIRST frame goes out complete, cover URL aboard).
 * NOTHING IS CACHED: every session, every track, a brand-new link --
 * the field's "disappear completely, can't reupload because they're
 * cached" is structurally impossible now.
 * --------------------------------------------------------------------------- */
static void rpc_art_post(const char *hash, const char *url) {
    EnterCriticalSection(&g_rpc_cs);
    snprintf(g_art_slot.hash, sizeof g_art_slot.hash, "%s", hash);
    snprintf(g_art_slot.url,  sizeof g_art_slot.url,  "%s", url);
    g_art_slot.gen++;
    LeaveCriticalSection(&g_rpc_cs);
    if (g_rpc_evt) SetEvent(g_rpc_evt);
}

static void rpc_art_job_run(bp_art_item_t job) {
    /* the r39 no-cache path: prepare (maybe shrink), then the chain */
    bp_art_host_t chain[2];
    int hn = rpc_art_chain(chain, 2);
    if (hn == 0) {
        rpc_art_fail(job.hash);
        stat_emit("rpc: art upload disabled (BRAN_RPC_ART=off) -- "
                  "default cover");
        return;
    }
    const uint8_t *pay = NULL; int pay_n = 0; int owned = 0;
    rpc_art_prepare(job.bytes, job.size, &pay, &pay_n, &owned);
    char url[256];
    int ok = 0; const char *via = NULL;
    for (int i = 0; i < hn && !ok; i++) {
        ok = rpc_art_http_upload(&chain[i], pay, pay_n, url,
                                 (int)sizeof url);
        if (!ok)
            stat_emit("rpc: art host %s failed (gle=%lu)%s",
                      chain[i].name, (unsigned long)g_rpc_gle,
                      i + 1 < hn ? " -- trying the next" : "");
        else
            via = chain[i].name;
    }
    if (owned) free((void *)pay);
    if (ok) {
        rpc_art_post(job.hash, url);
        stat_emit("rpc: art upload ok via %s (%d bytes -> %.100s)",
                  via, pay_n, url);
    } else {
        rpc_art_fail(job.hash);
        stat_emit("rpc: art upload failed -- default cover this session");
        if (g_rpc_evt) SetEvent(g_rpc_evt);   /* r41: release the hold */
    }
}

static DWORD WINAPI bp_rpc_art_thread(LPVOID arg) {
    (void)arg;
#ifdef BRAN_TELEM
    bp_thread_named("rpc-art");
#endif
    while (g_art_run) {
        WaitForSingleObject(g_art_evt, INFINITE);
        if (!g_art_run) break;
        bp_art_item_t job;
        int have_job = 0;
        EnterCriticalSection(&g_rpc_cs);
        if (g_art_item.state == 1) {
            job = g_art_item;
            g_art_item.state = 2;       /* busy (worker owns the bytes) */
            /* r42 THE OWNERSHIP TRANSFER (the close-crash fix): the
             * slot no longer owns the buffer -- the worker does, and
             * IT frees it when the job ends.  The stale pointer this
             * used to leave behind was freed a SECOND time by
             * bp_rpc_stop at every quit-after-upload: a double free
             * wine's heap shrugged off and real Windows crashed on
             * (the field's close crash, resolved to bp_rpc_stop+0xf7,
             * the free()). */
            g_art_item.bytes = NULL;
            g_art_item.size  = 0;
            have_job = 1;
        }
        LeaveCriticalSection(&g_rpc_cs);
        if (!have_job) continue;
        rpc_art_job_run(job);
        free(job.bytes);
        /* promote the pending job (a skip queued during the upload) */
        EnterCriticalSection(&g_rpc_cs);
        g_art_item.state = 0;
        if (g_art_pending.state == 1) {
            g_art_item = g_art_pending;   /* ownership moves WITH it */
            g_art_item.state = 1;
            g_art_pending.bytes = NULL;
            g_art_pending.size  = 0;
            g_art_pending.state = 0;
        }
        LeaveCriticalSection(&g_rpc_cs);
        if (g_art_item.state == 1 && g_art_evt) SetEvent(g_art_evt);
    }
    return 0;
}

/* queue one upload (UI thread, latest-wins, never blocks): the bytes
 * were already copied out of the session's memory by the caller. */
static void rpc_art_queue(const char *hash, const uint8_t *bytes,
                          int size) {
    uint8_t *cp = (uint8_t *)malloc((size_t)size);
    if (!cp) return;
    memcpy(cp, bytes, (size_t)size);
    EnterCriticalSection(&g_rpc_cs);
    if (g_art_item.state == 0) {
        snprintf(g_art_item.hash, 65, "%s", hash);
        g_art_item.bytes = cp;
        g_art_item.size  = size;
        g_art_item.state = 1;
    } else {
        free(g_art_pending.bytes);
        snprintf(g_art_pending.hash, 65, "%s", hash);
        g_art_pending.bytes = cp;
        g_art_pending.size  = size;
        g_art_pending.state = 1;
    }
    LeaveCriticalSection(&g_rpc_cs);
    if (g_art_evt) SetEvent(g_art_evt);
}

/* ---- the RPC thread: THE r38 PACING + EXIT + LAST GASP ------------------- */

/* the latest-wins snapshot into (want, large_url, art_gen, key) -- the
 * one place the thread looks at the shared slot. */
static void rpc_pick(bp_rpc_act_t *want, char *large_url,
                     int *art_gen, bp_rpc_key_t *key) {
    bp_art_slot_t slot;
    EnterCriticalSection(&g_rpc_cs);
    *want = g_rpc_want;
    slot = g_art_slot;
    LeaveCriticalSection(&g_rpc_cs);
    snprintf(large_url, 256, "%s", BP_RPC_LARGE_URL);
    *art_gen = 0;
    if (want->valid && want->art_hash[0]
        && slot.gen > 0 && strcmp(slot.hash, want->art_hash) == 0) {
        snprintf(large_url, 256, "%s", slot.url);
        *art_gen = slot.gen;
    }
    rpc_key_of(want, *art_gen, key);
}

/* THE EXIT LAST GASP (root cause #3, the "you have to close and
 * reopen Discord" fix): the thread is coming down without a live-pipe
 * ack and something WAS sent this session -- Discord's side may still
 * hold a lit profile on the half-open corpse of the old pipe.  ONE
 * fresh connection (bounded handshake) whose whole life is handshake
 * -> CLEAR -> ack -> CLOSE.  Idempotent on a dark profile; one
 * connection spent from the 2/min budget; skipped when Discord is
 * absent (its own restart already cleared us) or nothing was sent. */
static void rpc_last_gasp(void) {
    if (!g_rpc_sent_ever) return;
    stat_emit("rpc: exit last-gasp -- delivering the clear on a fresh "
              "connection (the live pipe's budget was full, dead, or "
              "unacked)");
    g_rpc_gasp = 1;                 /* its waits run with run==0 */
    /* r48: THE GASP RIDES THE GOODBYE'S OWN SLOT.  It fires when the live
     * pipe could not wait the slot out (dead: the exit block's wait is
     * abandoned on a dead pipe) -- a clear sent right then, under the
     * close cooldown after the last frame, is the r46 "close doesn't
     * work" shape.  So the gasp first waits the close cooldown like
     * the live pipe would have, in plain slices
     * (run is already 0), bounded by the same arithmetic. */
    {
        DWORD tg = GetTickCount();
        DWORD deadline = tg + BP_RPC_CLOSE_GAP_MS + 2000;
        DWORD waited = 0;
        for (;;) {
            DWORD since = (g_rpc_last_send == 0) ? 0x7fffffff
                        : (DWORD)(tg - g_rpc_last_send);
            DWORD w = (since < BP_RPC_CLOSE_GAP_MS)
                    ? BP_RPC_CLOSE_GAP_MS - since : 0;
            if (w == 0 || (int)(tg - deadline) >= 0) break;
            if (!waited)
                stat_emit("rpc: last-gasp waits %lums for the goodbye's "
                          "slot (the close cooldown)", (unsigned long)w);
            if (w > 250) w = 250;
            Sleep(w);
            tg = GetTickCount();
            waited = 1;
        }
    }
    /* r40: a BOUNDED connect retry.  The gasp fires milliseconds
     * after the old pipe's close -- and the pipe namespace can be
     * transiently empty right then (the server is re-creating its
     * instance(s) after OUR close; the real Discord resets its RPC
     * server the same way).  Three attempts over ~750ms (well inside
     * the gasp's 4s+2s handshake/ack budget and the 8s stop join)
     * turn a lost race into a delivered goodbye. */
    HANDLE h = INVALID_HANDLE_VALUE;
    for (int attempt = 0; attempt < 3 && h == INVALID_HANDLE_VALUE; attempt++) {
        h = rpc_connect();
        if (h == INVALID_HANDLE_VALUE && attempt < 2) Sleep(300);
    }
    if (h == INVALID_HANDLE_VALUE) {
        stat_emit("rpc: last-gasp: no pipe (Discord absent -- its own "
                  "state clears us)");
        g_rpc_gasp = 0;
        return;
    }
    g_rpc_conns++;
    char hs[128];
    _snprintf(hs, sizeof hs,
              "{\"v\":1,\"client_id\":\"%s\"}", BP_RPC_APPID);
    if (!rpc_send_frame(h, RPC_OP_HANDSHAKE, hs)
        || !rpc_read_ready(h, BP_RPC_GASP_HS_MS)) {
        stat_emit("rpc: last-gasp: handshake failed -- Discord must "
                  "clear on its own recovery");
        CloseHandle(h);
        g_rpc_gasp = 0;
        return;
    }
    bp_rpc_act_t none;
    memset(&none, 0, sizeof none);
    int n = 1;
    char needle[40];
    _snprintf(needle, sizeof needle, "\"nonce\":\"%d\"", n);
    int ack = rpc_send_activity(h, &none, n, BP_RPC_LARGE_URL)
              ? rpc_drain_scan(h, needle, BP_RPC_GASP_ACK_MS) : 0;
    rpc_send_frame(h, RPC_OP_CLOSE,
                   "{\"code\":1000,\"message\":\"client shutdown\"}");
    CloseHandle(h);
    g_rpc_gasp = 0;
    stat_emit(ack
        ? "rpc: last-gasp: CLEAR delivered on a fresh pipe"
        : "rpc: last-gasp: clear sent (unacked) on a fresh pipe");
}

static DWORD WINAPI bp_rpc_thread(LPVOID arg) {
    (void)arg;
#ifdef BRAN_TELEM
    bp_thread_named("rpc");
#endif
    int nonce = 1;
    int cleared_at_exit = 0;        /* a live pipe acked our final clear */
    while (g_rpc_run) {
        HANDLE h = rpc_connect();
        if (h == INVALID_HANDLE_VALUE) {
            /* no discord-ipc at all: nothing consumed Discord's
             * connection budget -- a gentle poll, no storm */
            if (!g_rpc_absent_logged)
                stat_emit("rpc: discord absent (no ipc pipe) -- "
                          "polling gently");
            g_rpc_absent_logged = 1;
            for (int i = 0; i < BP_RPC_ABSENT_MS / 250 && g_rpc_run; i++)
                Sleep(250);
            continue;
        }
        g_rpc_absent_logged = 0;
        g_rpc_outstanding = 0;     /* r45: a fresh pipe, no send on it */
        g_rpc_dead = 0;
        g_rpc_silent_since = 0;    /* r48: no streak on a fresh pipe */
        g_rpc_last_inbound = GetTickCount();   /* the silence clock starts
                                                * at the connect: a pipe
                                                * that says NOTHING (not
                                                * even READY) inside the
                                                * handshake patience is
                                                * handled by that patience */
        g_rpc_attempt++;
        g_rpc_conns++;
        char hs[128];
        _snprintf(hs, sizeof hs,
                  "{\"v\":1,\"client_id\":\"%s\"}", BP_RPC_APPID);
        stat_emit("rpc: connected (discord-ipc), handshaking app %s",
                  BP_RPC_APPID);
        /* r45: ONE patience for every attempt (BP_RPC_HS_MS).  READY
         * carries the user object, which Discord's renderer supplies --
         * a Discord still booting answers late, and the r44 5s boot
         * patience lost that race every time both apps launched
         * together (the reference client waits indefinitely). */
        if (!rpc_send_frame(h, RPC_OP_HANDSHAKE, hs)
            || !rpc_read_ready(h, BP_RPC_HS_MS)) {
            CloseHandle(h);
            DWORD bo = rpc_backoff_next();
            if (g_rpc_run)
                stat_emit("rpc: handshake failed -- backing off %lums",
                          (unsigned long)bo);
            else
                stat_emit("rpc: handshake abandoned (shutdown)");
            rpc_backoff_sleep(bo);
            continue;
        }
        rpc_backoff_reset();       /* r45: a READY is success -- the next
                                    * loss starts the ladder at its floor */
        stat_emit("rpc: READY (app id %s)", BP_RPC_APPID);
        /* fresh connection: nothing has been sent yet; the reconnect
         * re-sends the live state below (have reset = changed) */
        memset(&g_rpc_have, 0, sizeof g_rpc_have);
        g_rpc_have.valid = -12345;      /* never equal to a real want */
        g_rpc_have_any = 0;
        int failed = 0;
        g_rpc_prev_set = 0;          /* the debounce clock re-arms on the
                                      * first pick of this connection */
        g_rpc_truth_req_tick = 0;
        g_rpc_trace_tick = GetTickCount();
        bp_rpc_key_t hold_key; int hold_logged = 0;   /* one HOLD line per pending key */
        (void)hold_key;
        while (g_rpc_run && !failed) {
            /* ---- 1. DRAIN FIRST (r36): a PING is answered within a
             * fraction of any real deadline, a CLOSE noticed before any
             * push.  Late echoes are credited as confirmations (r45). */
            if (!rpc_drain(h)) { failed = 1; break; }
            rpc_credit_late_echo();
            /* ---- 2. THE BLANK TIMER (r42), resolved on EVERY iteration:
             * a session ended and nothing new opened within the window --
             * the clear publishes now (a real stop).  A swap resolved
             * inside the window has already moved the want on.  (The r45
             * loop resolved this only at the top of the OUTER loop; a
             * stop landing inside its 4s hold was invisible until the
             * hold ended, and the old frame went out at the slot.) */
            if (g_rpc_blank_since) {
                EnterCriticalSection(&g_rpc_cs);
                if ((DWORD)(GetTickCount() - g_rpc_blank_since)
                        >= BP_RPC_BLANK_MS) {
                    g_rpc_blank_since = 0;
                    if (g_rpc_want.valid) {
                        memset(&g_rpc_want, 0, sizeof g_rpc_want);
                        RPCLOG("rpc: blank window expired -- the want is now CLEAR (a real stop)");
                    }
                }
                LeaveCriticalSection(&g_rpc_cs);
            }
            /* ---- 3. THE TRUTH POLL (r46): the player's own flags vs the
             * want; a disagreement asks the UI thread to re-sample. */
            rpc_truth_poll();
            /* ---- 4. PICK: the latest-wins snapshot + its key */
            bp_rpc_act_t want;
            char large_url[256];
            int art_gen = 0;
            bp_rpc_key_t key;
            rpc_pick(&want, large_url, &art_gen, &key);
            DWORD now = GetTickCount();
            /* r48: is the pending CLEAR the goodbye (a quit / an RPC-off
             * published it: bp_rpc_clear sets the flag, the next valid want
             * clears it)?  The goodbye rides the close cooldown. */
            int goodbye = (!key.valid && g_rpc_goodbye);
            /* the debounce clock: the key MOVED (or is picked for the
             * first time on this pipe) -- the send waits DEBOUNCE from
             * here, and a change inside the window re-arms it */
            if (!g_rpc_prev_set || !rpc_key_eq(&key, &g_rpc_prev_key)) {
                char db[256], kb[160];
                if (g_rpc_prev_set)
                    rpc_key_diff(&key, &g_rpc_prev_key, db, sizeof db);
                else snprintf(db, sizeof db, "first pick on this pipe");
                RPCLOG("rpc: want -> %s [%s]", rpc_key_desc(&key, kb, sizeof kb), db);
                g_rpc_change_tick = now;
                g_rpc_prev_key = key;
                g_rpc_prev_set = 1;
            }
            /* THE SILENCE RULE (r45): a send is outstanding and Discord
             * has said NOTHING -- dead on evidence.
             * r48: THE CLOCK IS THE STREAK.  r45 counted the silence from
             * Discord's last word alone; under a 10s floor that word is
             * often 10s+ old when a frame goes out (the profile is quiet
             * while a track plays), so a frame whose echo was merely
             * swallowed met "10s of silence" the moment its 2s echo wait
             * ended -- the pipe was dropped for one unanswered frame
             * (bench A6).  The clock now starts at the FIRST send after
             * Discord's last word (g_rpc_silent_since); a re-send of that
             * unanswered frame does not move it, and any inbound frame --
             * an echo, a PING, an ERROR -- ends the streak.  The dead line
             * is BP_RPC_DEAD_MS (the floor + the echo wait), so the
             * re-send at the floor slot always gets its echo wait first
             * (with a 10s line the two fell on the same instant and loop
             * ticks decided: the same swallowed echo was re-sent on the
             * same pipe in one bench run and the pipe dropped in the
             * next); a pipe that says nothing at all is dead ~2s after
             * its re-send's echo wait (bench A7: ~12s; r45's rule said
             * ~10s).  A late echo is still a late echo, never a verdict. */
            if (g_rpc_outstanding && g_rpc_silent_since
                && (DWORD)(now - g_rpc_silent_since) > BP_RPC_DEAD_MS) {
                stat_emit("rpc: pipe silent (%lums with a send outstanding "
                          "-- the dead line is %ds) -- dropping it, "
                          "reconnecting",
                          (unsigned long)(now - g_rpc_silent_since),
                          (int)BP_RPC_DEAD_MS / 1000);
                g_rpc_dead = 1;
                failed = 1;
                break;
            }
            /* ---- 5. THE FOUR RULES -------------------------------------
             * pending = the picked key is not the CONFIRMED key.  (r39: a
             * fresh pipe's leading CLEAR is a wasted slot -- a session
             * that has sent nothing waits for a valid want.) */
            int changed = !rpc_key_eq(&key, &g_rpc_have);
            if (!g_rpc_have_any && !key.valid) changed = 0;
            /* THE BOUNDED ART HOLD (r41/r45): a track's first frame waits
             * for the cover verdict, never longer than ART_HOLD_MS */
            int holding_art = 0;
            if (changed && want.valid && !rpc_art_ready(want.art_hash)) {
                if (!g_rpc_art_hold_since) g_rpc_art_hold_since = now;
                if ((DWORD)(now - g_rpc_art_hold_since) < BP_RPC_ART_HOLD_MS) {
                    holding_art = 1;
                } else if (!g_rpc_art_hold_log) {
                    g_rpc_art_hold_log = 1;
                    stat_emit("rpc: art hold expired (%dms) -- the default "
                              "cover serves; the URL follows when it lands",
                              (int)(now - g_rpc_art_hold_since));
                }
            } else if (g_rpc_art_hold_since) {
                g_rpc_art_hold_since = 0;       /* resolved or moved on */
                g_rpc_art_hold_log = 0;
            }
            /* RULE 2 + RULE 4 ("no pending changes + cooldown ... = do
             * nothing / wait until changes"): nothing pending -- wait for
             * a change (a kick) or the next tick.  The art hold parks
             * here too: the want IS pending but not yet sendable. */
            if (!changed || holding_art) {
                if (changed && !hold_logged) {
                    char kb[160];
                    hold_logged = 1; hold_key = key;
                    RPCLOG("rpc: hold %s -- art verdict pending (%lums of %dms)",
                           rpc_key_desc(&key, kb, sizeof kb),
                           (unsigned long)(now - g_rpc_art_hold_since),
                           (int)BP_RPC_ART_HOLD_MS);
                }
                if (!changed && hold_logged) hold_logged = 0;
                if (now - g_rpc_trace_tick >= BP_RPC_TRACE_MS) {
                    g_rpc_trace_tick = now;
                    char kb[160], hb[160];
                    RPCLOG("rpc: state: want=%s have=%s pending=0 outstanding=%d cooldown=%lums floor=%dms%s blank=%lu pipe=up",
                           rpc_key_desc(&key, kb, sizeof kb),
                           rpc_key_desc(&g_rpc_have, hb, sizeof hb),
                           g_rpc_outstanding,
                           (unsigned long)(g_rpc_last_send ? (DWORD)(now - g_rpc_last_send) : 0),
                           (int)(goodbye ? BP_RPC_CLOSE_GAP_MS : BP_RPC_MIN_GAP_MS),
                           goodbye ? " goodbye" : "",
                           (unsigned long)g_rpc_blank_since);
                }
                WaitForSingleObject(g_rpc_evt, BP_RPC_TICK_MS);
                continue;
            }
            if (hold_logged && !rpc_key_eq(&key, &hold_key)) hold_logged = 0;
            /* THE COOLDOWN (r48, the field's measurement): a regular frame
             * goes out BP_RPC_MIN_GAP_MS (10s) after the previous one;
             * the GOODBYE -- the clear a quit or an RPC-off sends, the
             * pipe closing right behind it -- rides BP_RPC_CLOSE_GAP_MS
             * (4.5s, the close's own cooldown); a frame whose ONLY change is
             * the
             * cover URL waits for a QUIET slot (BP_RPC_ART_GAP_MS since the
             * last send), so the cover never takes the slot a pause, a
             * seek or a new track needs next. */
            DWORD floor_ms = goodbye ? BP_RPC_CLOSE_GAP_MS : BP_RPC_MIN_GAP_MS;
            DWORD since_send = (g_rpc_last_send == 0)   /* never sent */
                              ? floor_ms
                              : (DWORD)(now - g_rpc_last_send);
            DWORD gap_left = since_send >= floor_ms
                           ? 0 : floor_ms - since_send;
            int art_only = rpc_key_art_only(&key, &g_rpc_have);
            DWORD art_drain = 0;
            if (art_only && since_send < BP_RPC_ART_GAP_MS)
                art_drain = BP_RPC_ART_GAP_MS - since_send;
            DWORD hold = gap_left;
            if (art_drain > hold) hold = art_drain;
            /* RULE 1 ("pending changes + cooldown persist = wait until
             * cooldown is over, then send the CURRENT state"): wait, in
             * drain slices so a PING is answered and a stop/quit kick is
             * seen inside the wait -- and then LOOP: the re-pick at the
             * top of the next iteration is what makes "current" literal.
             * Nothing is remembered about the pending key. */
            if (hold > 0) {
                /* the r41 stat, from the loop: the quit's clear is pending
                 * and the slot is not legal yet (the exit block emits the
                 * same line when IT delivers the goodbye instead) */
                if (goodbye && !g_rpc_clear_stat) {
                    g_rpc_clear_stat = 1;
                    stat_emit("rpc: quit clear waiting out the cooldown "
                              "(%lums -- the goodbye goes out the moment "
                              "the timer allows)", (unsigned long)hold);
                }
                if (!hold_logged) {
                    hold_logged = 1; hold_key = key;
                    char kb[160], db[256], why[160];
                    rpc_key_diff(&key, &g_rpc_have, db, sizeof db);
                    if (goodbye)
                        snprintf(why, sizeof why, "close cooldown %lu",
                                 (unsigned long)gap_left);
                    else if (art_drain > 0)
                        snprintf(why, sizeof why, "the cover-only frame waits for a quiet slot: %lu of %dms since the last send",
                                 (unsigned long)since_send, (int)BP_RPC_ART_GAP_MS);
                    else
                        snprintf(why, sizeof why, "the 10s floor: %lu of %dms since the last send",
                                 (unsigned long)since_send, (int)BP_RPC_MIN_GAP_MS);
                    RPCLOG("rpc: hold %s -- %lums left (%s); then the CURRENT state goes [%s]",
                           rpc_key_desc(&key, kb, sizeof kb),
                           (unsigned long)hold, why, db);
                }
                if (!rpc_wait_slices(h, hold)) { failed = 1; break; }
                continue;
            }
            /* THE LATEST-WINS DEBOUNCE: the send waits DEBOUNCE_MS after
             * the key last MOVED -- a burst collapses into its last
             * state by construction (a change inside the window re-arms
             * the clock at the pick above). */
            DWORD since_change = (DWORD)(now - g_rpc_change_tick);
            if (since_change < BP_RPC_DEBOUNCE_MS) {
                if (!rpc_wait_slices(h, BP_RPC_DEBOUNCE_MS - since_change)) {
                    failed = 1; break;
                }
                continue;
            }
            /* RULE 3 ("pending changes + cooldown over = send to discord,
             * start cooldown again"): the slot is legal, the state is
             * the one picked THIS iteration. */
            hold_logged = 0;
            int n = nonce++;
            char needle[48];
            _snprintf(needle, sizeof needle, "\"nonce\":\"%d\"", n);
            int wrote = rpc_send_activity(h, &want, n, large_url);
            if (!wrote) { failed = 1; RPCLOG("rpc: send nonce %d FAILED (gle %lu)", n, (unsigned long)GetLastError()); break; }
            g_rpc_writes++;
            if (want.valid) g_rpc_sent_ever = 1;
            g_rpc_last_send = now;         /* the cooldown restarts HERE */
            if (!g_rpc_outstanding || !g_rpc_out_key_set
                || !rpc_key_eq(&key, &g_rpc_out_key)) {
                g_rpc_out_key = key;
                g_rpc_out_key_set = 1;
                g_rpc_out_min = n;
            }
            g_rpc_out_max = n;
            if (!g_rpc_silent_since)
                g_rpc_silent_since = now;    /* r48: the streak starts at
                                              * the FIRST unanswered send;
                                              * a re-send leaves it */
            g_rpc_outstanding = 1;
            {
                char kb[160];
                RPCLOG("rpc: send nonce %d %s (pos %ldms dur %ldms rate %.2f; last send %lums ago; outstanding range %d..%d)",
                       n, rpc_key_desc(&key, kb, sizeof kb),
                       (long)want.pos_ms, (long)want.dur_ms, (double)want.rate,
                       (unsigned long)(g_rpc_last_send ? since_send : 0),
                       g_rpc_out_min, g_rpc_out_max);
            }
            /* THE ECHO (r43/r45): a CONFIRMATION, never a liveness
             * verdict -- the hard-mode doc: "IPC will echo back every
             * command you send as a response ... Can be used to validate
             * messages such as the Presence".  Acked: have = key (the
             * change is no longer pending).  Unacked: have is NOT touched
             * -- the change stays pending and the next legal slot re-sends
             * the state as of THAT moment.  Rejected (an ERROR echo with
             * our nonce): logged loudly, the shape is not re-sent. */
            DWORD t_send = GetTickCount();
            int ack = rpc_drain_scan(h, needle, BP_RPC_ECHO_MS);
            if (ack == -1) {
                g_rpc_outstanding = 0;
                stat_emit("rpc: update REJECTED by Discord (nonce %d -- an "
                          "ERROR echo; the field clamps should have prevented "
                          "this)", n);
                g_rpc_have = key;
                g_rpc_have_any = 1;
            } else if (ack) {
                g_rpc_outstanding = 0;
                g_rpc_unacked_log = 0;
                g_rpc_have = key;              /* CONFIRMED, not assumed */
                g_rpc_have_any = 1;
                if (want.valid)
                    stat_emit("rpc: activity %s '%s' (echo %lums)",
                              want.playing ? "PLAYING" : "PAUSED", want.title,
                              (unsigned long)(GetTickCount() - t_send));
                else
                    stat_emit("rpc: activity CLEARED (echo %lums)",
                              (unsigned long)(GetTickCount() - t_send));
            } else {
                g_rpc_outstanding = 1;
                rpc_credit_late_echo();   /* an echo drained mid-scan counts */
                if (g_rpc_outstanding && g_rpc_unacked_log != n) {
                    g_rpc_unacked_log = n;
                    stat_emit("rpc: update unacked (nonce %d, no echo in "
                              "%dms) -- the change stays pending; the next "
                              "legal slot re-sends it", n, (int)BP_RPC_ECHO_MS);
                }
            }
            /* straight back to the top: the pick there decides whether
             * anything is still pending (an unacked frame, a change that
             * landed during the echo wait, a stop) */
        }
        /* THE r41 EXIT ("if BranPlayer closes, it needs to call as
         * soon as the 4 second timer is over"): a live pipe waits out
         * THE COOLDOWN (the 4s floor since the last send, plus the
         * 20s window's drain when a burst filled it -- both bounded
         * at ~4s), THEN sends the clear, waits for DISCORD'S NONCE
         * ACK (a pipe that accepts bytes but never answers is a
         * zombie and is treated as one), then the explicit op-2
         * CLOSE.  The goodbye lands on the SAME pipe, in a legal
         * slot -- never swallowed, no extra connection spent.  The
         * LAST GASP below covers only the dead/unacked pipe. */
        {
            DWORD avail = 0;
            /* r45: a pipe the silence rule declared DEAD gets no clear
             * attempt -- it said nothing for BP_RPC_DEAD_MS with a
             * send outstanding; the op-2 CLOSE follows directly, the
             * reconnect follows that, and the reconnect's state
             * re-send is what actually fixes the profile.  (A quit
             * during a dead pipe falls through to the last gasp on a
             * FRESH pipe below.) */
            if (!g_rpc_dead
                && PeekNamedPipe(h, NULL, 0, NULL, NULL, &avail)) {
                bp_rpc_act_t none;
                memset(&none, 0, sizeof none);
                int n = nonce++;
                char needle[40];
                _snprintf(needle, sizeof needle, "\"nonce\":\"%d\"", n);
                /* r39: if the loop's last frame was ALREADY the quit
                 * clear, do not spend a second limiter slot on a
                 * redundant one -- the op-2 CLOSE right behind it is
                 * what tears the session down.  r45: a session that
                 * never showed an activity (a video-only session under
                 * the audio-only gate) has nothing to clear either --
                 * the CLOSE alone is the goodbye. */
                int already_cleared = (g_rpc_have_any
                                      && !g_rpc_have.valid)
                                     || !g_rpc_sent_ever;
                int ack = 0;
                if (already_cleared) {
                    ack = 1;   /* the quit clear IS the goodbye */
                    RPCLOG("rpc: exit: the loop's last frame was already the clear (or nothing was ever shown) -- the op-2 CLOSE alone is the goodbye");
                } else {
                    /* THE r41 COOLDOWN WAIT: "call as soon as the 4
                     * second timer is over."  The floor part first
                     * (time since the last send), then the window
                     * drain (a burst's 5th frame holds the window full
                     * for at most ~4s more; floor-spaced sends age the
                     * oldest out within ~4s of any slot, so the total
                     * wait is bounded).  A stat tells the story when
                     * the wait actually bites. */
                    /* r47: THE WAIT CANNOT END EARLY.  The r46 exit block
                     * waited with a plain WaitForSingleObject on the kick
                     * event -- and the quit's OWN shutdown kick (bp_rpc_stop
                     * sets the event right after dropping g_rpc_run) woke
                     * it, so the goodbye went out BEFORE the cooldown was
                     * over: the bench shows it 3436ms after the last frame,
                     * the field's r46 log the same shape -- straight onto
                     * Discord's edge, discarded.  Now the wait loops (in
                     * drain slices) until the floor is REALLY satisfied or
                     * a bounded deadline passes. */
                    DWORD now2 = GetTickCount();
                    DWORD deadline2 = now2 + BP_RPC_CLOSE_GAP_MS + 2000;
                    DWORD wait = 0;
                    int wait_logged = 0;
                    for (;;) {
                        DWORD since = (g_rpc_last_send == 0) ? 0x7fffffff
                                    : (DWORD)(now2 - g_rpc_last_send);
                        wait = (since < BP_RPC_CLOSE_GAP_MS)
                             ? BP_RPC_CLOSE_GAP_MS - since : 0;
                        if (wait == 0 || (int)(now2 - deadline2) >= 0) break;
                        if (!wait_logged) {
                            wait_logged = 1;
                            RPCLOG("rpc: exit: goodbye waits %lums (last send %lums ago; the close cooldown is %dms)",
                                   (unsigned long)wait, (unsigned long)since,
                                   (int)BP_RPC_CLOSE_GAP_MS);
                        }
                        if (wait > 0 && !g_rpc_clear_stat)
                            stat_emit("rpc: quit clear waiting out the "
                                      "cooldown (%lums -- the goodbye "
                                      "goes out the moment the timer "
                                      "allows)", (unsigned long)wait);
                        g_rpc_clear_stat = 1;
                        if (!rpc_wait_slices(h, wait)) { wait = 0; now2 = GetTickCount(); break; }
                        now2 = GetTickCount();
                    }
                    now2 = GetTickCount();
                    {
                        int wr = rpc_send_activity(h, &none, n, BP_RPC_LARGE_URL);
                        RPCLOG("rpc: exit: goodbye CLEAR sent (nonce %d, write=%d) -- waiting for the ack",
                               n, wr);
                        DWORD t_gb = GetTickCount();
                        ack = wr ? rpc_drain_scan(h, needle, BP_RPC_EXIT_ACK_MS) : 0;
                        if (ack) {
                            /* r46: the goodbye IS a confirmed frame -- it
                             * logs like every other (the r41-r45 exit
                             * logged only its wait, so a report could not
                             * tell whether the clear landed) */
                            stat_emit("rpc: activity CLEARED (echo %lums)",
                                      (unsigned long)(GetTickCount() - t_gb));
                        }
                    }
                }
                RPCLOG("rpc: exit: op-2 CLOSE (ack=%d, run=%d)", ack, (int)g_rpc_run);
                rpc_send_frame(h, RPC_OP_CLOSE,
                               "{\"code\":1000,\"message\":\"client "
                               "shutdown\"}");
                /* r47: the goodbye's lines must OUTLIVE the process.  The
                 * field's r46 log ends at the UI thread's stat_flush
                 * (WM_DESTROY) -- everything the RPC thread logged after it
                 * (the goodbye, "stopped", "down") sat in the stdio buffer
                 * and the process took it away: the report could not show
                 * whether the close's clear ever went out.  The CRT locks
                 * the FILE per call, so a flush from this thread is safe. */
                stat_flush();
                if (ack) cleared_at_exit = 1;
                else if (g_rpc_run == 0)
                    stat_emit("rpc: exit clear unacked -- last-gasp "
                              "armed");
            }
        }
        CloseHandle(h);
        if (g_rpc_run) {
            /* a mid-session pipe loss: Discord restarts its IPC server
             * whenever it refreshes or updates (Discord staff,
             * discord-rpc #215) and CLEARS the presence on the way --
             * a routine event, not an error.  r45: the reference
             * client's exponential backoff (1s, doubling to 60s, reset
             * on READY) -- the first reconnect follows in ~1s and
             * RE-SENDS the live state (have reset).  The r38-r44 flat
             * 30s came from an UNOFFICIAL "2 connections per minute"
             * (docs.discord.food) that the official RPC page does not
             * document; it cost the field 30s of dark per reset. */
            DWORD bo = rpc_backoff_next();
            stat_emit("rpc: pipe lost (gle=%lu) -- reconnecting in "
                      "~%lums (exponential backoff, reset on READY)",
                      (unsigned long)g_rpc_gle, (unsigned long)bo);
            rpc_backoff_sleep(bo);
        }
    }
    /* thread end: the exit LAST GASP -- only when something was sent
     * this thread's life AND no live pipe acked our goodbye */
    if (!cleared_at_exit) rpc_last_gasp();
    return 0;
}

/* ---- the API (UI thread) -------------------------------------------------- */

/* the last art identity the sampler saw (bumped by every install via
 * bp_rpc_art_refreshed -- a same-address remalloc can never fake it)
 * + the hash sampled under that identity (re-samples stay free) */
static DWORD g_art_seen_gen = (DWORD)-1;
static char  g_art_seen_hash[65];

/* sample the player state into the latest-wins slot.  Cheap (one lock,
 * no pipe I/O); called from the open paths, TogglePlayPause, SeekCommit,
 * the settle window, speed_commit, the SMTC button rows and the taskbar
 * buttons.  A dormant client is a no-op. */
static void bp_rpc_update(const char *why) {
    if (!g_rpc_cs_init || !g_rpc_thread_alive) return;
    bp_rpc_act_t a;
    memset(&a, 0, sizeof a);
    /* r45: RPC IS FOR AUDIO ONLY ("Remove videos appearing on RPC
     * completely.  RPC is only for audio and audio files").  A
     * container that carries a VIDEO stream is a video -- mp4, mkv and
     * webm all land in MEDIA_MP4 with video_track set -- and it NEVER
     * publishes a presence, never uploads its poster.  What keeps the
     * presence: the pure audio types (wav / mp3 / opus) and an
     * audio-only MP4 container (m4a / alac: MEDIA_MP4 with no video
     * track).  A video therefore samples as a BLANK want, which the
     * r42 transition debounce resolves into a clear (or into the next
     * audio track's frame, one transition, no flash). */
    int is_video = (g_app.type == MEDIA_MP4 && g_app.video_track != NULL);
    if (g_app.type != MEDIA_NONE && g_app.is_playing && !is_video) {
        a.valid = 1;
        a.playing = !g_app.is_paused;
        /* the track title: the tag title, else the file's base name */
        const char *t = g_app.meta.title;
        if (!t[0]) {
            const char *p = g_load_result.path[0]
                          ? g_load_result.path
                          : (g_app.playlist.files
                             && g_app.playlist.current >= 0
                             && g_app.playlist.current < g_app.playlist.count
                                ? g_app.playlist.files[
                                      g_app.playlist.current] : "");
            if (p[0]) {
                t = declog_basename(p);
                char base[280];
                snprintf(base, sizeof base, "%s", t);
                char *dot = strrchr(base, '.');
                char *sl = strrchr(base, '\\');
                if (dot && (!sl || dot > sl)) *dot = 0;
                snprintf(a.title, sizeof a.title, "%s", base);
                t = a.title;
            }
        }
        if (t[0]) snprintf(a.title, sizeof a.title, "%s", t);
        /* the artist tag: feeds the state line while playing (and the
         * cover hover); no artist = NO state line, NO hover text --
         * "BranPlayer" must not appear anywhere but the header */
        if (g_app.meta.artist[0])
            snprintf(a.artist, sizeof a.artist, "%s", g_app.meta.artist);
        /* r44: the album tag rides the snapshot -- the cover's hover
         * text ("when hovering over the large_image it should show the
         * album name").  An absent tag leaves the hover empty. */
        if (g_app.meta.album[0])
            snprintf(a.album, sizeof a.album, "%s", g_app.meta.album);
        /* position/duration from the audio ledger (ms) */
        if (g_app.audio_sample_rate > 0) {
            int64_t pos = g_app.playback_sample;
            int64_t tot = g_app.total_samples > 0
                          ? g_app.total_samples : g_app.audio_sample_count;
            if (pos < 0) pos = 0;
            a.pos_ms = pos * 1000 / g_app.audio_sample_rate;
            a.dur_ms = tot > 0 ? tot * 1000 / g_app.audio_sample_rate : 0;
        }
        if (a.dur_ms > 0 && a.pos_ms > a.dur_ms) a.pos_ms = a.dur_ms;
        /* the effective speed (the boost's momentary 2x rides the same
         * key -- the bar follows whatever is actually audible) */
        a.rate  = speed_effective();
        a.tick_ms = GetTickCount();
        /* the embedded cover: hashed ONCE per install (the generation
         * counter -- not the pointer -- decides; the seen-hash cache
         * keeps re-samples free) */
        DWORD gen = (DWORD)g_art_gen;
        if (gen != g_art_seen_gen) {
            g_art_seen_gen = gen;
            const uint8_t *ad = g_app.meta.art_data;
            int as = g_app.meta.art_size;
            if (ad && as > 32 && as <= BP_ART_MAX_BYTES) {
                bp_sha256_hex(ad, as, a.art_hash);
                stat_emit("rpc: art embedded (%d bytes, %.16s)",
                          as, a.art_hash);
            } else if (ad && as > BP_ART_MAX_BYTES) {
                stat_emit("rpc: art too big (%d bytes) -- default cover",
                          as);
            } else {
                stat_emit("rpc: art none -- default cover");
            }
            snprintf(g_art_seen_hash, sizeof g_art_seen_hash, "%s",
                     a.art_hash);
        } else {
            snprintf(a.art_hash, sizeof a.art_hash, "%s",
                     g_art_seen_hash);
        }
    }
    /* THE r42 TRANSITION DEBOUNCE ("it shouldn't clear when a file
     * is actually loading, it should just transition"): the gap
     * between tracks (old session closed, next file opening) samples
     * as an invalid want -- the r41 wire CLEARED there, then sent the
     * next track as a second frame (the field's "takes another frame,
     * then shows the file 4 seconds later").  Now a blank sample is
     * HELD for a short window before it is published: if the next
     * file's want lands inside the window (the normal skip), the OLD
     * frame simply TRANSITIONS to the new one -- one frame, no clear,
     * no flash of an empty profile.  If nothing new arrives within
     * the window, the blank publishes (a real stop: the player
     * finished/closed with no next file).  The QUIT and the hot-off
     * paths are unaffected -- they go through bp_rpc_clear() directly.
     */
    int was_showing = 0;
    EnterCriticalSection(&g_rpc_cs);
    was_showing = g_rpc_want.valid;
    if (!a.valid && was_showing) {
        if (!g_rpc_blank_since) g_rpc_blank_since = GetTickCount();
        DWORD held = (DWORD)(GetTickCount() - g_rpc_blank_since);
        if (held < BP_RPC_BLANK_MS) {
            /* hold the old frame -- the next file may be loading */
            LeaveCriticalSection(&g_rpc_cs);
            RPCLOG("rpc: sample[%s]: BLANK (player type=%d playing=%d paused=%d) -- held in the transition window (%lums of %dms)",
                   why, (int)g_app.type, g_app.is_playing, g_app.is_paused,
                   (unsigned long)held, (int)BP_RPC_BLANK_MS);
            return;                     /* no publish, no kick: the wire
                                           * keeps showing the old track
                                           * until the question resolves */
        }
        /* a real stop: publish the clear now */
        g_rpc_blank_since = 0;
        g_rpc_want = a;
    } else {
        g_rpc_blank_since = 0;
        g_rpc_want = a;
        if (a.valid) InterlockedExchange(&g_rpc_goodbye, 0);   /* r48: a track is showing again -- no goodbye pending */
    }
    LeaveCriticalSection(&g_rpc_cs);
    {
        char kb[160];
        bp_rpc_key_t k;
        rpc_key_of(&a, 0, &k);        /* the trace shows the sampled facts */
        RPCLOG("rpc: sample[%s]: %s valid=%d playing=%d pos=%ldms dur=%ldms rate=%.2f art=%.8s (player type=%d playing=%d paused=%d)",
               why, rpc_key_desc(&k, kb, sizeof kb), a.valid, a.playing,
               (long)a.pos_ms, (long)a.dur_ms, (double)a.rate, a.art_hash,
               (int)g_app.type, g_app.is_playing, g_app.is_paused);
    }
    if (g_rpc_evt) SetEvent(g_rpc_evt);
    /* the cover pipeline (r39: NO CACHE).  The current track's landed
     * slot serves (an in-flight/landed upload for THIS session's art);
     * anything else queues a FRESH upload -- every track, every boot,
     * a brand-new link.  The queued-hash check keeps the open path's
     * double sample from double-touching the host; the failure set
     * keeps a host that said no from getting hammered on every skip. */
    if (a.valid && a.art_hash[0]) {
        int slot_hit = 0;
        EnterCriticalSection(&g_rpc_cs);
        slot_hit = (g_art_slot.gen > 0
                    && strcmp(g_art_slot.hash, a.art_hash) == 0);
        LeaveCriticalSection(&g_rpc_cs);
        if (!slot_hit && !rpc_art_failed(a.art_hash)) {
            int queued = (g_art_item.state != 0
                          && strcmp(g_art_item.hash, a.art_hash) == 0)
                       || (g_art_pending.state != 0
                          && strcmp(g_art_pending.hash, a.art_hash) == 0);
            if (!queued && g_art_thread) {
                rpc_art_queue(a.art_hash, g_app.meta.art_data,
                              g_app.meta.art_size);
            } else if (!queued && !g_art_thread) {
                stat_emit("rpc: art worker down -- default cover");
            }
        }
    }
}

/* the seek settle window: armed at the seek commit; the anim timer
 * re-samples at ~+200/+500/+800/+1100ms so the bar lands where the
 * pipeline ACTUALLY landed (the commit publishes the target; the
 * servo may correct it -- the anchor key absorbs equal predictions
 * and corrects real ones, at most one frame per correction). */
static void bp_rpc_seek_settle(void) {
    if (!g_rpc_cs_init || !g_rpc_thread_alive) return;
    DWORD now = GetTickCount();
    g_rpc_settle_until = now + 1200;
    g_rpc_settle_next  = now + 200;
}

/* the anim-timer drain (WM_TIMER wp==1): cheap, bounded, self-erasing */
static void bp_rpc_settle_tick(void) {
    if (!g_rpc_settle_until) return;
    DWORD now = GetTickCount();
    if (now >= g_rpc_settle_until) { g_rpc_settle_until = 0; return; }
    if ((int32_t)(now - g_rpc_settle_next) >= 0) {
        g_rpc_settle_next = now + 300;
        bp_rpc_update("settle");
    }
}

/* stop/quit: clear the presence (IMMEDIATE -- the quit, the hot-off;
 * also cancels any pending blank) */
static void bp_rpc_clear(const char *why) {
    if (!g_rpc_cs_init) return;
    int was = 0;
    EnterCriticalSection(&g_rpc_cs);
    was = g_rpc_want.valid;
    memset(&g_rpc_want, 0, sizeof g_rpc_want);
    g_rpc_blank_since = 0;
    LeaveCriticalSection(&g_rpc_cs);
    g_rpc_clear_tick = GetTickCount();
    InterlockedExchange(&g_rpc_goodbye, 1);   /* r48: this clear is the goodbye */
    if (was) g_rpc_clear_stat = 0;   /* a NEW goodbye; a repeated clear keeps the stat spent */
    RPCLOG("rpc: clear[%s]: the want is CLEAR now (%s); nothing but the goodbye goes out",
           why, was ? "a track was showing" : "nothing was showing");
    if (g_rpc_evt) SetEvent(g_rpc_evt);
}

/* THE r42 BLANK (the session-close clear, debounced): the player's
 * close-session path (EOF, the next file's open, a playlist advance)
 * used to call bp_rpc_clear directly -- the between-tracks clear the
 * field ordered gone ("it shouldn't clear when a file is actually
 * loading -- it should just transition, one frame").  The blank ARMS
 * the transition timer instead: the RPC thread publishes the clear
 * only if nothing new opens within BP_RPC_BLANK_MS; a next file's
 * want replaces the old one inside the window and the old frame
 * transitions directly into the new track. */
static void bp_rpc_blank(void) {
    if (!g_rpc_cs_init) return;
    int armed = 0;
    EnterCriticalSection(&g_rpc_cs);
    if (g_rpc_want.valid && !g_rpc_blank_since) {
        g_rpc_blank_since = GetTickCount();
        armed = 1;
    }
    LeaveCriticalSection(&g_rpc_cs);
    if (armed) RPCLOG("rpc: blank[session close]: the transition window is ARMED (%dms; a next file inside it transitions, nothing else publishes the clear)",
                      (int)BP_RPC_BLANK_MS);
    if (g_rpc_evt) SetEvent(g_rpc_evt);
}

/* spawn the workers (idempotent).  The critical section + the kick
 * events are created exactly once and survive the threads, so a later
 * restart reuses them. */
static void bp_rpc_start(void) {
    if (g_rpc_thread_alive) return;
    if (!g_rpc_cs_init) {
        InitializeCriticalSection(&g_rpc_cs);
        g_rpc_cs_init = 1;
    }
    if (!g_rpc_evt) g_rpc_evt = CreateEventW(NULL, FALSE, FALSE, NULL);
    if (!g_art_evt) g_art_evt = CreateEventW(NULL, FALSE, FALSE, NULL);
    g_rpc_run = 1;
    g_art_run = 1;
    g_rpc_sent_ever = 0;       /* a new thread's life: the last-gasp gate */
    g_rpc_attempt = 0;
    g_rpc_absent_logged = 0;
    g_rpc_outstanding = 0;     /* r45: the fresh-thread liveness state */
    g_rpc_out_key_set = 0;
    g_rpc_out_min = g_rpc_out_max = 0;
    g_rpc_echo_nonce[0] = 0;
    g_rpc_dead = 0;
    g_rpc_unacked_log = 0;
    g_rpc_silent_since = 0;     /* r48 */
    g_rpc_last_inbound = GetTickCount();
    g_rpc_art_hold_since = 0;
    g_rpc_art_hold_log = 0;
    g_rpc_prev_set = 0;        /* r46: the debounce clock re-arms */
    g_rpc_truth_req_tick = 0;
    g_rpc_truth_fixes = 0;
    g_rpc_goodbye = 0;          /* r48 */
    rpc_backoff_reset();       /* r45: a fresh thread starts the ladder
                                * at its floor */
    rpc_art_cache_purge();      /* the r39 no-cache round: dead links out */
    g_rpc_thread = CreateThread(NULL, 0, bp_rpc_thread, NULL, 0, NULL);
    g_rpc_thread_alive = (g_rpc_thread != NULL);
    if (g_rpc_thread_alive && !g_art_thread) {
        g_art_thread = CreateThread(NULL, 0, bp_rpc_art_thread,
                                    NULL, 0, NULL);
        if (!g_art_thread)
            stat_emit("rpc: art worker spawn failed (default covers)");
    }
    if (!g_rpc_thread_alive)
        stat_emit("rpc: thread spawn failed (RPC disabled this run)");
    else
        stat_emit("rpc: thread up (setting ON -- discord-ipc hunt begins)");
}

/* stop the workers (idempotent): the wanted activity drops to cleared
 * FIRST, the pipe thread gets the kick while it still owns the pipe
 * (so the profile goes dark + the CLOSE goes out -- and if the pipe
 * was already dead, the thread's exit LAST GASP delivers the clear on
 * a fresh connection), then the run flags fall and both threads join
 * bounded.  The 8s join covers the worst last-gasp in full (a 4s
 * handshake + the 500ms ack + the close) -- teardown never waits on a
 * third-party socket beyond that. */
static void bp_rpc_stop(void) {
    if (!g_rpc_thread_alive) return;
    bp_rpc_clear(g_rpc_run ? "stop" : "already stopped");
    g_rpc_run = 0;
    g_art_run = 0;
    if (g_rpc_evt) SetEvent(g_rpc_evt);
    if (g_art_evt) SetEvent(g_art_evt);
    if (g_rpc_thread) {
        /* r41: the quit clear may wait out its cooldown (+ the ack +
         * the close) before it lands -- the join covers that whole
         * goodbye in full (a timeout here would strand the thread and
         * risk the zombie the field keeps reporting).  r48: a dead
         * pipe's last-gasp waits the close cooldown (4.5s) before its
         * own 4s handshake + 3s ack: 13s covers the worst chain. */
        WaitForSingleObject(g_rpc_thread, 13000);
        CloseHandle(g_rpc_thread);
        g_rpc_thread = NULL;
    }
    if (g_art_thread) {
        DWORD w = WaitForSingleObject(g_art_thread, 2500);
        if (w != WAIT_OBJECT_0) {
            /* an upload mid-flight at quit: the worker owns only its
             * own heap bytes and wininet handles; it will exit on the
             * next kick.  Abandon without closing the handle (the
             * thread object frees itself) -- never block teardown on
             * a third-party socket. */
            stat_emit("rpc: art worker still winding down (abandoned)");
        } else {
            CloseHandle(g_art_thread);
            g_art_thread = NULL;
        }
        g_art_run = 0;
    }
    /* drop any queued art (the session is over).  r42: the busy slot
     * now holds NULL (the ownership transfer) -- the worker owns its
     * in-flight buffer and frees it itself; only QUEUED buffers are
     * ours.  The old code freed the stale/busy pointer blindly: a
     * double free after every completed upload, a use-during-free
     * when an upload was still in flight (the field's close crash:
     * bp_rpc_stop+0xf7, ACCESS_VIOLATION inside ntdll's free path). */
    EnterCriticalSection(&g_rpc_cs);
    if (g_art_item.state != 2) {
        free(g_art_item.bytes);
    } else {
        g_art_abandoned = 1;   /* the worker still owns a buffer */
    }
    free(g_art_pending.bytes);
    g_art_item.bytes = NULL;
    g_art_item.state = 0;
    g_art_pending.bytes = NULL;
    g_art_pending.state = 0;
    g_art_item.hash[0] = 0;
    g_art_pending.hash[0] = 0;
    LeaveCriticalSection(&g_rpc_cs);
    g_rpc_thread_alive = 0;
    stat_emit("rpc: stopped (writes=%d conns=%d)", g_rpc_writes,
              g_rpc_conns);
    RPCLOG("rpc: trace: %d truth-poll re-sample request(s) this session", g_rpc_truth_fixes);
    stat_flush();   /* r47: the last lines of the report must reach the file */
}

/* boot (WinMain, right after the settings load): the setting decides
 * whether the client exists at all.  Default OFF. */
static void bp_rpc_boot(void) {
    if (g_set.discord_rpc) {
        stat_emit("rpc: setting ON at boot");
        bp_rpc_start();
    } else {
        stat_emit("rpc: setting OFF at boot (client dormant)");
    }
}

/* hot swap (the settings Apply pipeline) */
static void bp_rpc_enable(int on) {
    if (on) {
        bp_rpc_start();
        bp_rpc_update("enable");
    } else {
        bp_rpc_stop();
    }
}

/* the art-install generation bump: every path that installs embedded
 * art into g_app.meta calls this, so the sampler re-hashes the new
 * bytes even if malloc hands back the same address. */
static void bp_rpc_art_refreshed(void) {
    InterlockedIncrement(&g_art_gen);
}

/* shutdown (WM_DESTROY): stop the threads, best-effort clear first */
static void bp_rpc_shutdown(void) {
    bp_rpc_stop();
    if (!g_rpc_cs_init) return;
    stat_emit("rpc: down (writes=%d conns=%d)", g_rpc_writes,
              g_rpc_conns);
    stat_flush();
}
