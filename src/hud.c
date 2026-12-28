/* hud.c - the turn arrow on the windshield Head-Up Display, while the phone guides.
 *
 * The driver display (src/dim.c) gets the next turn through the media now-playing channel; that channel does
 * not reach the HUD. The HUD renders nav guidance (TBT), which the car's DIMManager.exe draws from built-in
 * glyph atlases. There is no clean app API for it (QtVictoriaIF has no HUD setter), so we speak DIMManager's
 * own language: its FunctionDB server, a synchronous RPC over a named shared-memory queue (slot 14) plus named
 * kernel events, the same mechanism the car's HMIManager uses.
 *
 * Two messages drive the arrow, both found by reverse-engineering DIMManager:
 *   - a "guide"  (funcID 0x000E000D, DimTbTCreatePicture): a TbTPic_ManeuverIcon + four sibling objects. It
 *     tells DimManager which built-in glyph to rasterize and under which key (routeSeqNo, crossNo). Its render
 *     thread drains the request on a <=500 ms poll and rasterizes the glyph into a read-table slot, where it
 *     then persists until the slot is overwritten or deleted.
 *   - an "arrow" (funcID 0x000E0004, TbTArea): an item list that references that key (type 0x2X glyph items)
 *     plus plain text items (distance, road name). The cluster is a STICKY display: a frame that passes the
 *     display gate holds on screen until a newer one replaces it - there is no timeout. The gate passes a keyed
 *     arrow only once its glyph is rasterized; a trailer crossNo of 0xFFFFFFFF passes unconditionally, which we
 *     use for an arrow-less "neutral" frame that still holds the nav layout (speed and limit split to the sides).
 *
 * The hard part is the per-maneuver transition without the cluster ever dropping out of the nav layout. The
 * display gate is the catch: a KEYED arrow is shown only once its glyph is rasterized, and re-guiding a slot
 * that is already on screen does NOT re-rasterize it - so we can never tear down the shown frame before its
 * replacement is confirmed up, or the cluster has a frame-with-no-valid-slot moment and falls out of nav (the
 * per-turn flash we chased for a dozen builds; proven on the tile bench to be exactly this, and load-dependent -
 * an idle bench never showed it, the app's real load did). So each maneuver is a CROSS-FADE on a rising key
 * (bench strategy H3, proven clean on-car): the arrow on screen is always keyed to a slot that is already
 * rasterized (seq S). For a new turn we (1) guide the new glyph into a FRESH key S+1 - the shown frame is
 * untouched, nothing is deleted; (2) keep the frame already on screen flowing on the heartbeat (the old arrow,
 * or the neutral if we were on a straight), so nav holds through the whole render window; (3) after a
 * conservative wait (the async render poll is <=500 ms; we give it much more, HUD_SWITCH_MS, because it promotes
 * slower under the app's load than on the idle bench) switch to the keyed arrow on S+1, which by now passes the
 * gate; (4) a beat LATER - never on the switch tick, because we cannot tell whether the gate showed or dropped
 * the switch frame, and reaping a slot the shown frame still depends on is itself the flash - delete <= S,
 * reaping the old slot. S := S+1 for next time; the key only ever rises, so a guide always rasterizes a fresh
 * glyph (re-using a key would silently keep the old picture). A straight/arrive maneuver has no turn glyph. If it
 * FOLLOWS A TURN (a keyed arrow is on a rasterized slot) we do NOT swap to the unconditional neutral: the neutral
 * both leaves the keyed path AND drops the glyph items, a two-fold structure change DimManager cannot promote in
 * one frame under load, so for a beat it has no finished frame and the cluster falls back to the sticky old arrow
 * before the neutral lands - a second, subtler form of the same tear-down flash (the arrive/straight flash).
 * Instead we hide the glyph on the arrow's OWN slot (keyed-hide: the same item structure, ambRoadNum 2 blanks the
 * HUD pictograph while the DIM banner stays) - no structure change, no gap, the old arrow never flashes back, and
 * the slot is reaped later by the next turn's cross-fade. The unconditional neutral is used only with no rasterized
 * arrow in hand (cold start, or a straight after a straight), where there is nothing to tear down.
 *
 * Like the car's own navigation, the HUD arrow lights only as the turn APPROACHES, while the driver display keeps
 * the turn the whole time. The cluster splits one frame across both surfaces by the Item's ambRoadNum: with 0 the
 * turn pictograph is drawn on the HUD AND the DIM banner; with 2 the HUD fetches the (empty, for an AA turn) exit
 * sub-image and so goes blank, while the DIM banner - drawn from the ManeuverIcon direction, independent of
 * ambRoadNum - still shows it. So we send the keyed arrow either way and set ambRoadNum from the distance: within
 * hud_near_m() of the car -> 0, beyond it -> 2 (near in town, further out at speed - road speed is the GNSS
 * course-over-ground, car_speed_kmh, src/car.c; the distance comes from the phone in metres, ui_state.distance_m).
 * The glyph keeps rasterizing while far, so it is ready the instant the car comes in range. The HUD's own TEXT
 * banner is the combined "<dist> <road>" string (itemID 8, NAME_BOTH), separate from the DIM banner (itemIDs
 * 1/2/3 + the ManeuverIcon); so the FAR frame ALSO leaves itemID 8 empty, and the windshield is left truly clear
 * (speed and limit only) while the driver display keeps the full turn. (RE'd from the tile bench and confirmed
 * on-car: v0.14 var2.)
 *
 * The HUD turn DIRECTION is the ManeuverIcon field routeDir (word 72): a 22.5 deg/step angle clockwise from
 * straight, snapped to the nearest glyph - 0 straight, 2 slight right, 4 right, 6 sharp right, 10 sharp left,
 * 12 left, 14 slight left (180 deg / U-turn has no glyph). The maneuver CLASS is symbolType (word 70): 1 a
 * normal turn, 0x10 a roundabout. crossInfoDspDir (word 76) steers the cluster's own arrow on units that show
 * the TBT area on the driver display (this car shows a map there instead, so it is cosmetic here).
 *
 * The transport is the proven one (RE'd on the car): take the queue mutex, write only when the queue is idle
 * (syncWord 0), lay the message down, raise the server's wake event, then run the 1->2->4->0 flip handshake
 * and self-heal if the server never answers - so a bad moment can only cost one dropped frame, never a hung
 * DimManager.
 *
 * Off by the "head_up_display" setting. The car must have a HUD (this does nothing visible otherwise) and the
 * phone must be guiding. */
#include "unit.h"

/* ---- the DimManager FunctionDB server: queue slot 14 ---- */
static const wchar_t QUEUE_NAME[]    = L"UI_FUNCDB_QUEUE_FUNCTION_14";
static const wchar_t SYNC_NAME[]     = L"UI_FUNCDB_QUEUE_SYNC_FUNCTION_14";   /* a named mutex that serializes writers */
static const wchar_t FUNCWAIT_NAME[] = L"UI_FUNCDB_SERVER_FUNCWAIT_14";       /* the intra-call flip rendezvous */
static const wchar_t WAKE_NAME[]     = L"EVHANDLER_EVNAME_DIMMANAGER.EXE";    /* wakes DimManager's event loop */

#define OFF_WRITE  0x08u                               /* queue header: bytes written */
#define OFF_READ   0x0Cu                               /* read offset */
#define OFF_SYNC   0x10u                               /* syncWord: 0 idle, 1 fresh, 2 reading, 4 dispatched */
#define OFF_DATA   0x14u                               /* the message words begin here; DATA[0] = funcID */
#define QMAP_BYTES 0x10410u                            /* the whole mapped object */
#define QCAP_BYTES 0x10400u                            /* the usable capacity */
#define ALREADY_EXISTS 183u                            /* ERROR_ALREADY_EXISTS: the object was the server's, as it must be */

/* the (routeSeqNo, crossNo) slot in DimManager's read-table that AA+ owns and updates in place */
#define HUD_ROUTE 0x0000B3BBu
#define HUD_CROSS 0x00000001u

/* ManeuverIcon word offsets into a guide (DimTbTCreatePicture) message - verified against the capture below */
#define W_CROSSNO   67u
#define W_ROUTESEQ  68u
#define W_SYMTYPE   70u
#define W_CONNDIR   71u
#define W_ROUTEDIR  72u
#define W_CROSSDSP  76u
/* The fifth packed object is TbTPic_LaneInfo; the five objects sum to 356 words, so LaneInfo is wire words
 * 260..361. laneCnt sits 32 words in (after its two 16-int arrays) = word 292 (the capture's value is 3, the
 * lane bar seen under the arrow), then three capacity-16 lane arrays at words 297..344 (per-lane available,
 * route and highlight). To draw no lane bar we zero laneCnt and those arrays; the baked family-10 item that
 * gates the bar stays in place. Real lane markings from the phone (u.lanes) are the next step. */
#define W_LANECNT   292u
#define W_LANEARR   297u                               /* available[16], route[16], highlight[16] = 48 words */

/* ---- a real captured guide (funcID 0x000E000D), routeSeqNo 0xB3BB crossNo 1, a right turn (symbolType 1,
 * routeDir 4). We keep the whole composite (ManeuverIcon + ThreeImagesArea + RoadNumberIcon + ExitNumberIcon
 * + LaneInfo) by value and override only the direction/key scalars (and zero the lane count); the rest is a
 * working, accepted frame.
 * The presence-marker words (0x1E37....) are a foreign heap address the receiver treats as present/absent,
 * never dereferences, so replaying them is safe. */
static const DWORD GUIDE[] = {
  0x000E000D,0x1E37DD30,0x00000003,0x00000001,0x00000007,0x0000000A,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000001,0x00000001,0x00000001,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000001,0x0000B3BB,0xFFFFFFFF,0x00000001,0x00001011,
  0x00000004,0x00000001,0x00000000,0x00000000,0x00000002,0x00000013,0x00000001,0xFFFFFFFF,
  0x00000000,0x00000000,0x0000000F,0x00000013,0x1E37DF70,0x00000002,0x00000006,0x0000000C,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000001,0x00000001,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x1E37E030,0x00000005,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000001,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x7FFFFFFF,
  0x000000FF,0x000000FF,0x000000FF,0x000000FF,0x000000FF,0x000000FF,0x000000FF,0x000000FF,
  0x000000FF,0x00000000,0x00007FFF,0x00007FFF,0xFFFFFFFF,0x7FFFFFFF,0x000000FF,0x000000FF,
  0x000000FF,0x000000FF,0x000000FF,0x000000FF,0x7FFFFFFF,0x000000FF,0x000000FF,0x000000FF,
  0x000000FF,0x000000FF,0x000000FF,0x00000000,0x00000000,0x1E37E1A0,0x00000005,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000001,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,0x1E37E2A0,0x00000120,0x00000055,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000001,0x00000000,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000003,0x00000000,0x00000000,0x00000000,
  0x00000000,0x00000040,0x00000004,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000004,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000001,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,
};
#define GUIDE_WORDS (DWORD)(sizeof GUIDE / sizeof GUIDE[0])

/* ---- a known-good captured TbTArea (funcID 0x000E0004; trailer crossNo 0xFFFFFFFF = the gate's unconditional
 * show). At guidance end hud_deactivate() replays it with Header actId 0 and numberOfItems 0: DimManager reads
 * act=0 / deact=<the TBT screen id, 1> as a DEACTIVATE (its own hide path, hideDimNotificationNoEnc, emits the
 * area's chart that way), so the HUD and DIM leave the nav layout and return to their normal view instead of
 * sticking in it. The captured "Calculating..." text at the tail stays in the buffer but is unused when N=0. */
static const DWORD CLEAR[] = {
  0x000E0004,0x16A416F0,0x00000001,0x00000001,0x0000000A,0x16A45A00,0x00000001,0x00000002,
  0x00000003,0x00000004,0x00000005,0x00000006,0x00000007,0x00000008,0x00000009,0x0000000A,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000001,0x00000001,
  0x00000001,0x00000000,0x00000000,0x00000000,0x00000000,0x00000001,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,
  0x00000000,0x00000001,0x00000001,0x00000001,0x00000001,0x00000001,0x00000001,0x00000001,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000001,0x00000001,
  0x00000001,0x00000001,0x00000001,0x00000001,0x00000001,0x00000001,0x00000001,0x00000001,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x0000000C,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x0000000C,
  0x00610043,0x0063006C,0x006C0075,0x00740061,0x006E0069,0x20260067,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,0x00000000,
  0x00000000,0x00000000,0x00000000,0x00000000,0xFFFFFFFF,0xFFFFFFFF,0x00000000,0xFFFFFFFF,
  0x00000000,
};
#define CLEAR_WORDS (DWORD)(sizeof CLEAR / sizeof CLEAR[0])

/* ---- the arrow (TbTArea) item template, exactly as the factory sends it: three text items (Next:, distance,
 * road), five keyed glyph items (type 0x2X, no text), and one combined text item. We keep the layout and fill
 * in our own text. value[i] is the character count of names[i]; it is computed when the frame is built. */
#define ITEMS 10
static const DWORD IT_ID[16]   = { 1,2,3,4,5,6,7,8,9,10, 0,0,0,0,0,0 };
static const DWORD IT_TYPE[16] = { 1,1,1,0x21,0x26,0x27,0,1,0x2A,0x2C, 0,0,0,0,0,0 };
static const DWORD IT_TYPE_NEUTRAL[16] = { 1,1,1,0,0,0,0,1,0,0, 0,0,0,0,0,0 };  /* same text, glyph items off */
static const DWORD IT_ALIGN[16]= { 0,0,0,1,1,1,1,1,1,1, 0,0,0,0,0,0 };
static const DWORD IT_TRUN[16] = { 1,1,1,1,1,1,1,1,1,1, 0,0,0,0,0,0 };
#define NAME_NEXT 0                                    /* "Next:" label */
#define NAME_DIST 1                                    /* distance, e.g. "350 m" */
#define NAME_ROAD 2                                    /* next road / instruction */
#define NAME_BOTH 7                                    /* "<distance> <road>" together */

/* ---- the queue, opened once and kept ---- */
static volatile BYTE *q_base;
static HANDLE q_map, q_mtx, q_funcwait, q_wake;
static int q_ready;

#define LD(off)    (*(volatile DWORD *)(q_base + (off)))
#define ST(off, v) (*(volatile DWORD *)(q_base + (off)) = (DWORD)(v))

static int hud_open(void)
{
  DWORD err;
  if (q_ready) return 1;
  q_map = CreateFileMappingW(INVALID_HANDLE_VALUE, 0, PAGE_READWRITE, 0, QMAP_BYTES, QUEUE_NAME);
  err = GetLastError();
  if (!q_map) return 0;
  if (err != ALREADY_EXISTS) { CloseHandle(q_map); q_map = 0; return 0; }   /* it must be the server's */
  q_base = (volatile BYTE *)MapViewOfFile(q_map, FILE_MAP_ALL_ACCESS, 0, 0, QMAP_BYTES);
  if (!q_base) { CloseHandle(q_map); q_map = 0; return 0; }
  q_mtx = CreateMutexW(0, 0, SYNC_NAME);
  q_funcwait = CreateEventW(0, 0, 0, FUNCWAIT_NAME);
  q_wake = CreateEventW(0, 0, 0, WAKE_NAME);
  if (!q_mtx || !q_funcwait || !q_wake || GetLastError() != ALREADY_EXISTS) {   /* the wake event must pre-exist */
    if (q_mtx) { CloseHandle(q_mtx); q_mtx = 0; }
    if (q_funcwait) { CloseHandle(q_funcwait); q_funcwait = 0; }
    if (q_wake) { CloseHandle(q_wake); q_wake = 0; }
    UnmapViewOfFile((void *)q_base); q_base = 0;
    CloseHandle(q_map); q_map = 0;
    return 0;
  }
  q_ready = 1;
  LOG("[hud] attached to DimManager's turn-by-turn channel");
  return 1;
}

/* one message: write it down and run the flip handshake. 1: the server dispatched it. Mutex-guarded, writes
 * only into an idle queue, and always restores the queue to idle so a miss costs at most one dropped frame. */
static int hud_inject(const DWORD *words, DWORD nwords)
{
  DWORD i, bytes = nwords * 4, sw;
  int released = 0, first2 = -1;

  if (nwords == 0 || bytes > QCAP_BYTES) return 0;
  if (WaitForSingleObject(q_mtx, 2000) != 0) { LOGE("[hud] the queue mutex is held; nothing written"); return 0; }
  sw = LD(OFF_SYNC);
  if (sw != 0) { ReleaseMutex(q_mtx); LOGD("[hud] a call is already pending (sync %u); skipped", sw); return 0; }

  for (i = 0; i < nwords; i++) ST(OFF_DATA + i * 4, words[i]);
  ST(OFF_WRITE, bytes);
  ST(OFF_READ, 0);
  ST(OFF_SYNC, 1);
  SetEvent(q_wake);
  ReleaseMutex(q_mtx);

  for (i = 0; i < 1000u; i++) {                        /* up to ~5 s */
    sw = LD(OFF_SYNC);
    if (sw == 0) return 1;                             /* consumed */
    if (sw == 4 && !released) {                        /* dispatched; let the server out of its flip wait */
      if (WaitForSingleObject(q_mtx, 2000) == 0) { if (LD(OFF_SYNC) == 4) ST(OFF_SYNC, 0); ReleaseMutex(q_mtx); }
      SetEvent(q_funcwait);
      released = 1;
    } else if (sw == 2) {
      if (first2 < 0) first2 = (int)i;
      else if ((int)i - first2 > 200 && !released) {   /* stuck reading ~1 s: force the release */
        if (WaitForSingleObject(q_mtx, 2000) == 0) { if (LD(OFF_SYNC) != 0) ST(OFF_SYNC, 0); ReleaseMutex(q_mtx); }
        SetEvent(q_funcwait);
        released = 1;
      }
    } else if (sw == 1 && i >= 200u) {                 /* the wake never reached the server */
      if (WaitForSingleObject(q_mtx, 2000) == 0) { if (LD(OFF_SYNC) == 1) ST(OFF_SYNC, 0); ReleaseMutex(q_mtx); }
      LOGE("[hud] DimManager did not wake; restored the queue");
      return 0;
    }
    Sleep(5);
  }
  if (WaitForSingleObject(q_mtx, 2000) == 0) { if (LD(OFF_SYNC) != 0) ST(OFF_SYNC, 0); ReleaseMutex(q_mtx); }
  return released;
}

/* ---- text: AA gives UTF-8; the TbTArea names are UTF-16LE, length-prefixed, padded to a word ---- */
static int utf8_to_u16(u16 *out, int cap, const char *s)
{
  int n = 0;
  while (*s && n < cap - 1) {
    unsigned c = (unsigned char)*s++;
    if (c < 0x80) {
      /* ascii */
    } else if ((c & 0xE0) == 0xC0) {
      unsigned c2 = (unsigned char)*s;
      if ((c2 & 0xC0) == 0x80) { s++; c = ((c & 0x1F) << 6) | (c2 & 0x3F); } else c = '?';
    } else if ((c & 0xF0) == 0xE0) {
      unsigned c2 = (unsigned char)s[0], c3 = (unsigned char)s[1];
      if ((c2 & 0xC0) == 0x80 && (c3 & 0xC0) == 0x80) { s += 2; c = ((c & 0x0F) << 12) | ((c2 & 0x3F) << 6) | (c3 & 0x3F); } else c = '?';
    } else if ((c & 0xF8) == 0xF0) {                   /* beyond the basic plane: one replacement glyph */
      unsigned c2 = (unsigned char)s[0], c3 = (unsigned char)s[1], c4 = (unsigned char)s[2];
      if ((c2 & 0xC0) == 0x80 && (c3 & 0xC0) == 0x80 && (c4 & 0xC0) == 0x80) s += 3;
      c = 0xFFFD;
    } else c = '?';
    out[n++] = (u16)c;
  }
  out[n] = 0;
  return n;
}

/* append one name as [u32 charCount][UTF-16LE][pad to a word] */
static void put_name(DWORD *b, int *w, const u16 *s, int n)
{
  int i;
  DWORD cur = 0;
  b[(*w)++] = (DWORD)n;
  for (i = 0; i < n; i++) { if (i & 1) b[(*w)++] = cur | ((DWORD)s[i] << 16); else cur = s[i]; }
  if (n & 1) b[(*w)++] = cur;
}

/* ---- inject one guide: pick the glyph (class + direction) under our fixed key ---- */
static int hud_guide(DWORD symbolType, DWORD routeDir, DWORD connectDir, DWORD crossDsp, DWORD seq)
{
  static DWORD g[GUIDE_WORDS];
  memcpy(g, GUIDE, sizeof g);
  g[W_CROSSNO]  = HUD_CROSS;
  g[W_ROUTESEQ] = seq;
  g[W_SYMTYPE]  = symbolType;
  g[W_CONNDIR]  = connectDir;
  g[W_ROUTEDIR] = routeDir;
  g[W_CROSSDSP] = crossDsp;
  g[W_LANECNT] = 0;                                    /* no lane bar yet; AA lanes come next */
  { int k; for (k = 0; k < 48; k++) g[W_LANEARR + k] = 0; }
  return hud_inject(g, GUIDE_WORDS);
}

/* which turn sub-image the Item's ambRoadNum selects - and the per-surface lever. The cluster splits one 0xA06
 * frame across both surfaces by it: ARROW (0) draws the pictograph on the HUD AND the DIM banner; HIDE (2) points
 * at the exit sub-image, which an AA surface turn does not have, so the HUD pictograph goes blank while the DIM
 * banner - drawn from the guide's ManeuverIcon direction, independent of ambRoadNum - still shows the turn.
 * (RE'd from the on-car tile photos: one frame, two surfaces.) */
#define HUD_AMB_ARROW 0u
#define HUD_AMB_HIDE  2u

/* ---- build one TbTArea and inject it: the text items (always) plus, for an arrow, the keyed glyph items.
 * crossNo is the trailer key: HUD_CROSS keys the glyph to our slot (the gate shows it only once the glyph is
 * rasterized); 0xFFFFFFFF tells the gate to show the frame unconditionally, for the arrow-less neutral layout.
 * ambNo picks the HUD's turn sub-image: HUD_AMB_ARROW shows it, HUD_AMB_HIDE blanks it (the DIM banner stays). */
static int hud_tbt(const char *dist, const char *road, const DWORD *it_type, DWORD crossNo, DWORD ambNo, int combined, DWORD seq)
{
  static DWORD a[6 + 6 * 16 + 16 * 128 + 5];           /* header + six 16-arrays + sixteen names + trailer */
  static u16 names16[16][180];
  static char both[240];
  int len[16], i, w = 0;

  memset(len, 0, sizeof len);
  len[NAME_NEXT] = utf8_to_u16(names16[NAME_NEXT], 180, "Next:");
  len[NAME_DIST] = utf8_to_u16(names16[NAME_DIST], 180, dist);
  len[NAME_ROAD] = utf8_to_u16(names16[NAME_ROAD], 180, road);
  if (combined) {                                      /* itemID 8 (NAME_BOTH) is the HUD's own text banner; left empty it blanks the HUD text - the DIM banner (1/2/3) is unaffected */
    fmt(both, sizeof both, "%s%s%s", dist, (dist[0] && road[0]) ? " " : "", road);
    len[NAME_BOTH] = utf8_to_u16(names16[NAME_BOTH], 180, both);
  }

  a[w++] = 0x000E0004;                                 /* funcID = TbTArea */
  a[w++] = 1;                                           /* Header presence marker (opaque, non-zero) */
  a[w++] = 1;                                           /* tbtTypeActivationIdentifier: show */
  a[w++] = 1;                                           /* tbtTypeDeActivationIdentifier */
  a[w++] = ITEMS;                                       /* numberOfItems */
  a[w++] = 1;                                           /* Item presence marker */
  for (i = 0; i < 16; i++) a[w++] = IT_ID[i];
  for (i = 0; i < 16; i++) a[w++] = it_type[i];
  for (i = 0; i < 16; i++) a[w++] = IT_ALIGN[i];
  for (i = 0; i < 16; i++) a[w++] = IT_TRUN[i];
  for (i = 0; i < 16; i++) a[w++] = 0;                  /* select */
  for (i = 0; i < 16; i++) a[w++] = (DWORD)len[i];      /* value = each name's character count */
  for (i = 0; i < 16; i++) put_name(a, &w, names16[i], len[i]);
  a[w++] = seq;                                        /* trailer: routeSeqNo - the key this frame references; rises per maneuver */
  a[w++] = crossNo;                                    /* tbtInfoCrossNo: HUD_CROSS keyed, 0xFFFFFFFF unconditional */
  a[w++] = 0xFFFFFFFF;                                 /* notGuideTbtInfoNo */
  a[w++] = ambNo;                                       /* ambRoadNum: HUD_AMB_ARROW shows the HUD pictograph, HUD_AMB_HIDE blanks it (DIM banner unaffected) */
  a[w++] = 1;                                           /* isApproachingTbT */
  return hud_inject(a, (DWORD)w);
}

/* NEAR: the turn on both surfaces - ambRoadNum shows the HUD pictograph, and the combined itemID-8 text is the
 * HUD's own text banner. */
static int hud_arrow(const char *dist, const char *road, DWORD seq)   { return hud_tbt(dist, road, IT_TYPE, HUD_CROSS, HUD_AMB_ARROW, 1, seq); }
/* FAR: the windshield goes clear while the driver display keeps the turn. HUD_AMB_HIDE blanks the HUD pictograph;
 * leaving the itemID-8 combined name empty blanks the HUD text banner; the DIM banner (itemIDs 1/2/3 + the
 * ManeuverIcon) is untouched. Confirmed on-car as v0.14 var2. */
static int hud_far(const char *dist, const char *road, DWORD seq)     { return hud_tbt(dist, road, IT_TYPE, HUD_CROSS, HUD_AMB_HIDE, 0, seq); }
/* KEYED-HIDE: a straight/arrive that FOLLOWS a turn. The same keyed slot and item structure as the arrow (so the
 * cluster does no re-layout), HUD_AMB_HIDE blanks the pictograph; unlike hud_far the combined flag follows near so
 * the HUD text banner is kept in town. Lets a straight hold nav on the arrow's own rasterized slot instead of the
 * unconditional neutral, whose two-fold structure change tears down under load (the arrive/straight flash). */
static int hud_hide(const char *dist, const char *road, int combined, DWORD seq) { return hud_tbt(dist, road, IT_TYPE, HUD_CROSS, HUD_AMB_HIDE, combined, seq); }
/* the neutral nav layout: text, no glyph item, shown unconditionally (crossNo 0xFFFFFFFF, no slot dependency) -
 * holds the layout, no arrow. combined=0 drops the HUD text banner too, to hold a clear windshield while far. */
static int hud_neutral(const char *dist, const char *road, int combined) { return hud_tbt(dist, road, IT_TYPE_NEUTRAL, 0xFFFFFFFFu, HUD_AMB_ARROW, combined, HUD_ROUTE); }

/* ---- the frame currently on screen, so the heartbeat can re-assert exactly it (an arrow keyed to a rasterized
 * slot, or the neutral) and a cross-fade can hold it untouched while the next glyph renders into a fresh key.
 * One hud thread, so file-static is fine. ---- */
static int  cm_kind;                                   /* 0 = neutral shown, 1 = keyed arrow shown, 2 = keyed-hide shown (straight after a turn) */
static DWORD cm_seq;                                   /* the key the shown keyed frame references (cm_kind 1 arrow, 2 keyed-hide) */
static int  cm_near;                                   /* arrow: near=1 shows the pictograph, far=0 clears the HUD; neutral: the combined-text flag */
static char cm_dist[64], cm_road[176];                 /* the shown frame's text, so the heartbeat repeats it verbatim */

static int hud_commit_neutral(const char *dist, const char *road, int near)
{
  cm_kind = 0; cm_near = near;
  fmt(cm_dist, sizeof cm_dist, "%s", dist);
  fmt(cm_road, sizeof cm_road, "%s", road);
  return hud_neutral(dist, road, near);
}
static int hud_commit_arrow(DWORD seq, const char *dist, const char *road, int near)
{
  cm_kind = 1; cm_seq = seq; cm_near = near;
  fmt(cm_dist, sizeof cm_dist, "%s", dist);
  fmt(cm_road, sizeof cm_road, "%s", road);
  return near ? hud_arrow(dist, road, seq) : hud_far(dist, road, seq);
}
static int hud_commit_hide(DWORD seq, const char *dist, const char *road, int near)   /* straight/arrive after a turn: hide the glyph on the arrow's own rasterized slot (near keeps the HUD text banner) */
{
  cm_kind = 2; cm_seq = seq; cm_near = near;
  fmt(cm_dist, sizeof cm_dist, "%s", dist);
  fmt(cm_road, sizeof cm_road, "%s", road);
  return hud_hide(dist, road, near, seq);
}
static int hud_resend_committed(void)                  /* re-assert the shown frame verbatim: holds it on screen, and (for a keyed frame) its slot is already rasterized so the gate keeps passing it */
{
  if (cm_kind == 1) return cm_near ? hud_arrow(cm_dist, cm_road, cm_seq) : hud_far(cm_dist, cm_road, cm_seq);
  if (cm_kind == 2) return hud_hide(cm_dist, cm_road, cm_near, cm_seq);   /* keyed-hide (straight after a turn): glyph blanked on the arrow's own live slot */
  return hud_neutral(cm_dist, cm_road, cm_near);
}

/* leave the nav layout at guidance end: the captured frame with Header actId->0 and numberOfItems->0, which
 * DimManager reads as a deactivate of the TBT screen (deactId stays 1 = the screen id; crossNo 0xFFFFFFFF in
 * the trailer keeps the display gate passing, else the frame is dropped and nothing changes). */
static int hud_deactivate(void)
{
  static DWORD d[CLEAR_WORDS];
  memcpy(d, CLEAR, sizeof d);
  d[2] = 0;                                              /* CLEAR[2] = Header tbtTypeActivationIdentifier: 1 -> 0 */
  d[4] = 0;                                              /* CLEAR[4] = numberOfItems: 10 -> 0 */
  return hud_inject(d, CLEAR_WORDS);
}

/* reap read-table slots (DimTbTDeleteRoutePicture): clears every slot with routeSeqNo <= seq. Called a beat after
 * a cross-fade switched the shown frame onto the new, higher key (HUD_REAP_MS, never on the switch tick) - we are
 * blind to whether the gate showed or dropped the switch frame, so we let the new arrow re-assert and come up
 * first, then reap the old key it no longer needs. The threshold spares the new key (strictly greater than every
 * key we delete). Precondition: factory nav is off (which the HUD already requires) - then AA+ is the only guider
 * and the only slots this can ever reap are our own (no single-key delete exists; the <= threshold is all we have). */
static int hud_delete_route(DWORD seq)
{
  DWORD d[2];
  d[0] = 0x000E000F;                                   /* DimTbTDeleteRoutePicture */
  d[1] = seq;                                          /* routeSeqNo threshold: clears all slots with routeSeqNo <= seq */
  return hud_inject(d, 2);
}

/* ---- an Android Auto maneuver -> the glyph fields. routeDir drives the HUD arrow; crossInfoDspDir drives the
 * cluster arrow on units that show the TBT area on the driver display. No HUD glyph exists for a U-turn, so it
 * takes the nearest sharp turn. ---- */
static void map_dir(int sign, DWORD *sym, DWORD *rdir, DWORD *cdir, DWORD *cdsp)
{
  *sym = 1;                                             /* normal-turn class */
  *cdir = 0;                                            /* a plain arrow, no drawn cross-roads */
  switch (sign) {
    case AA_SIGN_STRAIGHT:    *rdir = 0;  *cdsp = 0; break;
    case AA_SIGN_SLIGHT_RIGHT:*rdir = 2;  *cdsp = 1; break;
    case AA_SIGN_RIGHT:       *rdir = 4;  *cdsp = 2; break;
    case AA_SIGN_SHARP_RIGHT: *rdir = 6;  *cdsp = 3; break;
    case AA_SIGN_U_RIGHT:     *rdir = 6;  *cdsp = 3; break;   /* no U glyph: nearest sharp right */
    case AA_SIGN_SHARP_LEFT:  *rdir = 10; *cdsp = 5; break;
    case AA_SIGN_U_LEFT:      *rdir = 10; *cdsp = 5; break;   /* no U glyph: nearest sharp left */
    case AA_SIGN_LEFT:        *rdir = 12; *cdsp = 6; break;
    case AA_SIGN_SLIGHT_LEFT: *rdir = 14; *cdsp = 7; break;
    case AA_SIGN_FORK_RIGHT:  *rdir = 2;  *cdsp = 1; break;   /* keep right */
    case AA_SIGN_FORK_LEFT:   *rdir = 14; *cdsp = 7; break;   /* keep left */
    case AA_SIGN_MERGE:       *rdir = 0;  *cdsp = 0; break;
    case AA_SIGN_ROUND_RIGHT: *sym = 0x10; *rdir = 4;  *cdsp = 2; break;   /* roundabout class */
    case AA_SIGN_ROUND_LEFT:  *sym = 0x10; *rdir = 12; *cdsp = 6; break;
    case AA_SIGN_THERE:       *rdir = 0;  *cdsp = 0; break;   /* arriving */
    case AA_SIGN_FERRY:
    default:                  *rdir = 0;  *cdsp = 0; break;
  }
}

/* how the thread paces a maneuver cross-fade. Two waits, both deliberately generous because we are blind to the
 * render: hud_inject tells us a message was DISPATCHED, never whether the gate SHOWED or DROPPED it.
 *  - HUD_SWITCH_MS: hold the frame already on screen this long after guiding the new glyph, then switch to it.
 *    The async render poll is <=500 ms, but it promotes slower under the app's load than on the idle bench, so
 *    we wait well past it (the bench proved ~1.2 s too short; we take a wide margin, tunable down once a drive
 *    confirms it is flash-free). If it is still too short the switch frame is simply gate-dropped and the old
 *    arrow holds (sticky); the per-tick re-assert keeps retrying until the glyph renders, so it appears a little
 *    late, never a flash.
 *  - HUD_REAP_MS: reap the OLD key only this long AFTER the switch, never on the switch tick. We cannot see that
 *    the switch frame actually took, so deleting the old slot on the same tick could orphan a still-shown old
 *    arrow (the gate drops a frame whose slot vanished) - the very flash we are killing. Waiting a beat, while
 *    re-asserting the new arrow every tick so a late-rendering glyph promotes, guarantees the new frame is up
 *    before its predecessor's slot is reaped. The rule: never run a delete on a tick that changed the shown frame. */
#define HUD_SWITCH_MS  3500u
#define HUD_REAP_MS    1000u
#define HUD_REFRESH_MS  700u
/* guidance can drop for a moment mid-route - a reroute, a tap on the phone's map, a transient non-guiding state
 * the phone sends (AA 0x8003 state 2). Deactivating on the first such tick blinks the HUD out of the nav layout,
 * so hold the last (still-passing) frame this long before a real deactivate; a brief drop then never shows, and
 * a true guidance end still clears after the grace. (This is unrelated to the per-turn flash - that was the
 * gate-drop from re-keying the shown slot every maneuver, fixed by the rising-key cross-fade above.) */
#define HUD_END_GRACE 3000u

/* ---- how close a turn must be before the ARROW lights on the windshield, by road speed. The driver display
 * shows the turn the whole time (src/dim.c); the HUD, like the car's own navigation, raises the arrow only on
 * approach - near in town, from much further out on the highway. Speed is the GNSS course-over-ground
 * (car_speed_kmh, src/car.c); with no fix yet (-1) a middle distance is used. Tune the three bands to taste. */
static int hud_near_m(int speed_kmh)
{
  if (speed_kmh < 0)  return 450;                      /* no GPS fix yet: a sensible middle distance */
  if (speed_kmh < 50) return 150;                      /* town, under ~30 mph: about 500 ft */
  if (speed_kmh < 90) return 500;                      /* arterial/rural, ~30-55 mph: about 0.3 mi */
  return 1600;                                         /* highway, over ~55 mph: about 1 mile */
}

/* ---- the thread ---- */
static DWORD hud_thread(void *unused)
{
  static ui_state u;
  int active = 0, last_sign = -1, pending = 0, reap_armed = 0, end_pending = 0;
  DWORD seq_hwm = HUD_ROUTE, pend_seq = HUD_ROUTE;      /* seq_hwm: the highest key ever allocated; only ever rises, so every guide rasterizes a fresh glyph. pend_seq: the key the cross-fade is rendering into */
  DWORD guide_at = 0, frame_at = 0, switch_at = 0, reap_arg = 0, end_at = 0;
  (void)unused;

  for (;; Sleep(300)) {
    if (!g_set.hud) { if (active && q_ready) hud_deactivate(); active = 0; last_sign = -1; pending = 0; reap_armed = 0; end_pending = 0; continue; }
    if (!hud_open()) continue;                          /* the HMI is not up yet; try again */

    session_ui(&u);
    int sign = (u.sign > 0 && u.sign < AA_SIGNS) ? u.sign : 0;
    int want = u.stage == AA_RUNNING && u.guiding && sign;

    if (!want) {
      if (active) {                                     /* don't tear the layout down on a momentary drop: wait out HUD_END_GRACE first */
        if (!end_pending) { end_pending = 1; end_at = GetTickCount(); }
        else if (GetTickCount() - end_at >= HUD_END_GRACE) {
          hud_deactivate(); active = 0; last_sign = -1; pending = 0; reap_armed = 0; end_pending = 0; cm_dist[0] = cm_road[0] = 0;
          LOG("[hud] guidance ended: the nav layout is deactivated");
        }
      }
      continue;
    }
    end_pending = 0;                                     /* guidance is live again: cancel any pending end */

    int text_changed = !str_eq(u.distance, cm_dist) || !str_eq(u.turn, cm_road);
    int speed = car_speed_kmh();
    int near = u.distance_m >= 0 && u.distance_m <= hud_near_m(speed);   /* within arrow range for this speed */
    DWORD now = GetTickCount();

    if (reap_armed && now - switch_at >= HUD_REAP_MS) {  /* deferred reap: the switched-to arrow has had a beat (and per-tick re-asserts) to come up, so its predecessor's slot is safe to drop now - never on the switch tick itself */
      int rvd = hud_delete_route(reap_arg);
      LOG("[hud] reap <=%u rv=%d tick=%u", reap_arg, rvd, now);
      reap_armed = 0;
    }

    if (!active || sign != last_sign) {                 /* a new maneuver: start a cross-fade (turn) or drop to the neutral (straight/arrive) - without ever tearing down the frame on screen */
      DWORD sym, rdir, cdir, cdsp;
      int new_turning, just_entered = 0;
      map_dir(sign, &sym, &rdir, &cdir, &cdsp);
      new_turning = (rdir != 0);                        /* straight/merge/arrive have no turn glyph */
      LOG("[hud] maneuver %d -> symbolType %u routeDir %u; %s, %s (%d m, %d km/h, %s)%s", sign, sym, rdir, u.distance, u.turn, u.distance_m, speed, near ? "near" : "far", new_turning ? "" : " [straight/arrive]");

      if (!active) {                                    /* cold entry: bring the nav layout up with the unconditional neutral (no slot dependency, never dropped) before any glyph work */
        int rv = hud_commit_neutral(u.distance, u.turn, near);
        LOG("[hud] enter: neutral rv=%d tick=%u", rv, now);
        active = 1; just_entered = 1;
      }

      if (new_turning) {                                /* CROSS-FADE: render the new glyph into a FRESH key while the frame already on screen keeps holding nav; switch only once it is up */
        int rv;
        pend_seq = ++seq_hwm;
        rv = hud_guide(sym, rdir, cdir, cdsp, pend_seq);
        LOG("[hud] guide seq=%u rv=%d tick=%u (holding the shown frame %+d ms)", pend_seq, rv, now, (int)HUD_SWITCH_MS);
        pending = 1; guide_at = frame_at = now;         /* the shown frame (old arrow, or the just-entered neutral) is untouched; the heartbeat below re-asserts it */
      } else {                                          /* straight/arrive: no turn glyph. With a rasterized keyed slot in hand (cm_kind 1 arrow or 2 keyed-hide) hide the glyph on THAT slot - same item structure, no gap - rather than swap to the unconditional neutral, whose two-fold structure change (leave the keyed path AND drop the glyph items) tears down under load. No delete here - we never reap on a tick we change the shown frame; the next turn's reap collects the slot */
        if (!just_entered) {
          if (cm_kind != 0) { int rv = hud_commit_hide(cm_seq, u.distance, u.turn, near); LOG("[hud] straight: keyed-hide seq=%u rv=%d tick=%u", cm_seq, rv, now); }
          else              { int rv = hud_commit_neutral(u.distance, u.turn, near);      LOG("[hud] straight: neutral rv=%d tick=%u", rv, now); }
        }
        pending = 0; frame_at = now;
      }
      last_sign = sign;
    }
    else if (pending) {                                 /* the new glyph is rendering into pend_seq; hold the frame already on screen until it is safely up, then switch (and ARM, not run, the reap of the old key) */
      if (now - guide_at >= HUD_SWITCH_MS) {            /* THE SWITCH (wrap-safe elapsed): point the shown frame at the new slot. If it has not rendered yet the gate just drops this and the old arrow holds - the re-assert below retries until it takes */
        int rv = hud_commit_arrow(pend_seq, u.distance, u.turn, near);
        LOG("[hud] switch seq=%u rv=%d tick=%u (%s); reap <=%u armed +%ums", pend_seq, rv, now, near ? "near/arrow" : "far/clear", pend_seq - 1, HUD_REAP_MS);
        reap_armed = 1; reap_arg = pend_seq - 1; switch_at = now;   /* reap the old key only after HUD_REAP_MS, never this tick (we can't see whether the switch frame took) */
        pending = 0; frame_at = now;
      } else if (now - frame_at >= HUD_REFRESH_MS) {
        hud_resend_committed();                          /* keep the old, already-rasterized frame flowing so nav never drops through the render window */
        frame_at = now;
      }
    }
    else if (cm_kind == 1) {                             /* a turn arrow is up on cm_seq (its glyph is rasterized): NEAR shows the arrow + text, FAR clears the windshield while the driver display keeps the turn */
      if (reap_armed) {                                  /* just switched: re-assert the new arrow EVERY tick (not just on the heartbeat) so a glyph that renders late still promotes before the deferred reap drops the old slot */
        hud_commit_arrow(cm_seq, u.distance, u.turn, near); frame_at = now;
      } else if (near != cm_near) {                      /* crossed the distance line: flip arrow<->clear on the same (rendered) slot - safe, no re-key */
        LOG("[hud] the turn is now %s (%d m, %d km/h)", near ? "near: the HUD shows the arrow" : "far: the HUD is clear, the driver display keeps the turn", u.distance_m, speed);
        hud_commit_arrow(cm_seq, u.distance, u.turn, near); frame_at = now;
      } else if (text_changed || now - frame_at >= HUD_REFRESH_MS) {
        hud_commit_arrow(cm_seq, u.distance, u.turn, near); frame_at = now;
      }
    }
    else if (cm_kind == 2) {                             /* keyed-hide: a straight/arrive following a turn, glyph blanked on the arrow's own rasterized slot. Re-assert on text/near change or the heartbeat - a repeated identical keyed frame does not re-render, so this stays smooth */
      if (text_changed || near != cm_near || now - frame_at >= HUD_REFRESH_MS) {
        hud_commit_hide(cm_seq, u.distance, u.turn, near); frame_at = now;
      }
    }
    else if (text_changed || near != cm_near || now - frame_at >= HUD_REFRESH_MS) {   /* neutral (cm_kind 0): cold start or a straight with no rasterized slot; the unconditional neutral holds the nav layout (HUD text only when near) */
      hud_commit_neutral(u.distance, u.turn, near); frame_at = now;
    }
  }
  return 0;
}

void hud_start(void) { thread_start("head-up display", hud_thread, 0, 0, 252); }
