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
 *     arrow only once its glyph is rasterized; a trailer crossNo of 0xFFFFFFFF passes unconditionally (an
 *     arrow-less "neutral" frame). But the gate only decides SEND vs DROP - the cluster downstream renders a
 *     frame with NO glyph item as the PLAIN (non-nav) layout, so the neutral does NOT hold the nav split; only
 *     a frame carrying a rasterized keyed glyph keeps the cluster in the nav layout.
 *
 * So the rule while guiding is: ALWAYS keep a frame with a rasterized keyed glyph on screen - never a bare
 * neutral - or the cluster drops to the plain layout (this was the per-turn flicker: a city route hits a
 * maneuver change at every turn, a rural one rarely). CreatePicture only rasterizes into an EMPTY slot, so
 * changing the glyph needs a fresh key. We DOUBLE-BUFFER with a rising routeSeqNo (crossNo stays 1): on a
 * maneuver change we guide the new glyph into a fresh slot while the OLD slot - still rasterized - keeps the nav
 * layout up (we show its keyed frame with the HUD pictograph blanked, so no stale direction shows); once the new
 * glyph is ready (~render poll) we point the arrow at the new slot, then DimTbTDeleteRoutePicture(<= old): its
 * ClearTblSeqNo reaps every slot up to the old one, leaving the new, higher one. The slot the arrow points at is
 * thus never empty, so the cluster never leaves the nav layout. A straight/continue/merge maneuver has its own
 * straight-ahead glyph (so it, too, carries a keyed glyph); only arrive/ferry have none, and there we hold the
 * previous slot's keyed frame with the pictograph blanked.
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
 * normal turn, 0x10 a roundabout - whose routeDir is the EXIT arrow, taken from AA's exit bearing (exit 1/2/3 ~
 * 90/180/270 deg, so heading change = 180 - angle), not a fixed exit. crossInfoDspDir (word 76) steers the
 * cluster's own arrow on units that show the TBT area on the driver display (this car shows a map there instead,
 * so it is cosmetic here).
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
static int hud_guide(DWORD routeSeq, DWORD symbolType, DWORD routeDir, DWORD connectDir, DWORD crossDsp)
{
  static DWORD g[GUIDE_WORDS];
  memcpy(g, GUIDE, sizeof g);
  g[W_CROSSNO]  = HUD_CROSS;
  g[W_ROUTESEQ] = routeSeq;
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
static int hud_tbt(DWORD routeSeq, const char *dist, const char *road, const DWORD *it_type, DWORD crossNo, DWORD ambNo, int combined)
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
  a[w++] = routeSeq;                                  /* trailer: routeSeqNo - the slot this frame's keyed glyph lives in */
  a[w++] = crossNo;                                    /* tbtInfoCrossNo: HUD_CROSS keyed, 0xFFFFFFFF unconditional */
  a[w++] = 0xFFFFFFFF;                                 /* notGuideTbtInfoNo */
  a[w++] = ambNo;                                       /* ambRoadNum: HUD_AMB_ARROW shows the HUD pictograph, HUD_AMB_HIDE blanks it (DIM banner unaffected) */
  a[w++] = 1;                                           /* isApproachingTbT */
  return hud_inject(a, (DWORD)w);
}

/* NEAR: the turn on both surfaces - ambRoadNum shows the HUD pictograph, and the combined itemID-8 text is the
 * HUD's own text banner. */
static int hud_arrow(DWORD routeSeq, const char *dist, const char *road)   { return hud_tbt(routeSeq, dist, road, IT_TYPE, HUD_CROSS, HUD_AMB_ARROW, 1); }
/* FAR: the windshield goes clear while the driver display keeps the turn. HUD_AMB_HIDE blanks the HUD pictograph;
 * leaving the itemID-8 combined name empty blanks the HUD text banner; the DIM banner (itemIDs 1/2/3 + the
 * ManeuverIcon) is untouched. Confirmed on-car as v0.14 var2. */
static int hud_far(DWORD routeSeq, const char *dist, const char *road)     { return hud_tbt(routeSeq, dist, road, IT_TYPE, HUD_CROSS, HUD_AMB_HIDE, 0); }
/* the neutral nav layout: text, no glyph item, shown unconditionally - holds the layout, no arrow. combined=0
 * drops the HUD text banner too, to hold a clear windshield while far. */
static int hud_neutral(const char *dist, const char *road, int combined) { return hud_tbt(HUD_ROUTE, dist, road, IT_TYPE_NEUTRAL, 0xFFFFFFFFu, HUD_AMB_ARROW, combined); }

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

/* reap old read-table slots. DimTbTDeleteRoutePicture (ClearTblSeqNo) deletes EVERY slot whose routeSeqNo is
 * <= the one passed - a route-progression "clear up to here", not a single-key delete. We double-buffer with a
 * rising routeSeqNo (a fresh slot per maneuver), so after switching the arrow to the new slot we pass
 * (newSlot - 1) to reap the old slot (and any skipped ones) while the new, higher one survives. */
static int hud_delete_route(DWORD routeSeq)
{
  DWORD d[2];
  d[0] = 0x000E000F;                                   /* DimTbTDeleteRoutePicture -> ClearTblSeqNo(<= routeSeq) */
  d[1] = routeSeq;                                     /* reap every slot with routeSeqNo <= this */
  return hud_inject(d, 2);
}

/* ---- an Android Auto maneuver -> the glyph fields. routeDir drives the HUD arrow; crossInfoDspDir drives the
 * cluster arrow on units that show the TBT area on the driver display. No HUD glyph exists for a U-turn, so it
 * takes the nearest sharp turn. Returns 1 if a glyph should be shown, 0 for the text-only maneuvers (arrive,
 * ferry): "continue straight" and "merge" DO get the straight-ahead glyph (routeDir 0). ---- */
static int map_dir(int sign, int exit_angle, DWORD *sym, DWORD *rdir, DWORD *cdir, DWORD *cdsp)
{
  *sym = 1;                                             /* normal-turn class */
  *cdir = 0;                                            /* a plain arrow, no drawn cross-roads */
  switch (sign) {
    case AA_SIGN_STRAIGHT:    *rdir = 0;  *cdsp = 0; break;   /* straight-ahead glyph */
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
    case AA_SIGN_MERGE:       *rdir = 0;  *cdsp = 0; break;   /* merge ~ continue: the straight-ahead glyph */
    case AA_SIGN_ROUND_RIGHT:                                              /* roundabout: point the exit arrow by AA's exit bearing, */
    case AA_SIGN_ROUND_LEFT: {                                             /* not a fixed 90 deg. exit 1/2/3 ~ angle 90/180/270; heading change = 180 - angle */
      *sym = 0x10;                                                         /* roundabout class */
      if (exit_angle > 0) {
        int hc = (sign == AA_SIGN_ROUND_RIGHT) ? 180 - exit_angle : exit_angle - 180;   /* degrees, + is right; mirrored where traffic circles the other way */
        int steps = ((((hc * 2 + (hc >= 0 ? 22 : -22)) / 45) % 16) + 16) % 16;           /* -> 22.5 deg/step routeDir: 0 straight, 4 right, 12 left */
        *rdir = (DWORD)steps; *cdsp = (DWORD)(steps / 2);
      } else { *rdir = (sign == AA_SIGN_ROUND_RIGHT) ? 4u : 12u; *cdsp = (sign == AA_SIGN_ROUND_RIGHT) ? 2u : 6u; }   /* no angle given: a generic exit */
      break;
    }
    case AA_SIGN_THERE:       *rdir = 0;  *cdsp = 0; return 0;   /* arriving: text only, no glyph */
    case AA_SIGN_FERRY:
    default:                  *rdir = 0;  *cdsp = 0; return 0;   /* ferry / unknown: text only, no glyph */
  }
  return 1;                                             /* a glyph to show */
}

/* how the thread paces a maneuver: wait this long after a guide before showing the keyed arrow (the glyph
 * render runs async on DimManager's <=500 ms poll), then re-assert the current frame on this heartbeat. The
 * cluster is sticky (a frame holds until replaced, no timeout), so the heartbeat just keeps a passing frame
 * flowing - it holds the nav layout and picks up the new glyph the instant it finishes rendering. */
#define HUD_RENDER_MS  1200u
#define HUD_REFRESH_MS  700u
/* guidance can drop for a moment mid-route - a reroute, a tap on the phone's map, an arrival on a multi-stop
 * trip (AA 0x8003 state 2). On the first such tick we clear the arrow pictograph but keep the keyed slot up, so
 * the nav layout holds through a brief pause instead of blinking; only if the pause outlasts this grace do we
 * really deactivate (back to the plain cluster layout). Kept short so the end of a route still clears promptly. */
#define HUD_END_GRACE 4000u

/* ---- how close a turn must be before the ARROW lights on the windshield, by road speed. The driver display
 * shows the turn the whole time (src/dim.c); the HUD, like the car's own navigation, raises the arrow only on
 * approach - near in town, from much further out on the highway. Speed is the GNSS course-over-ground
 * (car_speed_kmh, src/car.c); with no fix yet (-1) a middle distance is used. Tune the three bands to taste. */
static int hud_near_m(int speed_kmh)
{
  if (speed_kmh < 0)   return 500;                     /* no GPS fix yet: a sensible middle distance */
  if (speed_kmh < 60)  return 150;                     /* town, up to ~37 mph: about 500 ft */
  if (speed_kmh < 100) return 500;                     /* arterial/rural, ~37-62 mph: about 0.3 mi */
  return 1600;                                         /* highway, over ~62 mph: about 1 mile */
}

/* ---- the thread. Double-buffered glyph slots so the cluster never leaves the nav layout: a maneuver with a
 * glyph rasterizes into a FRESH routeSeqNo (disp_seq = the slot on screen, pend_seq = the one rendering,
 * alloc_seq = the next id). While the new glyph renders we keep the OLD slot's keyed frame up with the HUD
 * pictograph blanked (nav layout held, no stale direction); once it is ready we point the arrow at the new slot
 * and reap the old (DimTbTDeleteRoutePicture <= pend_seq-1). We never send a bare no-glyph neutral while guiding
 * - the cluster renders that as the plain (non-nav) layout, which was the per-turn flicker; only cold start,
 * before any slot exists, uses it. ---- */
static DWORD hud_thread(void *unused)
{
  static ui_state u;
  static char last_dist[64], last_road[176];
  int active = 0, last_sign = -1, armed = 0, turning = 0, last_near = -1, end_pending = 0;
  DWORD guide_at = 0, frame_at = 0, end_at = 0;
  DWORD disp_seq = 0, pend_seq = 0, alloc_seq = HUD_ROUTE;   /* the slot shown, the slot rendering, the next id to hand out (0 = no slot yet) */
  (void)unused;

  for (;; Sleep(300)) {
    if (!g_set.hud) { if (active && q_ready) hud_deactivate(); active = 0; last_sign = -1; last_near = -1; disp_seq = pend_seq = 0; continue; }
    if (!hud_open()) continue;                          /* the HMI is not up yet; try again */

    session_ui(&u);
    int sign = (u.sign > 0 && u.sign < AA_SIGNS) ? u.sign : 0;
    int want = u.stage == AA_RUNNING && u.guiding && sign;

    if (!want) {
      if (active) {                                     /* guidance paused (reroute, phone map tapped, an arrival - AA 0x8003 state 2): hold the nav layout through the grace before a real teardown */
        if (!end_pending) {
          end_pending = 1; end_at = GetTickCount();
          if (disp_seq) hud_far(disp_seq, last_dist, last_road);   /* clear the arrow but keep the keyed slot up, so the pause holds the nav layout instead of a stale arrow */
        } else if (GetTickCount() - end_at >= HUD_END_GRACE) {
          hud_deactivate(); active = 0; last_sign = -1; last_near = -1; end_pending = 0; last_dist[0] = last_road[0] = 0;
          disp_seq = pend_seq = 0;
          LOG("[hud] guidance ended: the nav layout is deactivated");
        }
      }
      continue;
    }
    end_pending = 0;                                     /* guidance is live again: cancel any pending end */

    int text_changed = !str_eq(u.distance, last_dist) || !str_eq(u.turn, last_road);
    int speed = car_speed_kmh();
    int near = u.distance_m >= 0 && u.distance_m <= hud_near_m(speed);   /* within arrow range for this speed */
    if (active && sign == last_sign && last_near == 1) near = 1;         /* latch: once a turn is near, keep it near for the rest of this maneuver - the distance only shrinks as you approach, so a speed-band edge or a GPS wobble must never drop the arrow back off */
    DWORD now = GetTickCount();

    if (!active || sign != last_sign) {                 /* a NEW maneuver: render its glyph into a fresh slot while the old slot keeps the nav layout up */
      DWORD sym, rdir, cdir, cdsp;
      int has_glyph = map_dir(sign, u.exit_angle, &sym, &rdir, &cdir, &cdsp);
      LOG("[hud] maneuver %d -> symbolType %u routeDir %u; %s, %s (%d m, %d km/h, %s)", sign, sym, rdir, u.distance, u.turn, u.distance_m, speed, near ? "near" : "far");
      turning = has_glyph;                              /* every turn, the straight-ahead (straight/merge) and the roundabout have a glyph; only arrive/ferry do not */
      if (has_glyph) {
        pend_seq = alloc_seq++;                          /* a fresh slot id: CreatePicture only rasterizes into an empty slot, so a new key is what forces the new glyph to render */
        hud_guide(pend_seq, sym, rdir, cdir, cdsp);
        guide_at = frame_at = now;
        armed = 0;
        if (disp_seq) hud_far(disp_seq, u.distance, u.turn);   /* hold the nav layout on the still-live old slot (HUD pictograph blank) through the render */
        else          hud_neutral(u.distance, u.turn, near);   /* cold start: no slot yet - the neutral for a moment (plain-ish, but nav is only just starting) */
      } else {                                           /* arrive/ferry: no glyph. keep the old slot up (blank pictograph, text) so we hold the nav layout rather than drop to plain */
        armed = 1;
        if (disp_seq) hud_far(disp_seq, u.distance, u.turn);
        else          hud_neutral(u.distance, u.turn, near);
        frame_at = now;
      }
      last_near = near;
      active = 1; last_sign = sign;
      fmt(last_dist, sizeof last_dist, "%s", u.distance);
      fmt(last_road, sizeof last_road, "%s", u.turn);
    } else if (turning && !armed) {                     /* glyph still rendering: keep the old slot up, then switch the arrow to the new slot once it has rasterized */
      if (near != last_near) { last_near = near; frame_at = now - HUD_REFRESH_MS; }
      if (text_changed || now - frame_at >= HUD_REFRESH_MS) {
        if (disp_seq) hud_far(disp_seq, u.distance, u.turn);   /* old slot: nav layout held, HUD pictograph blank - never the wrong direction, never plain */
        else          hud_neutral(u.distance, u.turn, near);
        frame_at = now;
        fmt(last_dist, sizeof last_dist, "%s", u.distance);
        fmt(last_road, sizeof last_road, "%s", u.turn);
      }
      if (now - guide_at >= HUD_RENDER_MS) {              /* the new glyph is ready: point the arrow at the new slot, then reap the old slot(s) it displaced */
        if (near) hud_arrow(pend_seq, u.distance, u.turn); else hud_far(pend_seq, u.distance, u.turn);
        hud_delete_route(pend_seq - 1);                  /* ClearTblSeqNo <= pend_seq-1 reaps the old slot (and any skipped ones); the new, higher slot survives */
        LOG("[hud] glyph ready: the arrow is on slot %u (reaped <= %u)", pend_seq, pend_seq - 1);
        disp_seq = pend_seq; pend_seq = 0;
        frame_at = now; armed = 1;
      }
    } else if (turning) {                                /* a turn, armed: heartbeat the keyed arrow on the live slot - NEAR shows the pictograph, FAR blanks it (the driver display keeps the turn) */
      if (near != last_near) {
        LOG("[hud] the turn is now %s (%d m, %d km/h)", near ? "near: the HUD shows the arrow" : "far: the HUD is clear, the driver display keeps the turn", u.distance_m, speed);
        last_near = near; frame_at = now - HUD_REFRESH_MS;   /* (unsigned, wrap-safe) makes the heartbeat fire this tick with the new state */
      }
      if (text_changed || now - frame_at >= HUD_REFRESH_MS) {
        if (near) hud_arrow(disp_seq, u.distance, u.turn); else hud_far(disp_seq, u.distance, u.turn);
        frame_at = now;
        fmt(last_dist, sizeof last_dist, "%s", u.distance);
        fmt(last_road, sizeof last_road, "%s", u.turn);
      }
    } else if (text_changed || now - frame_at >= HUD_REFRESH_MS) {   /* arrive/ferry: keep the old slot up (blank pictograph, text), holding the nav layout */
      if (disp_seq) hud_far(disp_seq, u.distance, u.turn);
      else          hud_neutral(u.distance, u.turn, near);
      frame_at = now;
      fmt(last_dist, sizeof last_dist, "%s", u.distance);
      fmt(last_road, sizeof last_road, "%s", u.turn);
    }
  }
  return 0;
}

void hud_start(void) { thread_start("head-up display", hud_thread, 0, 0, 252); }
