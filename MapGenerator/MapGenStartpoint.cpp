// ============================================================================
// MapGenStartpoint.cpp - the "RMG: Creating starting points" stage
// (sub_598960 @ 0x598e9e - 0x598ebe) and its two steps.
//
// The stage body is a retry loop: it keeps calling its two steps until both
// answer "success".
//
//     0x598e9e  push "RMG: Creating starting points\n", nullsub_1   debug
//     0x598ea8  add esp, 4
//     0x598eab  sub_594B50()       <- step 1, no arguments, answers in AL
//     0x598eb0  cmp al, bl         ; bl is 0 here
//     0x598eb2  jz  0x598eab       ; 0 -> run both steps again
//     0x598eb4  mov ecx, esi       ; this
//     0x598eb6  sub_5A1FB0(this)   <- step 2, answers in AL
//     0x598ebb  cmp al, bl
//     0x598ebd  jz  0x598eab       ; 0 -> run both steps again
//     0x598ebf  push "RMG: Adding tech buildings\n", ...            next stage
//
// A failed run leaves whatever state the failed step produced; the retry does
// not roll anything back. Both steps always answer 1 in practice, so the loop
// runs once.
//
// Decompile: 598E9E_CreatingStartingPoints.c in the project decompile folder.
// ============================================================================

#include "pch.h"
#include "MapGen.h"
#include "MapGenTiming.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <intrin.h>
#include <queue>
#include <windows.h>

// ---------------------------------------------------------------------------
// The two region-size values the floor formula reads are NOT constants - they
// are RMG-instance fields (full note in MapGenMakingSub.cpp):
//
//   dword_ABE15C = this[97] = the map HEIGHT (size_.height)
//   dword_ABE158 = this[96] = the map WIDTH  (size_.width)
//
// sub_597A30 loads the preset INI's [RandomMap] Height / Width into this[26] /
// this[25] (0x597b3d / 0x597a24) and sub_599650 interpolates them into
// this[96] / this[97] (0x599700 / 0x599748). Both land in 70..120, so the 400
// cell floor only bites on the smaller sizes: 70*70*0.03 = 147 -> 400, while
// 120*120*0.03 = 432 stays 432.
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// The starting-point budget is also an instance field: this[20] = the player
// count (this[20] +0x50 = dword_ABE028 = 0xABE028).
//
// sub_596C70 reads it straight off the dialog's player TRACKBAR - 0x596dd3
// GetDlgItem(hDlg, 1003) followed by SendMessageA(hWnd, TBM_GETPOS = 0x400) -
// and sub_5975E0 clamps it to 2..8; the preset INI carries it as [RandomMap]
// NumPlayers (0x597b5c). An earlier reading of this file held it to the constant
// 4, because two OTHER call paths write 4 first (0x7a2494 in sub_7A2330, the
// "RandMap.Sed" scenario build, and 0x596018 in sub_595FB0, the dialog's
// file-load branch). Those run BEFORE the trackbar handler, so the value the
// generator actually sees is the trackbar position. The port passes the player
// count through MapGenConfig::playerCount.
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// dword_ABE030 = this[22] = the rolled TiberiumLayout option (0..100). It is the
// one option field read with ABSOLUTE addressing during generation
// (0x594f49 "fild dword_ABE030" inside sub_594F40), which is why xrefs_to does
// see this read; the preset INI carries it as [RandomMap] TiberiumLayout
// (sub_597A30 @0x597c75). The port reads the rolled globalOptions_.tiberiumLayout.
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// The scenario's [Map] LocalSize = {2, 5, W, H}, which MapClass::VisibleRect
// holds. MapGenMakingSub.cpp carries the same pair for IsWithinUsableArea;
// W and H are size_.width / size_.height.
// ---------------------------------------------------------------------------
static const int kVisibleOffsetX = 2;
static const int kVisibleOffsetY = 5;

// ---------------------------------------------------------------------------
// MapClass::GetMoveError (0x56d230 - 0x56d399).
//
//   idx = coords.X + coords.Y * (MapRect.Height + MapRect.Width + 1)
//   if (idx < 0)                     idx = 0
//   if (idx >= ValidMapCellCount)    idx = ValidMapCellCount - 1
//   return MovementZones[zone][ LevelAndPassability[idx].ZoneArrayIndex ]
//
// The vanilla first runs a bridge branch when its fourth argument is true; the
// generator always passes false, so it is not modelled (it only rewrites the
// coordinate to the bridge's far end).
// ---------------------------------------------------------------------------
int RandomMapGenerator::GetMoveError(CellStruct coords, int movementZone) const
{
    // The vanilla indexes MapClass::MovementZones[nMovementZone] with no test at
    // all; that array holds thirteen tables, so the port only guards the ends.
    if (movementZone < 0 || movementZone >= 13)
        return 0;

    int idx = coords.X + coords.Y * (size_.height + size_.width + 1);
    if (idx < 0)
        idx = 0;
    else if (idx >= static_cast<int>(levelAndPassability_.size()))
        idx = static_cast<int>(levelAndPassability_.size()) - 1;

    const int zoneIndex = levelAndPassability_[static_cast<size_t>(idx)].zoneArrayIndex;
    const std::vector<int>& table = movementZones_[movementZone];
    if (zoneIndex < 0 || zoneIndex >= static_cast<int>(table.size()))
        return 0;
    return table[static_cast<size_t>(zoneIndex)];
}

// ---------------------------------------------------------------------------
// sub_56C510 (0x56c510 - 0x56cb8d) - the movement-zone rebuild.
//
// It tears the thirteen MovementZones tables down, flood-fills a zone number
// into every cell through sub_56CB90 while recording the zone borders in
// MapClass::ZoneConnections, then turns each of the thirteen rows into a
// move-error table (fill + merge the impassable zones into components). It
// answers the number of the zone with the LARGEST run - sub_594B50 reads that
// zone's slot as the reference move error every cell of a region must
// reproduce, and reads each cell's own slot through GetMoveError.
// ---------------------------------------------------------------------------
namespace
{
    // The static table at 0x82A594: thirteen rows of eight ints (read out of the
    // image). Row = the movement zone's index, column = a cell's passability
    // class. The value says how that class fares against a zone of this kind:
    // 1 is "cannot cross", 2 and 3 are the two grades that can. sub_56C510 only
    // ever tests "== 1", and the merge pass below uses the 1s as the set of
    // zones to group.
    const uint8_t kZonePassability[13][8] =
    {
        { 1, 2, 2, 2, 2, 2, 2, 3 },
        { 1, 1, 2, 2, 2, 2, 2, 3 },
        { 1, 1, 1, 2, 2, 2, 2, 3 },
        { 1, 1, 1, 1, 1, 1, 2, 3 },
        { 1, 1, 2, 1, 1, 2, 2, 3 },
        { 1, 2, 2, 1, 1, 2, 2, 3 },
        { 1, 1, 1, 2, 2, 2, 1, 3 },
        { 1, 2, 2, 2, 2, 1, 2, 3 },
        { 1, 1, 1, 2, 2, 1, 2, 3 },
        { 1, 1, 1, 1, 1, 1, 1, 3 },
        { 2, 2, 2, 2, 1, 2, 2, 3 },
        { 2, 2, 2, 1, 1, 2, 2, 3 },
        { 1, 1, 1, 2, 2, 2, 2, 3 },
    };

    // -----------------------------------------------------------------------
    // One scratch cell of MapClass::LevelAndPassability - four bytes, laid out
    // exactly as CellLevelPassabilityStruct (YRpp MapClass.h):
    //
    //     byte 0     the passability class of the cell that seeded the zone
    //     byte 1     the cell's level
    //     word 2     the zone number (ZoneArrayIndex)
    //
    // The zone number is ALWAYS the word at +2; byte +1 keeps the level and the
    // fill never writes it. The decompiles render those word accesses as byte
    // reads/writes at +1, so the assembly is what settles it:
    //
    //     sub_56CB90  0x56cbd6  mov [ebp+2], cx            write the zone
    //                 0x56cbef  mov di, [ebp+2]            read a border's zone
    //                 0x56cbc0  mov al, [ebp+1]            read the level
    //     sub_56C510  0x56c5ac  mov word ptr [eax+2], 0    clear a zone
    //                 0x56c621  mov al, [esi]              read the class byte
    //                 0x56c630  cmp word ptr [esi+2], 0    "already zoned" test
    // -----------------------------------------------------------------------
    inline int ZoneOf(const uint8_t* cell)
    {
        return cell[2] | (cell[3] << 8);
    }

    inline void SetZone(uint8_t* cell, int zone)
    {
        cell[2] = static_cast<uint8_t>(zone & 0xFF);
        cell[3] = static_cast<uint8_t>((zone >> 8) & 0xFF);
    }

    // -----------------------------------------------------------------------
    // Step 2's flood (sub_5A1FB0): an 8-byte node - the cell plus its
    // straight-line distance to the starting point - and a 1-based min-heap
    // over POINTERS to those nodes.
    //
    // The heap is the same vanilla object the lake stage ports as LakeHeap
    // (MapGenLake.cpp): 0x14 bytes { count, capacity 800, slots, maxSeen,
    // minSeen }, sift-down sub_5AD870, pop sub_5AC960, and an inline sift-up
    // that is skipped once count + 1 reaches the capacity. It is duplicated
    // here because that one is file-static. The two "seen" slots are dead
    // stores and are dropped.
    // -----------------------------------------------------------------------
    struct StartFloodNode
    {
        CellStruct coords;      // +0
        float      distance;    // +4
    };

    struct StartFloodHeap
    {
        static const size_t kCapacity = 800;   // vanilla: `if (count + 1 < cap)`

        std::vector<StartFloodNode*> slots;    // slots[0] unused
        size_t count;

        StartFloodHeap() : slots(kCapacity + 1, nullptr), count(0) {}

        // Sift-down (sub_5AD870) - the lake stage's copy, over this node type.
        void SiftDown(size_t a2)
        {
            size_t v2 = a2;
            size_t v3 = 2 * a2;
            const size_t v4 = 2 * a2 + 1;
            if (!(2 * a2 <= count)
                || slots[a2]->distance <= slots[2 * a2]->distance)
                v3 = a2;
            if (v4 <= count && slots[v3]->distance > slots[v4]->distance)
                v3 = 2 * a2 + 1;
            if (v3 == a2)
                return;
            do
            {
                const size_t v6 = 2 * v3 + 1;
                StartFloodNode* v7 = slots[v2];
                slots[v2] = slots[v3];
                v2 = v3;
                slots[v3] = v7;
                if (2 * v3 <= count
                    && slots[v3]->distance > slots[2 * v3]->distance)
                    v3 *= 2;
                if (v6 <= count && slots[v3]->distance > slots[v6]->distance)
                    v3 = v6;
            }
            while (v3 != v2);
        }

        // Sift-up insert. Silently dropped once count + 1 would reach the
        // capacity - the node keeps its mark but never enters the queue.
        void Push(StartFloodNode* node)
        {
            const size_t newCount = count + 1;
            if (newCount >= kCapacity)
                return;
            size_t v = newCount;
            size_t parent = v >> 1;
            while (v > 1 && slots[parent]->distance > node->distance)
            {
                slots[v] = slots[parent];
                v = parent;
                parent >>= 1;
            }
            slots[v] = node;
            count = newCount;
        }

        // Pop the nearest node (sub_5AC960): root out, last slot into its
        // place, shrink, sift down.
        StartFloodNode* Pop()
        {
            if (count == 0)
                return nullptr;
            StartFloodNode* root = slots[1];
            slots[1] = slots[count];
            slots[count] = nullptr;
            --count;
            SiftDown(1);
            return root;
        }
    };
}

int RandomMapGenerator::RebuildMoveZones()
{
    const int count = static_cast<int>(levelAndPassability_.size());
    if (count == 0)
        return 0;

    // The walk runs on the array's own bytes: four per cell, byte 0 holding the
    // passability class (which the fill reads but never writes) and the zone
    // number living in the 16-bit field at +2 (see ZoneOf / SetZone).
    uint8_t* cells = reinterpret_cast<uint8_t*>(levelAndPassability_.data());

    // ---- 1. clear (0x56c522 - 0x56c5c8) -----------------------------------
    for (int i = 0; i < 256; ++i)
        zoneConnections_[i].clear();
    for (int i = 0; i < count; ++i)
        SetZone(cells + 4 * i, 0);            // 0x56c5ac, word at +2
    lastRecordedZone_ = 0;

    // The passability values are needed again at the tail, so keep a copy (the
    // vanilla fills a VectorClass<PassabilityType> here).
    passabilityCopy_.resize(static_cast<size_t>(count));
    for (int i = 0; i < count; ++i)
        passabilityCopy_[static_cast<size_t>(i)] = cells[4 * i];

    // ---- 2. stamp the zone numbers (0x56c5d0 - 0x56c6a4) ------------------
    // Zones count up from 1; the run length FillZoneFromRow returns is how far
    // to skip. A cell is "done" when its passability is the sentinel 7 or when
    // its zone field is already set - the vanilla's two-part test.
    int zone = 1;
    int largestZone = 0;
    int largestRun = -1;
    for (int i = 0; i < count; )
    {
        const bool done = (cells[4 * i] == 7 || ZoneOf(cells + 4 * i) != 0);
        if (done)
        {
            ++i;
            continue;
        }

        // The seed cell's passability is this zone's own passability; the flood
        // leaves byte 0 alone, so read it here (vanilla pushes it into its
        // PassabilityType vector at this point).
        zonePassabilityValue_.resize(static_cast<size_t>(zone) + 1);
        zonePassabilityValue_[static_cast<size_t>(zone)] = cells[4 * i];

        lastRecordedZone_ = 0;
        int covered = 0;
        const int run = FillZoneFromRow(cells + 4 * i, zone, &covered);

        if (run > largestRun)
        {
            largestRun = run;
            largestZone = zone;
        }
        ++zone;
        i += covered;
    }

    // ---- 3. the recorded borders ------------------------------------------
    // Vanilla also folds in MapClass::SubzoneTracking here (the loop over
    // this[24] entries at 0x56c716 - 0x56c8a0, which re-reads the tracking
    // records and adds the pairs they imply). The generator never creates
    // subzone tracking records, so that pass has nothing to add and is not
    // modelled.

    // ---- 4. the thirteen move-error tables (0x56c8b0 - 0x56cfd0) ----------
    // Each of the thirteen rows is built in two steps.
    //
    // 4a. Fill it from the static table at 0x82A594 (13 rows of 8 ints, read
    //     out of the image): 1 means "impassable for this passability class",
    //     anything else means walkable. So the slot starts as 1 = walkable,
    //     0 = impassable.
    //
    // 4b. Merge the impassable zones (0x56c850 - 0x56cfd0). The vanilla walks
    //     the row from zone 0 upward; every slot still holding 0 starts a new
    //     component, which is then flood-filled over the zone adjacency graph
    //     recorded in MapClass::ZoneConnections (this+0x14, the table sub_56CB90
    //     writes through RecordZonePair) and given the next component number,
    //     counting from 2. Walkable zones keep 1, and slot 0 is overwritten with
    //     -1 at the end of the row.
    //     Both of the vanilla's neighbour tests - "same static value" and
    //     "still unvisited" - are the same test: only zones whose static value
    //     is 1 are ever in a component.
    //
    //     The upshot is that the slot is not a flag but a move-error class:
    //     GetMoveError answers the class, and callers only ever compare classes
    //     for equality.
    //
    //     (Index 0 is a dummy - the vanilla seeds it with passability 7, whose
    //     column is 3 in all thirteen rows, so it never starts a component; and
    //     it is overwritten with -1 anyway. The port skips it - same result.)
    std::vector<std::vector<int> > adjacency(static_cast<size_t>(zone));
    for (int key = 0; key < 256; ++key)
    {
        const std::vector<int>& pairs = zoneConnections_[key];
        for (size_t i = 0; i < pairs.size(); ++i)
        {
            const int lo = pairs[i] & 0xFFFF;
            const int hi = (pairs[i] >> 16) & 0xFFFF;
            if (lo <= 0 || lo >= zone || hi <= 0 || hi >= zone)
                continue;
            adjacency[static_cast<size_t>(lo)].push_back(hi);
            adjacency[static_cast<size_t>(hi)].push_back(lo);
        }
    }

    for (int t = 0; t < 13; ++t)
    {
        std::vector<int>& table = movementZones_[t];
        table.assign(static_cast<size_t>(zone), 0);
        for (int z = 1; z < zone; ++z)
        {
            const int passability =
                static_cast<int>(zonePassabilityValue_[static_cast<size_t>(z)]);
            table[static_cast<size_t>(z)] =
                (kZonePassability[t][passability & 7] != 1) ? 1 : 0;
        }

        int group = 2;
        std::vector<int> stack;
        for (int z = 1; z < zone; ++z)
        {
            if (table[static_cast<size_t>(z)] != 0)
                continue;

            stack.clear();
            stack.push_back(z);
            table[static_cast<size_t>(z)] = group;
            while (!stack.empty())
            {
                const int current = stack.back();
                stack.pop_back();
                const std::vector<int>& neighbours =
                    adjacency[static_cast<size_t>(current)];
                for (size_t i = 0; i < neighbours.size(); ++i)
                {
                    const int n = neighbours[i];
                    if (table[static_cast<size_t>(n)] != 0)
                        continue;
                    table[static_cast<size_t>(n)] = group;
                    stack.push_back(n);
                }
            }
            ++group;
        }

        table[0] = -1;
    }

    // ---- 5. the ZoneArrayIndex is already in place ------------------------
    // The fill writes each cell's zone number straight into the 16-bit fields at
    // +2 (SetZone), so there is nothing to copy back - the vanilla has no such
    // step either.

    return largestZone;
}

// ---------------------------------------------------------------------------
// RecordZonePair - one push into zoneConnections_, i.e. the body of the four
// identical recording blocks inside sub_56CB90.
//
//   key = (zone & 0xF) | (16 * (other & 0xF))
//   the vanilla walks the entry's pair list and writes only when absent, so the
//   table holds unique pairs
//
// Both zone numbers are packed into one byte there, which is why a zone number
// is limited to four bits. The entry is a VectorClass<unsigned long> that keeps
// each packed value twice; the port keeps one copy (see MapGen.h).
// ---------------------------------------------------------------------------
void RandomMapGenerator::RecordZonePair(int zone, int other)
{
    const int key = (zone & 0xF) | (16 * (other & 0xF));
    const int value = zone | (other << 16);

    std::vector<int>& table = zoneConnections_[key];
    for (size_t i = 0; i < table.size(); ++i)
    {
        if (table[i] == value)
            return;
    }
    table.push_back(value);
}

// ---------------------------------------------------------------------------
// sub_56CB90 (0x56cb90 - 0x56cfff) - the recursive scanline fill.
//
// `row` points at one row of the map's LevelAndPassability array, where every
// cell takes four bytes (see ZoneOf / SetZone):
//
//     cell[0]   the passability class of the cell that seeded this zone
//               (never written by the fill; the value 6 marks a wildcard level)
//     cell[1]   the cell's level, used as the "same layer" test
//     cell[2..3] the zone number, 0 while unzoned
//
// The run this call owns is bounded by `west` and `east`; every cell in it is
// stamped with `zone`, and every border with a different zone is recorded in
// zoneConnections_ through RecordZonePair. The rows above and below the run are
// then walked and the stretches that still carry our class byte recurse.
//
// Two details worth keeping:
//   - the westward grow tests |level difference| >= 2, the eastward grow >= 4,
//     so the east walk stops far sooner than the west one;
//   - a row whose class byte is 6 treats any level as connected (vanilla's v74),
//     which makes level 6 a wildcard layer.
// ---------------------------------------------------------------------------
int RandomMapGenerator::FillZoneFromRow(uint8_t* row, int zone, int* out)
{
    const int startZone = row[0];
    const bool wildcardLevel = (startZone == 6);
    int level = row[1];

    // ---- grow west (0x56cbb0) ---------------------------------------------
    uint8_t* west = row;
    for (;;)
    {
        const int diff = west[1] - level;
        if (diff >= 2 || diff <= -2)
            break;
        SetZone(west, zone);
        level = west[1];
        const int prevZone = west[-4];
        west -= 4;
        if (prevZone != startZone)
            break;
    }

    int westLevel = level;

    // ---- record the west border (0x56cbe0) --------------------------------
    {
        const int borderZone = ZoneOf(west);
        if (borderZone != 0)
        {
            const int diff = west[1] - westLevel;
            if (((diff < 2 && diff > -2) || wildcardLevel)
                && borderZone != lastRecordedZone_ && borderZone != zone)
            {
                RecordZonePair(zone, borderZone);
                lastRecordedZone_ = borderZone;
            }
        }
    }

    // ---- grow east (0x56cc10) ---------------------------------------------
    uint8_t* east = row;
    if (row[0] == startZone)
    {
        int eastLevel = westLevel;
        do
        {
            const int diff = east[1] - eastLevel;
            if (diff >= 4 || diff <= -4)
                break;
            SetZone(east, zone);
            eastLevel = east[1];
            east += 4;
            westLevel = eastLevel;
        }
        while (east[0] == startZone);
    }

    // ---- record the east border -------------------------------------------
    {
        const int borderZone = ZoneOf(east);
        if (borderZone != 0)
        {
            const int diff = east[1] - westLevel;
            if (((diff < 2 && diff > -2) || wildcardLevel)
                && borderZone != lastRecordedZone_ && borderZone != zone)
            {
                RecordZonePair(zone, borderZone);
                lastRecordedZone_ = borderZone;
            }
        }
    }

    // ---- run extent and the two neighbouring rows -------------------------
    int runStart = ((int)(east - west) >> 2) - 1;              // v77
    *out = ((int)(east - row) >> 2) - 1;                       // a4

    uint8_t* aboveWalk = west + 4;                             // v37
    uint8_t* belowEnd = east - 4;                              // v38

    const int rowSpan = (size_.height + size_.width + 1) * 4;  // v39 * 4
    const int upStep = rowSpan + 4;                            // v40

    uint8_t* aboveStart = aboveWalk - upStep;                  // v41
    uint8_t* belowStart = aboveWalk + rowSpan - 4;             // v85
    uint8_t* aboveEnd = belowEnd + upStep;                     // v84
    uint8_t* belowStop = belowEnd - rowSpan + 4;               // v87

    int aboveOut = 0;
    int belowOut = 0;

    // ---- walk the row above (0x56ccf0) ------------------------------------
    while (aboveStart <= belowStop)
    {
        const int aboveZone = ZoneOf(aboveStart);

        // The cell of the row above that this cell is compared against: the one
        // straight up, or - near the row's right end - the one up-and-left.
        uint8_t* abovePeer;
        if (aboveStart >= belowStop - 4)
            abovePeer = (aboveStart == belowStop - 4) ? aboveStart + rowSpan
                                                      : aboveStart + rowSpan - 4;
        else
            abovePeer = aboveStart + upStep;

        if (aboveZone != 0)
        {
            if (aboveZone != zone && aboveZone != lastRecordedZone_)
            {
                const int diff = aboveStart[1] - abovePeer[1];
                if ((diff < 2 && diff > -2) || wildcardLevel)
                {
                    RecordZonePair(zone, aboveZone);
                    lastRecordedZone_ = aboveZone;
                }
            }
        }
        else if (aboveStart[0] == startZone)
        {
            const int diff = aboveStart[1] - abovePeer[1];
            if (diff < 2 && diff > -2)
            {
                runStart += FillZoneFromRow(aboveStart, zone, &aboveOut);
                aboveStart += 4 * aboveOut;
                if (aboveStart > belowStop)
                    break;
                continue;
            }
        }
        aboveStart += 4;
    }

    // ---- walk the row below (0x56cf00) ------------------------------------
    // The walk ends at aboveEnd (vanilla's v84), not at belowEnd - the two rows
    // are offset by upStep, so this covers the row below the run and one cell
    // past its right end.
    uint8_t* belowWalk = belowStart;
    while (belowWalk <= aboveEnd)
    {
        const int belowZone = ZoneOf(belowWalk);

        // Mirror of the above-row peer: the cell straight down, or - near the
        // row's left end - the one down-and-right.
        uint8_t* belowPeer;
        if (belowWalk >= belowEnd - 4)
        {
            const int step = (belowWalk != belowEnd - 4) ? upStep : rowSpan;
            belowPeer = belowWalk - step;
        }
        else
        {
            belowPeer = belowWalk - rowSpan + 4;
        }

        if (belowZone != 0)
        {
            if (belowZone != zone && belowZone != lastRecordedZone_)
            {
                const int diff = belowWalk[1] - belowPeer[1];
                if ((diff < 2 && diff > -2) || wildcardLevel)
                {
                    RecordZonePair(zone, belowZone);
                    lastRecordedZone_ = belowZone;
                }
            }
            belowWalk += 4;
        }
        else if (belowWalk[0] == startZone
                 && belowWalk[1] - belowPeer[1] < 2
                 && belowWalk[1] - belowPeer[1] > -2)
        {
            runStart += FillZoneFromRow(belowWalk, zone, &belowOut);
            belowWalk += 4 * belowOut;
        }
        else
        {
            belowWalk += 4;
        }
    }

    return runStart;
}

// ---------------------------------------------------------------------------
// RollGlobalOptions - the rolls sub_596300 makes when the random-map dialog's
// "start generation" button is pressed (WM_COMMAND id 0x621, 0x59678f - 0x59683c).
// See GlobalMapOptions in MapGen.h for the order and the meaning of each value.
//
// The engine's global Randomizer (this_pRandomizer, 0x886B88) was seeded once
// at Game::Start from GetTickCount() (0x52fdf4), so a fresh run rolls fresh
// values - which is why the retail game produces a slightly different map each
// time. Passing the seed the game logged ("Seed is %08x") reproduces a run.
// ---------------------------------------------------------------------------
GlobalMapOptions RandomMapGenerator::RollGlobalOptions(uint32_t seed)
{
    globalRng_.Seed(seed);

    GlobalMapOptions opt;
    opt.flag010  = (globalRng_.RandomRanged(0, 100) < 50) ? 1 : 0;
    opt.n3       = globalRng_.RandomRanged(1, 4);      // 1..3
    opt.value020 = globalRng_.RandomRanged(0, 3);
    opt.value018 = globalRng_.RandomRanged(0, 3);
    opt.value03C = globalRng_.RandomRanged(0, 3);

    // ---- sub_597260(n3): the RMG option rolls (0x597282 - 0x597372) --------
    // Eight RandomRanged draws, in this exact order. this[21] = 20 * this[16]
    // sits between the fifth and the sixth and consumes none.
    //
    // The tables are the game's; only their [n3] entry is used. See
    // GlobalMapOptions for why the vanilla's values here are not reproducible
    // (the draws come from the session-wide randomizer).
    //
    // The lower bounds of this[24] and this[27] are not tables in .rdata but two
    // .data arrays, dword_ABED40 and dword_ABED18 (0x5972a9 / 0x5972c6). Both are
    // all zero in the image and the only instructions that touch them are those
    // two reads inside sub_597260, so the bound IS 0 - verified, not assumed.
    static const int kWaterLo[5] = {  75,   0,  50,   0,   0 };
    static const int kWaterHi[5] = { 100,  25, 100, 100, 100 };
    static const int k024Hi[5]   = { 100, 100, 100,   0,  20 };
    // Accessibility (this[27], the Making-regions ramp gate read at 0x5907b8):
    // vanilla rolls it in [0, k027Hi]. A different-Level region pair earns
    // 2-3 ramp slots only when its own roll < this gate, otherwise it is held
    // to the single guaranteed ramp. Inland mean is 50, but Mountainous is
    // only 10 ([0,20]), so on Mountainous maps almost every cliff run between
    // two associated ramps stays a vertical wall instead of stepping down with
    // another ramp. Tuned 2026-10-01 (user request): raise the lower bound for
    // the two cliff-bearing land types and widen the Mountainous range, so
    // each map reliably carries several cliff ramps. Non-cliff types 0/1/2
    // stay byte-identical to vanilla.
    static const int k027Lo[5]   = {   0,   0,   0,  35,  30 };
    static const int k027Hi[5]   = { 100, 100, 100, 100,  55 };
    static const int k028Lo[5]   = {  50,   0,  35,   0,   0 };
    static const int k028Hi[5]   = { 100, 100, 100, 100,  50 };

    const int index = (opt.n3 >= 0 && opt.n3 < 5) ? opt.n3 : 4;

    opt.waterAmount     = globalRng_.RandomRanged(kWaterLo[index],
                                                  kWaterHi[index]); // 0x597282
    opt.ruggedness      = globalRng_.RandomRanged(20, 100);         // 0x59729f
    opt.urbanPresence   = globalRng_.RandomRanged(0, k024Hi[index]); // 0x5972bc
    opt.accessibility   = globalRng_.RandomRanged(k027Lo[index],
                                                  k027Hi[index]); // 0x5972d9
    opt.regionSize      = globalRng_.RandomRanged(k028Lo[index],
                                                  k028Hi[index]);   // 0x5972f6
    // 0x59730b: this[21] = 20 * this[16] - no draw.

    opt.tiberiumLayout = globalRng_.RandomRanged(0, 100);           // 0x597313

    // this[23]: RMGVegetationMinimums / Maximums[n3], each clamped to 0..100
    // and with lo = min(lo, hi) (0x597322 - 0x597350). With the shipped
    // rmgmd.ini both lists are all 60 / all 100, so this is 60..100 for every
    // map type.
    int vegLo = settings_.VegetationMin(opt.n3);
    int vegHi = settings_.VegetationMax(opt.n3);
    if (vegLo < 0) vegLo = 0; else if (vegLo > 100) vegLo = 100;
    if (vegHi < 0) vegHi = 0; else if (vegHi > 100) vegHi = 100;
    if (vegLo > vegHi) vegLo = vegHi;
    opt.vegetation = globalRng_.RandomRanged(vegLo, vegHi);        // 0x59736a

    opt.seed04C = globalRng_.RandomRanged(0, 0xFFFF);              // 0x59736d

    // ---- [terrain shaping] 3 port-side parameters, derived from existing values - no new draws --
    //
    // Why no extra RandomRanged: every extra draw here shifts everything after it and the
    // vanilla parameters (waterAmount / ruggedness ...) would no longer line up. So the new
    // parameters are always derived from values already rolled, keeping globalRng_'s draw
    // sequence exactly as it was.
    //
    // cliffMassifs  : the more rugged, the more separate plateaus (1..6).
    // cliffTerraces : number of terrace levels, banded by ruggedness (1..3).
    // coastMeander  : water amount and ruggedness together set the coastline meander strength (20..100).
    {
        int massifs = 3 + opt.ruggedness / 30;
        if (massifs < 1) massifs = 1;
        else if (massifs > 6) massifs = 6;
        opt.cliffMassifs = massifs;

        opt.cliffTerraces = (opt.ruggedness >= 70) ? 3
                          : (opt.ruggedness >= 35) ? 2 : 1;

        int meander = (opt.waterAmount + opt.ruggedness) / 2;
        if (meander < 20) meander = 20;
        else if (meander > 100) meander = 100;
        opt.coastMeander = meander;
    }

    globalOptions_ = opt;
    return opt;
}

// ---------------------------------------------------------------------------
// The stage body (0x598e9e - 0x598ebe).
// ---------------------------------------------------------------------------
namespace
{
    int StartDistanceSquared(MapGenConnections::XY a, MapGenConnections::XY b)
    {
        const int dx = a.first-b.first, dy = a.second-b.second;
        return dx*dx+dy*dy;
    }
}

void RandomMapGenerator::PlanStartingDistribution(uint32_t seed)
{
    using namespace MapGenControls;
    using MapGenConnections::XY;
    const int players = config_.playerCount;
    if (players < 2 || config_.editorSelection[0] || config_.landType == RmLandType::TeamContinent) return;
    const auto salt = CoordHash(players,0,seed ^ 0x5EA171u);
    startingDistribution_ = StartingDistribution(players,salt%100);
    const int teamCount = StartingTeamCount(startingDistribution_,players);
    DiagLog("START-LAYOUT mode=%s roll=%u players=%d teams=%d",
        startingDistribution_ == StartDistribution::Spread ? "spread"
            : startingDistribution_ == StartDistribution::Pairs ? "pairs" : teamCount ? "teams" : "random",
        salt%100,players,teamCount);
    if (startingDistribution_ == StartDistribution::Random) return;

    // Plan against the playable diamond. One horizontal/vertical map unit
    // is sqrt(2) terrain cells, so distances must use matching coordinates.
    const int width = size_.width, height = size_.height, mapWidth = size_.mapWidth;
    const double diagonal = std::sqrt(2.0)*std::hypot(mapWidth,size_.mapHeight);
    const int footprint = static_cast<int>(std::ceil(std::sqrt(config_.startingArea/6.2831853)))+3;
    const int insetX = (std::min)(width/3,footprint), insetY = (std::min)(height/3,footprint);
    const auto onMap = [mapWidth](int u, int v) -> XY { return {8+u+v,mapWidth+3+v-u}; };
    struct Site { XY projected, world; unsigned rank; };
    std::vector<Site> sites;
    constexpr int intervals = 8;
    for (int y = 0; y <= intervals; ++y) for (int x = 0; x <= intervals; ++x) {
        const auto rank = CoordHash(x,y,salt);
        const auto axis = [rank](int i, int span, int inset, int bit) {
            const int step = (span-2*inset)/intervals;
            const int drift = i == 0 || i == intervals ? 0 : (static_cast<int>((rank>>bit)%3)-1)*step/3;
            return inset+(span-2*inset)*i/intervals+drift;
        };
        const XY at{axis(x,width,insetX,0),axis(y,height,insetY,8)};
        sites.push_back({at,onMap(at.first,at.second),rank});
    }

    auto& targets = startingLayoutTargets_;

    if (startingDistribution_ == StartDistribution::Teams) {
        // Separate two compact groups along an axis with enough room for
        // their centroids. The shorter axis is still viable on many maps.
        const bool across = width-2*insetX >= height-2*insetY
            || ((salt & 256) && std::sqrt(2.0)*(width-2*insetX) >= diagonal*.52);
        const int length = across ? width : height, cross = across ? height : width;
        const int inset = across ? insetX : insetY;
        const int station = (std::min)(length/2,(std::max)(inset,
            static_cast<int>((length-diagonal*.59/std::sqrt(2.0))/2)));
        const double aim = std::sqrt(config_.startingArea)*1.12;
        for (int team = 0; team < 2; ++team) {
            const int u = team == 0 ? station : length-station;
            const int v = cross*(44+static_cast<int>(CoordHash(team,players,salt)%13))/100;
            const XY center = across ? onMap(u,v) : onMap(v,u);
            const size_t first = targets.size();
            for (int i = 0; i < players/2; ++i) {
                const auto cost = [&](const Site& site) {
                    const int pos = across ? site.projected.first : site.projected.second;
                    if ((pos > length/2) != (team != 0)) return 1e12;
                    double rank = StartDistanceSquared(site.world,center) + (site.rank%101)*.08;
                    for (size_t peer = first; peer < targets.size(); ++peer) {
                        const double gap = (std::max)(0.0,aim-std::sqrt(StartDistanceSquared(site.world,targets[peer])));
                        rank += 10*gap*gap;
                    }
                    return rank;
                };
                const auto best = std::min_element(sites.begin(),sites.end(),[&](const Site& a,const Site& b) {
                    return cost(a) < cost(b);
                });
                targets.push_back(best->world);
                sites.erase(best);
            }
        }
        return;
    }

    // Seek several spread-out arrangements on the coarse grid. Compare
    // only spacing deficits once the ideal is met, to keep variety among
    // equally good layouts and allow crowded maps to fall short smoothly.
    const auto spread = [&](int count, double aim) {
        std::vector<XY> result;
        double bestLoss = (std::numeric_limits<double>::max)();
        for (unsigned trial = 0; trial < 8; ++trial) {
            std::vector<XY> placed{sites[CoordHash(trial,players,salt)%sites.size()].world};
            double loss = 0;
            while (static_cast<int>(placed.size()) < count) {
                const auto penalty = [&](const Site& site) {
                    double value = 0, largest = 0;
                    for (const auto at : placed) {
                        const auto squared = StartDistanceSquared(at,site.world);
                        if (!squared) return 1e10;
                        const double shortfall = (std::max)(0.0,aim-std::sqrt(squared));
                        value += shortfall*shortfall;
                        largest = (std::max)(largest,shortfall*shortfall);
                    }
                    return value+largest;
                };
                const auto rank = [&](const Site& site) {
                    return penalty(site) + (CoordHash(site.world.first,site.world.second,salt+trial)%101)*.02;
                };
                const auto at = std::min_element(sites.begin(),sites.end(),[&](const Site& a,const Site& b) {
                    return rank(a) < rank(b);
                });
                loss += penalty(*at);
                placed.push_back(at->world);
            }
            if (loss < bestLoss) {
                bestLoss = loss;
                result = std::move(placed);
            }
            if (bestLoss == 0) break;
        }
        return result;
    };
    if (startingDistribution_ != StartDistribution::Pairs) {
        targets = spread(players,diagonal*SpreadDistance(players));
        return;
    }

    // Spread the team centers first. Each pair then fits in the space
    // around its own center, with a gap for both complete starting plots.
    const auto centers = spread(teamCount,diagonal*.4);
    const double gap = std::sqrt(config_.startingArea)*1.12;
    for (const auto center : centers) for (int member = 0; member < 2; ++member) {
        const auto score = [&](const Site& site) {
            const int distance = StartDistanceSquared(site.world,center);
            int closest = distance;
            for (const auto other : centers)
                closest = (std::min)(closest,StartDistanceSquared(site.world,other));
            double rank = distance + 4.0*(distance-closest) + (site.rank%101)*.08;
            for (const auto peer : targets) {
                const double deficit = (std::max)(0.0,gap-std::sqrt(StartDistanceSquared(site.world,peer)));
                rank += 12*deficit*deficit;
            }
            return rank;
        };
        const auto best = std::min_element(sites.begin(),sites.end(),[&](const Site& a,const Site& b) {
            return score(a) < score(b);
        });
        targets.push_back(best->world);
        sites.erase(best);
    }
}

std::vector<size_t> RandomMapGenerator::MatchStartingTargetIndices(
    const std::vector<MapGenConnections::XY>& locations) const
{
    using MapGenConnections::XY;
    if (locations.size() != startingLayoutTargets_.size() || locations.empty()) return {};
    const unsigned all = (1u<<locations.size())-1;
    std::vector<double> cost(all+1,(std::numeric_limits<double>::max)());
    std::vector<unsigned> last(all+1);
    cost[0] = 0;
    // Match reference locations to unique targets. Repeated locations can
    // represent several starting plots on the same source island.
    for (unsigned used = 0; used < all; ++used) {
        size_t count = 0;
        for (unsigned bits = used; bits; bits &= bits-1) ++count;
        for (unsigned t = 0; t < locations.size(); ++t) {
            const unsigned bit = 1u<<t;
            if (used & bit) continue;
            const double distance = cost[used]+StartDistanceSquared(locations[count],startingLayoutTargets_[t]);
            if (distance >= cost[used|bit]) continue;
            cost[used|bit] = distance;
            last[used|bit] = t;
        }
    }
    std::vector<size_t> indices(locations.size());
    unsigned used = all;
    for (size_t i = indices.size(); i > 0; --i) {
        const unsigned t = last[used];
        indices[i-1] = t;
        used ^= 1u<<t;
    }
    return indices;
}

std::vector<MapGenConnections::XY> RandomMapGenerator::MatchStartingTargets(
    const std::vector<MapGenConnections::XY>& locations) const
{
    std::vector<MapGenConnections::XY> targets;
    for (const size_t i : MatchStartingTargetIndices(locations)) targets.push_back(startingLayoutTargets_[i]);
    return targets;
}

std::vector<uint8_t> RandomMapGenerator::SpatialStartingTeams(const std::vector<MapGenConnections::XY>& locations) const
{
    const auto count = MapGenControls::StartingTeamCount(startingDistribution_,static_cast<int>(locations.size()));
    if (!count) return {};
    std::vector<uint8_t> teams;
    const auto groupSize = locations.size()/count;
    for (const size_t i : MatchStartingTargetIndices(locations)) teams.push_back(static_cast<uint8_t>(1+i/groupSize));
    return teams;
}

bool RandomMapGenerator::NeedsTeamConnections() const
{
    return config_.connectivity > 50 && !config_.editorSelection[0]
        && (config_.landType == RmLandType::TeamContinent ? config_.playerCount >= 2
            : MapGenControls::StartingTeamCount(startingDistribution_,config_.playerCount) > 0);
}

RandomMapGenerator::StartingAreaPlan RandomMapGenerator::FitStartingAreas(
    const MapGenConnections::Snapshot& scene, bool allowSmallerStartingAreas)
{
    auto plan = DraftStartingAreas(scene);
    if (!plan.anchors.empty() || !allowSmallerStartingAreas || !config_.playerCount) return plan;

    const int requested = config_.startingArea;
    const int minimum = MapGenControls::MinimumStartingArea;
    const int capacity = cellCount_ / config_.playerCount;
    if (requested <= minimum || capacity < minimum) return plan;
    // Retry the same surface and team assignments with smaller equal plots.
    // Try small reductions first and keep the proof from the first full fit.
    const int ceiling = (std::min)(requested - 1, capacity);
    int previous = requested;
    for (int percent : {95, 90, 80, 70, 60, 45, 30, 15, 0}) {
        const int area = std::clamp(static_cast<int>(static_cast<int64_t>(requested) * percent / 100), minimum, ceiling);
        if (area == previous) continue;
        previous = area;
        config_.startingArea = area;
        plan = DraftStartingAreas(scene);
        if (!plan.anchors.empty()) {
            DiagLog("START-AREA recovery requested=%d fitted=%d players=%d", requested, area, config_.playerCount);
            return plan;
        }
    }
    config_.startingArea = requested;
    return {};
}

void RandomMapGenerator::CreateStartingPoints(const MapGenConnections::Snapshot* proposedTerrain,
    bool allowSmallerStartingAreas)
{
    if (!cellSlots_ || !workCells_ || !startingAreas_.empty() || config_.playerCount == 0) return;
    const auto live = proposedTerrain ? MapGenConnections::Snapshot{} : CaptureTerrainConnections();
    const auto& scene = proposedTerrain ? *proposedTerrain : live;
    auto plan = FitStartingAreas(scene, allowSmallerStartingAreas);
    if (plan.anchors.empty()) return;
    if (plan.teams.empty() && UsesIslandTeams()) plan.teams = ChooseIslandTeams(scene,plan.anchors);
    CommitStartingAreas(std::move(plan),scene);
}

void RandomMapGenerator::PreferRaisedStartingPoints()
{
    using MapGenConnections::XY;
    if (startingAreas_.empty() || !globalOptions_.cliffDensity || config_.editorSelection[0]
        || UsesIslandWaterLayout(config_.landType)) return;

    // The early plan reserves room before cliff construction. A waterfall
    // shelf can already have height then, so verify its exits along with any
    // newly preferred crests before accepting the final starting positions.
    const auto scene = CaptureTerrainConnections(true,false);
    const auto occupied = OccupiedLandCells(scene);
    const auto reachable = MapGenConnections::StartingCrestsWithDescent(scene,occupied);
    const bool needsDescent = std::any_of(startingPoints_.begin(),startingPoints_.end(),[&](const auto& start) {
        const XY at{start.coords.X,start.coords.Y};
        const auto cell = scene.cells.find(at);
        return cell != scene.cells.end() && cell->second.level >= scene.baseLevel+4 && !reachable.count(at);
    });
    if (!needsDescent && reachable.size() < static_cast<size_t>(config_.startingArea)) return;
    auto plan = DraftStartingAreas(scene,{},{},&reachable,nullptr,!needsDescent);
    if (plan.anchors.size() != startingAreas_.size()
        || (!needsDescent && std::none_of(plan.anchors.begin(),plan.anchors.end(),
            [&](const auto& at) { return reachable.count(at); }))) return;
    plan.teams = SpatialStartingTeams(plan.anchors);
    if (NeedsTeamConnections() || NeedsInlandConnections()) {
        const MapGenConnections::WheelNetwork wheel(scene,occupied);
        for (const auto& group : IslandConnectionTargets(scene,wheel,&plan)) {
            if (group.empty()) continue;
            const int component = wheel.Component(group.front());
            if (component < 0 || std::any_of(group.begin(),group.end(),[&](const auto at) { return wheel.Component(at) != component; }))
                return;
        }
    }
    if (needsDescent && MapGenTiming::DetailEnabled())
        std::printf("START-LAYOUT reselected after checking %zu reachable crest cells\n",reachable.size());
    CommitStartingAreas(std::move(plan),scene);
}

RandomMapGenerator::StartingAreaPlan RandomMapGenerator::DraftStartingAreas(
    const MapGenConnections::Snapshot& scene, const std::vector<int>& requestedSlots,
    const std::vector<IslandRelief>& relief, const std::set<MapGenConnections::XY>* preferredCenters,
    const std::vector<MapGenConnections::XY>* raisedCells, bool requireCrest)
{
    using MapGenConnections::XY;
    const int area = config_.startingArea, players = config_.playerCount;
    if (players < 1 || players > MapGenControls::MaximumPlayers
        || area < MapGenControls::MinimumStartingArea || area > cellCount_ / players) return {};
    const int side = size_.workSide;
    const int crestArea = MapGenControls::StartingCrestArea(area);
    const auto& selection = config_.editorSelection;
    const bool needsInlandLinks = NeedsInlandConnections();
    const bool keepInlandBridgeApproaches = needsInlandLinks && !islandBridgeReservations_.empty();
    // Island springs can now carry a fall too. Their unpainted dry cliff
    // feet need the same room as inland falls before starts are reserved.
    const bool leaveFallCliffFeet = startingAreas_.empty() && !waterfallApron_.empty();
    const bool onlyRaisedPlots = !requestedSlots.empty() && !relief.empty()
        && std::all_of(requestedSlots.begin(),requestedSlots.end(),[&](int source) {
            return source > 0 && relief[source] != IslandRelief::Flat;
        });
    int scratchLeft = 0, scratchTop = 0, scratchRight = side-1, scratchBottom = side-1;
    if (onlyRaisedPlots && raisedCells) {
        if (raisedCells->empty()) return {};
        scratchLeft = scratchTop = side-1;
        scratchRight = scratchBottom = 0;
        for (const auto at : *raisedCells) {
            scratchLeft = (std::min)(scratchLeft,at.first);
            scratchTop = (std::min)(scratchTop,at.second);
            scratchRight = (std::max)(scratchRight,at.first);
            scratchBottom = (std::max)(scratchBottom,at.second);
        }
        // A translated crest lists all cells eligible for the upper
        // floor. Use local rows for the packer's scratch data, with room
        // for its 5x5 views, apron and one neighbour past a row's end.
        // The height projection still reads the real map beyond this box.
        constexpr int padding = kStartClearOuter+2;
        scratchLeft = (std::max)(0,scratchLeft-padding);
        scratchTop = (std::max)(0,scratchTop-padding);
        scratchRight = (std::min)(side-1,scratchRight+padding);
        scratchBottom = (std::min)(side-1,scratchBottom+padding);
    }
    const int columns = scratchRight-scratchLeft+1, scratchRows = scratchBottom-scratchTop+1;
    const auto index = [&](XY at) { return at.first-scratchLeft + columns*(at.second-scratchTop); };
    std::vector<int8_t> floor(static_cast<size_t>(columns)*scratchRows,-1);
    std::vector<uint8_t> pavement(floor.size());
    // Adjacent anchors share most of their 5x5 view cells. Cache the view
    // of those cells and the final clearance of each anchor for this draft.
    enum class ClearanceStatus : uint8_t { Unknown, Clear, Blocked };
    std::vector<ClearanceStatus> cellView(floor.size());
    std::vector<ClearanceStatus> anchorClearance(floor.size());
    std::vector<XY> buildable;
    bool hasPavement = false;
    MapGenConnections::LandAccessWindow floorBounds{side,side,0,0};
    const auto surveyFloor = [&](XY at, const MapGenConnections::Cell& cell) {
        // A raised-only survey never anchors or expands a plot at another
        // level. Avoid interpreting all the low shore and water images.
        if (onlyRaisedPlots && cell.level != baseLevel_+4) return;
        if (selection[0] && (at.first < selection[0] || at.second < selection[1]
            || at.first > selection[2] || at.second > selection[3])) return;
        const bool road = scene.roadShapes.count(cell.tile) != 0;
        if (!MapGenConnections::InsideLocalSize(scene, at, cell) || (cell.locked && !road) || cell.overlay >= 0
            || (keepInlandBridgeApproaches && islandBridgeReservations_.count(at))
            || !IsBuildableStartingSurface(scene,cell)) return;
        if (leaveFallCliffFeet && !road) {
            // A raised waterfall bank is already part of the heightfield.
            // Leave two cells below its dry edge for the native wall. The
            // plot search can use other ground of the same level and size.
            for (int dy = -2; dy <= 2; ++dy) for (int dx = -2; dx <= 2; ++dx) {
                const int x = at.first + dx, y = at.second + dy;
                if (!IsReservedWaterfallApron(x, y)) continue;
                const auto* high = GetCellAt(x, y);
                if (high && high->Level == cell.level + 4 && !high->SlopeIndex
                    && (IsPlaceholderTile(high) || IsGreenGroundTile(high))) return;
            }
        }
        const int source = relief.empty() ? 0 : SourceIslandAt(at,0);
        if (source && relief[source] != IslandRelief::Flat && cell.level != baseLevel_+4) return;
        floor[index(at)] = static_cast<int8_t>(cell.level);
        pavement[index(at)] = road;
        buildable.push_back(at);
        hasPavement |= road;
        floorBounds.left = (std::min)(floorBounds.left,at.first);
        floorBounds.top = (std::min)(floorBounds.top,at.second);
        floorBounds.right = (std::max)(floorBounds.right,at.first);
        floorBounds.bottom = (std::max)(floorBounds.bottom,at.second);
    };
    if (onlyRaisedPlots && raisedCells) {
        // A translated template supplies every possible raised cell in
        // coordinate order, including the original raised floor. Recheck
        // the live tile, locks and grade in case the pose repainted it.
        for (const auto at : *raisedCells) {
            const auto found = scene.cells.find(at);
            if (found != scene.cells.end()) surveyFloor(at,found->second);
        }
    } else {
        for (const auto& [at,cell] : scene.cells) surveyFloor(at,cell);
    }
    if (buildable.empty() || (onlyRaisedPlots && buildable.size() < requestedSlots.size()*crestArea)) return {};
    floorBounds.left = (std::max)(floorBounds.left,1);
    floorBounds.top = (std::max)(floorBounds.top,1);
    floorBounds.right = (std::min)(floorBounds.right,side-2);
    floorBounds.bottom = (std::min)(floorBounds.bottom,side-2);
    const auto level = [&](XY at) {
        if (at.first < 1 || at.first >= side-1 || at.second < 1 || at.second >= side-1) return -1;
        if (at.first < scratchLeft || at.first > scratchRight || at.second < scratchTop || at.second > scratchBottom) return -1;
        return static_cast<int>(floor[index(at)]);
    };
    constexpr XY cardinal[] = {{1,0},{-1,0},{0,1},{0,-1}};
    const auto add = [](XY a, XY b) { return XY{a.first+b.first,a.second+b.second}; };
    std::vector<int> clearance(floor.size(),0);
    std::vector<XY> frontier;
    // A single distance transform ranks the centers. The exact footprint
    // and its height are still checked before it reserves any cells.
    for (const auto at : buildable) {
        const int datum = level(at);
        if (datum < 0) continue;
        if (std::any_of(std::begin(cardinal), std::end(cardinal), [&](XY d) { return level(add(at,d)) != datum; })) {
            clearance[index(at)] = 1;
            frontier.push_back(at);
        }
    }
    std::vector<XY> centers;
    for (size_t i = 0; i < frontier.size(); ++i) {
        const XY at = frontier[i];
        const int distance = clearance[index(at)], datum = level(at);
        if (distance >= kStartClearOuter+1) centers.push_back(at);
        for (const auto d : cardinal) {
            const XY next = add(at,d);
            if (level(next) != datum || clearance[index(next)]) continue;
            clearance[index(next)] = distance + 1;
            frontier.push_back(next);
        }
    }

    const auto clearAnchor = [&](XY anchor) {
        auto& status = anchorClearance[index(anchor)];
        if (status != ClearanceStatus::Unknown) return status == ClearanceStatus::Clear;
        // A level road can occupy the rim of a plot. Its full building
        // apron has to stay clear of pavement, independently of who owns it.
        if (hasPavement) {
            for (int dy = -kStartClearOuter; dy <= kStartClearOuter+1; ++dy)
                for (int dx = -kStartClearOuter; dx <= kStartClearOuter+1; ++dx) {
                    if (!pavement[index({anchor.first+dx,anchor.second+dy})]) continue;
                    status = ClearanceStatus::Blocked;
                    return false;
                }
        }
        status = ClearanceStatus::Clear;
        MapGenConnections::ForEachStartingViewCell(anchor,[&](XY at) {
            if (status == ClearanceStatus::Blocked) return;
            auto& view = cellView[index(at)];
            if (view == ClearanceStatus::Unknown) {
                // Read the actual grade even in the corners of the 5x5.
                // Distance to the buildable floor only ranked the anchor.
                const auto cell = scene.cells.find(at);
                view = cell != scene.cells.end() && MapGenConnections::TerrainViewBlocked(scene,at,cell->second.level)
                    ? ClearanceStatus::Blocked : ClearanceStatus::Clear;
            }
            if (view == ClearanceStatus::Blocked) status = ClearanceStatus::Blocked;
        });
        return status == ClearanceStatus::Clear;
    };

    std::vector<uint8_t> raisedRoom;
    if (preferredCenters) {
        // One walk per buildable shelf avoids growing a candidate plot
        // repeatedly on a ridge whose entire floor is too small.
        raisedRoom.resize(floor.size());
        for (const auto at : *preferredCenters) {
            const int datum = level(at);
            if (datum <= scene.baseLevel || raisedRoom[index(at)]) continue;
            std::vector<XY> shelf{at};
            raisedRoom[index(at)] = 1;
            for (size_t i = 0; i < shelf.size(); ++i) for (const auto d : cardinal) {
                const auto next = add(shelf[i],d);
                if (level(next) != datum || raisedRoom[index(next)]) continue;
                raisedRoom[index(next)] = 1;
                shelf.push_back(next);
            }
            if (shelf.size() >= static_cast<size_t>(crestArea))
                for (const auto cell : shelf) raisedRoom[index(cell)] = 2;
        }
        if (requireCrest && std::none_of(centers.begin(),centers.end(),[&](XY at) {
            return raisedRoom[index(at)] == 2 && preferredCenters->count(at);
        })) return {};
    }

    // The squared-distance order supplies an exact, connected footprint.
    // A few slight stretches fit curved shores without giving players long
    // strips of ground. Every shape includes the same level central apron.
    const int radius = MapGenControls::StartingPlotTemplateRadius(area);
    struct TemplateRow { int x, y, length; };
    static thread_local int footprintArea = 0;
    static thread_local std::array<std::vector<XY>,5> footprints;
    static thread_local std::array<std::vector<TemplateRow>,5> footprintRows;
    if (area != footprintArea) for (int direction : {-1,0,1,2,3}) {
        const auto rank = [&](XY at) {
            const int x = 2*at.first-1, y = 2*at.second-1;
            if (std::abs(x) <= 2*kStartClearOuter+1 && std::abs(y) <= 2*kStartClearOuter+1) return -1;
            if (direction < 0) return 3*(x*x+y*y);
            if (direction == 0) return 2*x*x+4*y*y;
            if (direction == 1) return 4*x*x+2*y*y;
            const int along = direction == 2 ? x+y : x-y;
            const int across = direction == 2 ? x-y : x+y;
            return along*along+2*across*across;
        };
        auto& offsets = footprints[direction+1];
        offsets.clear();
        for (int dy = -radius; dy <= radius+1; ++dy)
            for (int dx = -radius; dx <= radius+1; ++dx) offsets.emplace_back(dx,dy);
        const auto less = [&](XY a,XY b) { return std::make_pair(rank(a),a) < std::make_pair(rank(b),b); };
        std::partial_sort(offsets.begin(),offsets.begin()+area,offsets.end(),less);
        offsets.resize(area);
        auto byRow = offsets;
        std::sort(byRow.begin(),byRow.end(),[](XY a, XY b) {
            return std::tie(a.second,a.first) < std::tie(b.second,b.first);
        });
        auto& rows = footprintRows[direction+1];
        rows.clear();
        for (const auto& [x,y] : byRow) {
            if (!rows.empty() && rows.back().y == y && rows.back().x + rows.back().length == x)
                ++rows.back().length;
            else rows.push_back({x,y,1});
        }
    }
    footprintArea = area;
    StartingAreaPlan plan;
    std::vector<uint8_t> mask(floor.size());
    // The template fitting pass queries whole contiguous rows. Their
    // terrain grade is immutable in this draft and the reservation bits
    // change only when an entire player plot has been placed.
    std::vector<uint16_t> flatSpan(floor.size());
    // The survey inherits the snapshot's increasing X/Y order. Walking it
    // backwards visits each east neighbour first without scanning the sea
    // or the lower ground for every translated crest.
    for (auto cell = buildable.rbegin(); cell != buildable.rend(); ++cell) {
        if (level(*cell) < 0) continue;
        const int at = index(*cell);
        flatSpan[at] = static_cast<uint16_t>(1 + (floor[at] == floor[at+1] ? flatSpan[at+1] : 0));
    }
    const int reservationPitch = (columns+63)/64;
    std::vector<uint64_t> reservedRows(static_cast<size_t>(reservationPitch)*scratchRows);
    const auto rowIsFree = [&](int x, int y, int length) {
        x -= scratchLeft;
        y -= scratchTop;
        while (length > 0) {
            const int bit = x%64;
            const int count = (std::min)(length,64-bit);
            const uint64_t bits = (~uint64_t{0} >> (64-count)) << bit;
            if (reservedRows[x/64+y*reservationPitch] & bits) return false;
            x += count;
            length -= count;
        }
        return true;
    };
    const auto fitsTemplate = [&](XY origin, const std::vector<TemplateRow>& shape) {
        const int datum = level(origin);
        return std::all_of(shape.begin(),shape.end(),[&](const TemplateRow& row) {
            const XY at{origin.first+row.x,origin.second+row.y};
            return level(at) == datum && flatSpan[index(at)] >= row.length
                && rowIsFree(at.first,at.second,row.length);
        });
    };
    const int searchRadius = MapGenControls::StartingPlotGrowRadius(area);
    constexpr int wordBits = 32, frontierWords = 64;
    const int windowSide = 2*searchRadius+2;
    const bool compactWindow = windowSide*windowSide <= frontierWords*wordBits;
    const int rankedDistance = (2*searchRadius+1)*(2*searchRadius+1);
    struct GrowthOrder {
        int radius = -1;
        std::vector<XY> offsets;
        std::vector<uint16_t> ranks;
    };
    static thread_local GrowthOrder growthOrder;
    if (compactWindow && growthOrder.radius != searchRadius) {
        // An elastic plot always orders the same offsets by distance, X
        // and Y around its center. Rank them once for this plot size.
        GrowthOrder ranked;
        ranked.radius = searchRadius;
        ranked.offsets.reserve(static_cast<size_t>(windowSide)*windowSide);
        for (int dx = -searchRadius; dx <= searchRadius+1; ++dx)
            for (int dy = -searchRadius; dy <= searchRadius+1; ++dy)
                ranked.offsets.emplace_back(dx,dy);
        const auto distanceRank = [](XY at) {
            const int dx = 2*at.first-1, dy = 2*at.second-1;
            return std::make_pair(dx*dx+dy*dy,at);
        };
        std::sort(ranked.offsets.begin(),ranked.offsets.end(),[&](XY a, XY b) {
            return distanceRank(a) < distanceRank(b);
        });
        ranked.ranks.resize(ranked.offsets.size());
        for (size_t i = 0; i < ranked.offsets.size(); ++i) {
            const auto [dx,dy] = ranked.offsets[i];
            ranked.ranks[dx+searchRadius+(dy+searchRadius)*windowSide] = static_cast<uint16_t>(i);
        }
        growthOrder = std::move(ranked);
    }
    const auto firstBit = [](uint32_t word) {
        unsigned long bit;
        _BitScanForward(&bit,word);
        return static_cast<int>(bit);
    };
    std::vector<uint32_t> visited;
    std::vector<uint64_t> growthFrontier;
    uint32_t visit = 0;
    const auto growFloor = [&](XY origin, int plotSize, int reach, std::vector<XY>& cells) {
        const int datum = level(origin);
        const int originIndex = index(origin);
        const int firstX = (std::max)({1,scratchLeft,origin.first-reach})-origin.first;
        const int lastX = (std::min)({side-2,scratchRight,origin.first+reach+1})-origin.first;
        const int firstY = (std::max)({1,scratchTop,origin.second-reach})-origin.second;
        const int lastY = (std::min)({side-2,scratchBottom,origin.second+reach+1})-origin.second;
        if (visited.empty()) visited.resize(floor.size());
        ++visit;
        growthFrontier.clear();
        const bool boundedRanks = compactWindow && reach == searchRadius;
        // The compact grower fits entirely in the ranked window. The
        // larger crest apron also uses these bits for its nearby cells.
        // Farther cells use the heap so an irregular crest can still grow
        // across its full level floor. Every ranked cell precedes every
        // heap cell by distance, even when a detour exposes a nearer cell.
        std::array<uint32_t,frontierWords> pending{};
        std::array<uint32_t,frontierWords/wordBits> nonempty{};
        constexpr auto farther = std::greater<uint64_t>{};
        const auto offer = [&](XY at) {
            const int x = at.first-origin.first, y = at.second-origin.second;
            // The survey bounds and terrain are fixed for this growth.
            // Record blocked cells too, so each neighbour needs one grade
            // and reservation check even when several paths reach it.
            if (x < firstX || x > lastX || y < firstY || y > lastY) return;
            const int cell = originIndex+x+columns*y;
            if (visited[cell] == visit) return;
            visited[cell] = visit;
            if (floor[cell] != datum || mask[cell]) return;
            const int dx = 2*x-1, dy = 2*y-1;
            const int distance = dx*dx+dy*dy;
            if (boundedRanks || (compactWindow && distance <= rankedDistance)) {
                const int rank = growthOrder.ranks[x+searchRadius+(y+searchRadius)*windowSide];
                const int word = rank/wordBits;
                pending[word] |= uint32_t{1} << (rank%wordBits);
                nonempty[word/wordBits] |= uint32_t{1} << (word%wordBits);
                return;
            }
            // Map coordinates fit in two 16-bit fields. Store distance,
            // X and Y in priority order so equal distances keep the same
            // coordinate tie-breaker. Reuse the heap between base surveys.
            const auto rank = (uint64_t{static_cast<uint32_t>(distance)} << 32)
                | (uint64_t{static_cast<uint32_t>(at.first)} << 16) | static_cast<uint32_t>(at.second);
            growthFrontier.push_back(rank);
            std::push_heap(growthFrontier.begin(),growthFrontier.end(),farther);
        };
        const auto takeNearest = [&]() -> XY {
            if (nonempty[0] | nonempty[1]) {
                const int group = nonempty[0] ? 0 : 1;
                const int word = group*wordBits + firstBit(nonempty[group]);
                const int rank = word*wordBits + firstBit(pending[word]);
                pending[word] &= pending[word]-1;
                if (!pending[word]) nonempty[group] &= nonempty[group]-1;
                return add(origin,growthOrder.offsets[rank]);
            }
            std::pop_heap(growthFrontier.begin(),growthFrontier.end(),farther);
            const auto packed = static_cast<uint32_t>(growthFrontier.back());
            growthFrontier.pop_back();
            return {static_cast<int>(packed >> 16),static_cast<int>(packed & 0xffff)};
        };
        for (const auto at : cells) visited[index(at)] = visit;
        for (const auto at : cells) for (const auto delta : cardinal) offer(add(at,delta));
        while (((nonempty[0] | nonempty[1]) || !growthFrontier.empty())
            && cells.size() < static_cast<size_t>(plotSize)) {
            const XY at = takeNearest();
            cells.push_back(at);
            for (const auto delta : cardinal) offer(add(at,delta));
        }
        return cells.size() == static_cast<size_t>(plotSize);
    };
    std::vector<int> openFloor;
    bool capacityCurrent = false;
    const auto coastHasCapacity = [&](XY origin) {
        const int pitch = floorBounds.right-floorBounds.left+2;
        const int rows = floorBounds.bottom-floorBounds.top+2;
        if (!capacityCurrent) {
            // Cells beyond the buildable bounds contribute zero. A narrow
            // raised shelf only needs a prefix sum over its own footprint
            // bounds, even when it is tested in many poses on a large map.
            openFloor.resize(static_cast<size_t>(pitch)*rows);
            for (int y = 1; y < rows; ++y) {
                int sum = 0;
                int at = index({floorBounds.left,floorBounds.top+y-1});
                for (int x = 1; x < pitch; ++x, ++at) {
                    sum += floor[at] >= 0 && !mask[at];
                    openFloor[x+y*pitch] = sum + openFloor[x+(y-1)*pitch];
                }
            }
            capacityCurrent = true;
        }
        // Include both the bounded growth and its fixed central seed.
        static_assert(MapGenControls::MinimumStartingArea <= kStartClearSize*kStartClearSize);
        const int reach = (std::max)(searchRadius,kStartClearOuter);
        const int x = origin.first-floorBounds.left, y = origin.second-floorBounds.top;
        const int left = (std::max)(0,x-reach);
        const int right = (std::min)(pitch-1,x+reach+2);
        const int top = (std::max)(0,y-reach);
        const int bottom = (std::min)(rows-1,y+reach+2);
        // Counting other grades can only overestimate the local space.
        // A failing window cannot grow the requested connected base.
        return openFloor[right+bottom*pitch] - openFloor[left+bottom*pitch]
            - openFloor[right+top*pitch] + openFloor[left+top*pitch] >= area;
    };
    const auto fitCoastalArea = [&](XY origin, std::vector<XY>& cells) {
        // The apron seeds the contiguous plot. Water and beach can sit
        // inside its outline without contributing to its area.
        cells.clear();
        if (!coastHasCapacity(origin)) return false;
        const int datum = level(origin);
        const auto& core = footprints.front();
        for (int i = 0; i < MapGenControls::MinimumStartingArea; ++i) {
            const auto at = add(origin,core[i]);
            if (level(at) != datum || mask[index(at)]) return false;
            cells.push_back(at);
        }
        if (!growFloor(origin,area,searchRadius,cells)) return false;
        // Bound the offset of the centroid and the ratio of the principal
        // axes. A narrow neck or a bay cannot turn this into a long strip.
        double xSum = 0, ySum = 0, xx = 0, yy = 0, xy = 0;
        for (const auto at : cells) {
            const double x = at.first-origin.first-.5, y = at.second-origin.second-.5;
            xSum += x;
            ySum += y;
            xx += x*x;
            yy += y*y;
            xy += x*y;
        }
        const double a = xx-xSum*xSum/area, b = yy-ySum*ySum/area, c = xy-xSum*ySum/area;
        return std::hypot(xSum,ySum) <= area*searchRadius*MapGenControls::StartingPlotCenterTolerance
            && std::hypot(a-b,2*c) <= (a+b)*.36;
    };
    struct StartingAreaDraft {
        XY anchor;
        std::vector<XY> cells;
    };
    constexpr int TemplateAttempts = 3;
    const bool islandLayout = UsesIslandWaterLayout(config_.landType);
    std::vector<int> freeFloorSize;
    struct FloorRun { int left, right, y; };
    std::vector<FloorRun> component;
    const auto roomOnGrade = [&](XY origin) {
        const int datum = level(origin), first = index(origin);
        if (!freeFloorSize[first]) {
            component.clear();
            const auto isFree = [&](int x, int y) {
                const XY at{x,y};
                if (level(at) != datum) return false;
                const int cell = index(at);
                return !mask[cell] && !freeFloorSize[cell];
            };
            int cells = 0;
            const auto rememberRun = [&](int x, int y) {
                int left = x, right = x;
                while (isFree(left-1,y)) --left;
                while (isFree(right+1,y)) ++right;
                const int length = right-left+1;
                std::fill_n(freeFloorSize.begin()+index({left,y}),length,-1);
                cells += length;
                component.push_back({left,right,y});
                return right;
            };
            // Same-grade plots connect by the four sides of a cell. Walk
            // contiguous row segments and visit their overlapping rows.
            // Wide crests then need one frontier entry per run of cells.
            rememberRun(origin.first,origin.second);
            for (size_t i = 0; i < component.size(); ++i) {
                const auto run = component[i];
                for (const int y : {run.y-1,run.y+1})
                    for (int x = run.left; x <= run.right; ++x)
                        if (isFree(x,y)) x = rememberRun(x,y);
            }
            for (const auto run : component)
                std::fill_n(freeFloorSize.begin()+index({run.left,run.y}),run.right-run.left+1,cells);
        }
        return freeFloorSize[first];
    };
    const auto pack = [&](const std::vector<XY>& points, int count, int plotSize, const std::vector<XY>& targets) {
        std::vector<StartingAreaDraft> best;
        if (plotSize > cellCount_/count) return best;
        // Depth and seeded tie-breaking are fixed for a packing order.
        // Each new plot only adds one distance to the nearest-plot score.
        struct Rank { int fixedScore, separation; };
        std::vector<Rank> ranks(points.size());
        const int distanceWeight = targets.empty() ? 16
            : islandLayout && startingDistribution_ == MapGenControls::StartDistribution::Spread ? 2 : 8;
        for (int attempt = 0; attempt <= TemplateAttempts && static_cast<int>(best.size()) < count; ++attempt) {
            std::vector<StartingAreaDraft> draft;
            std::fill(mask.begin(),mask.end(),uint8_t{0});
            std::fill(reservedRows.begin(),reservedRows.end(),uint64_t{0});
            capacityCurrent = false;
            // Edge-first packing can leave room for another full footprint.
            const bool edgeFirst = attempt >= 2;
            const int depthWeight = edgeFirst ? -2 : attempt == 1 ? 8 : 3;
            const int targetWeight = (attempt == 0 ? 2 : 4)-static_cast<int>(islandLayout);
            const int comfortLimit = targets.empty() || islandLayout ? (radius*3)/5+1 : radius;
            const unsigned randomRange = edgeFirst || targets.empty() ? 6*radius : radius;
            for (int player = 0; player < count; ++player) {
                freeFloorSize.clear();
                if (onlyRaisedPlots && plotSize > area) {
                    // A plot must fit on one connected, unreserved grade.
                    // Sum the capacity of the remaining crests before
                    // ranking centers. If an early plot has divided the
                    // available floor into small pieces, this packing order
                    // cannot finish. Other orders still get their full try.
                    freeFloorSize.resize(floor.size());
                    int capacity = 0;
                    for (const auto at : points) {
                        if (mask[index(at)] || freeFloorSize[index(at)]) continue;
                        capacity += roomOnGrade(at) / plotSize;
                        if (capacity >= count-player) break;
                    }
                    if (capacity < count-player) break;
                }
                const auto preferred = [&](XY at) {
                    return preferredCenters && raisedRoom[index(at)] == 2 && preferredCenters->count(at);
                };
                using Candidate = std::pair<int,XY>;
                std::vector<Candidate> candidates;
                candidates.reserve(points.size());
                for (size_t i = 0; i < points.size(); ++i) {
                    const auto at = points[i];
                    const int cell = index(at);
                    if (mask[cell] || anchorClearance[cell] == ClearanceStatus::Blocked
                        || (preferredCenters && level(at) > scene.baseLevel && !preferred(at))) continue;
                    auto& rank = ranks[i];
                    if (player == 0) {
                        const int comfort = (std::min)(comfortLimit,clearance[cell]);
                        const auto random = CoordHash(at.first,at.second,config_.mapRngSeed ^ (0xA55E11u + attempt));
                        rank = {comfort*comfort*depthWeight + static_cast<int>(random%randomRange),16*area};
                    } else {
                        rank.separation = (std::min)(rank.separation,StartDistanceSquared(at,draft.back().anchor));
                    }
                    const int targetPenalty = targets.empty() || attempt == TemplateAttempts ? 0
                        : StartDistanceSquared(at,targets[player])/targetWeight;
                    const int separation = player == 0 ? 0 : rank.separation/distanceWeight;
                    // A reachable crest competes with the other full plots.
                    // Keep its preference within the seeded ranking rather
                    // than assigning the first player to a raised position.
                    const int crestPreference = preferred(at) ? radius : 0;
                    candidates.emplace_back(rank.fixedScore + separation - targetPenalty + crestPreference,at);
                }
                // Visit the same descending ranks, without sorting every
                // unused center when an early candidate fits the land.
                std::make_heap(candidates.begin(),candidates.end());
                std::vector<XY> cells;
                cells.reserve(plotSize);
                while (!candidates.empty()) {
                    std::pop_heap(candidates.begin(),candidates.end());
                    const auto at = candidates.back().second;
                    candidates.pop_back();
                    if (!clearAnchor(at)) continue;
                    const int reservedArea = preferred(at) ? crestArea : plotSize;
                    if (reservedArea > area) {
                        // After another player takes a plot, a narrow crest
                        // can split into several fragments. Measure each
                        // remaining component once for this player instead
                        // of growing the same undersized fragment per anchor.
                        if (freeFloorSize.empty()) freeFloorSize.resize(floor.size());
                        if (roomOnGrade(at) < reservedArea) continue;
                    }
                    if (attempt == TemplateAttempts) {
                        if (!fitCoastalArea(at,cells)) continue;
                    } else {
                        const auto shape = std::find_if(footprintRows.begin(),footprintRows.end(),
                            [&](const auto& rows) { return fitsTemplate(at,rows); });
                        if (shape != footprintRows.end()) {
                            for (const auto offset : footprints[shape-footprintRows.begin()]) cells.push_back(add(at,offset));
                        } else {
                            // Use the same compact grower as a coastal base
                            // for an irregular but sufficiently wide crest.
                            if (!preferred(at) || !fitCoastalArea(at,cells)) {
                                cells.clear();
                                continue;
                            }
                        }
                    }
                    // Keep the compact base shape and reserve additional
                    // same-grade ground around it on a raised island.
                    if (reservedArea > area && !growFloor(at,reservedArea,side,cells)) {
                        cells.clear();
                        continue;
                    }
                    for (const auto point : cells) {
                        mask[index(point)] = 1;
                        const int column = point.first-scratchLeft, row = point.second-scratchTop;
                        reservedRows[column/64+row*reservationPitch] |= uint64_t{1} << (column%64);
                    }
                    capacityCurrent = false;
                    draft.push_back({at,std::move(cells)});
                    break;
                }
                if (draft.size() != static_cast<size_t>(player+1)) break;
            }
            if (draft.size() > best.size()) best = std::move(draft);
        }
        return best;
    };
    const bool archipelago = config_.landType == RmLandType::Archipelago;
    const bool teamContinent = config_.landType == RmLandType::TeamContinent;
    auto slots = requestedSlots;
    if (slots.empty() && (archipelago || teamContinent) && !sourceIslandLabels_.empty()) {
        const size_t expected = archipelago ? static_cast<size_t>(players) : teamIslandPlayers_.size();
        if (primaryIslandIds_.size() != expected) {
            DiagLog("START-AREA expected=%zu distinct primary islands found=%zu",expected,primaryIslandIds_.size());
            return {};
        }
        for (size_t i = 0; i < expected; ++i) {
            const int count = archipelago ? 1 : teamIslandPlayers_[i];
            slots.insert(slots.end(),count,primaryIslandIds_[i]);
        }
    }
    if (teamContinent) {
        for (const int island : slots) {
            const auto id = std::find(primaryIslandIds_.begin(),primaryIslandIds_.end(),island);
            if (id == primaryIslandIds_.end()) return {};
            plan.teams.push_back(static_cast<uint8_t>(id-primaryIslandIds_.begin()+1));
        }
    }

    std::vector<StartingAreaDraft> draft;
    if (slots.empty()) {
        draft = pack(centers,players,area,startingLayoutTargets_);
        if (draft.size() != static_cast<size_t>(players)) {
            DiagLog("START-AREA capacity requested=%d area=%d fitted=%zu",players,area,draft.size());
            return {};
        }
        if (!islandLayout && !preferredCenters && waterAmount_ && (NeedsTeamConnections() || needsInlandLinks)) {
            StartingAreaPlan proposed;
            for (const auto& plot : draft) proposed.anchors.push_back(plot.anchor);
            proposed.teams = SpatialStartingTeams(proposed.anchors);
            const MapGenConnections::WheelNetwork wheel(scene, {}, false, !needsInlandLinks);
            const auto groups = IslandConnectionTargets(scene, wheel, &proposed);
            const bool split = std::any_of(groups.begin(), groups.end(), [&](const auto& group) {
                if (group.size() < 2) return false;
                const int component = wheel.Component(group.front());
                return component < 0 || std::any_of(group.begin() + 1, group.end(),
                    [&](XY at) { return wheel.Component(at) != component; });
            });
            if (split) {
                proposed.mask = mask;
                for (const auto& plot : draft) proposed.areas.push_back(plot.cells);
                if (!SelectRequiredIslandBridges(scene, true, &proposed).connected) {
                    // Replace isolated plots while all full-size candidates are
                    // still available. Inland plots must reach the main banks
                    // as well as each other.
                    std::set<int> bankComponents;
                    if (needsInlandLinks) {
                        const StartingAreaPlan noStarts;
                        const auto banks = IslandConnectionTargets(scene, wheel, &noStarts);
                        for (const auto at : banks.front()) bankComponents.insert(wheel.Component(at));
                    }
                    std::map<int, std::vector<XY>> connectedCenters;
                    for (const auto at : centers) {
                        const int component = wheel.Component(at);
                        if (component >= 0 && (bankComponents.empty()
                            || (bankComponents.size() == 1 && bankComponents.count(component))))
                            connectedCenters[component].push_back(at);
                    }
                    const auto main = std::max_element(connectedCenters.begin(), connectedCenters.end(),
                        [](const auto& a, const auto& b) { return a.second.size() < b.second.size(); });
                    if (main != connectedCenters.end()) {
                        auto connected = pack(main->second, players, area, startingLayoutTargets_);
                        if (connected.size() == draft.size()) {
                            DiagLog("START-AREA inland plots repacked on wheel component=%d", main->first);
                            draft = std::move(connected);
                        }
                    }
                }
            }
        }
    } else {
        // Parallel vectors keep the final waypoint order even when several
        // slots share one physical island and are packed together.
        std::map<int,std::vector<size_t>> islandSlots;
        for (size_t i = 0; i < slots.size(); ++i) islandSlots[slots[i]].push_back(i);
        draft.resize(slots.size());
        std::vector<XY> locations(slots.size());
        if (!startingLayoutTargets_.empty()) {
            for (const auto seed : primaryIslandSeeds_) {
                const auto island = islandSlots.find(SourceIslandAt(seed,0));
                if (island == islandSlots.end()) continue;
                for (const size_t slot : island->second) locations[slot] = seed;
            }
        }
        const auto targets = std::find(locations.begin(),locations.end(),XY{}) == locations.end()
            ? MatchStartingTargets(locations) : std::vector<XY>{};
        for (const auto& entry : islandSlots) {
            const int source = entry.first;
            std::vector<XY> local;
            for (const auto at : centers) if (SourceIslandAt(at,0) == source) local.push_back(at);
            const int count = static_cast<int>(entry.second.size());
            const bool raised = !relief.empty() && relief[source] != IslandRelief::Flat;
            const int plotSize = raised ? crestArea : area;
            std::vector<XY> localTargets;
            if (!targets.empty())
                for (const size_t slot : entry.second) localTargets.push_back(targets[slot]);
            auto fitted = pack(local,count,plotSize,localTargets);
            if (static_cast<int>(fitted.size()) != count) {
                DiagLog("START-AREA island=%d requested=%d area=%d fitted=%zu",source,count,plotSize,fitted.size());
                return {};
            }
            for (size_t i = 0; i < fitted.size(); ++i) draft[entry.second[i]] = std::move(fitted[i]);
        }
    }

    auto& anchors = plan.anchors;
    auto& areas = plan.areas;
    std::fill(mask.begin(),mask.end(),0);
    for (auto& slot : draft) {
        const uint8_t player = static_cast<uint8_t>(anchors.size()+1);
        // The larger plot is fitted as one continuous floor. Only its
        // inner base is used for the player area and starting resources.
        for (size_t i = 0; i < slot.cells.size(); ++i)
            mask[index(slot.cells[i])] = i < static_cast<size_t>(area) ? player : kStartTerrainShoulder+player;
        slot.cells.resize(area);
        anchors.push_back(slot.anchor);
        areas.push_back(std::move(slot.cells));
    }
    // Protect a flat shoulder where a cliff can paint its low frames.
    // The shoulder belongs to the surrounding terrain rather than the base.
    constexpr int shoulder = 3;
    for (const auto& cells : areas) for (const auto at : cells)
        for (int dy = -shoulder; dy <= shoulder; ++dy)
            for (int dx = -shoulder; dx <= shoulder; ++dx) {
                const XY next{at.first+dx,at.second+dy};
                if (level(next) == level(at) && !mask[index(next)]) mask[index(next)] = kStartTerrainShoulder;
            }
    // Successful callers receive the usual world-indexed reservation map.
    // Rejected poses never allocate or clear its outer rows.
    if (columns == side && scratchRows == side) plan.mask = std::move(mask);
    else {
        plan.mask.resize(static_cast<size_t>(side)*side);
        for (int row = 0; row < scratchRows; ++row)
            std::copy_n(mask.begin()+row*columns,columns,plan.mask.begin()+scratchLeft+(scratchTop+row)*side);
    }
    return plan;
}

void RandomMapGenerator::CommitStartingAreas(StartingAreaPlan plan, const MapGenConnections::Snapshot& scene)
{
    startAreaMask_ = std::move(plan.mask);
    startingAreas_ = std::move(plan.areas);
    startingTeams_ = plan.teams.empty() ? SpatialStartingTeams(plan.anchors) : std::move(plan.teams);
    SetIslandTeams(plan.anchors,startingTeams_);
    startingPoints_.clear();
    startingPointCount_ = static_cast<int>(plan.anchors.size());
    for (int i = 0; i < startingPointCount_; ++i) {
        const auto at = plan.anchors[i];
        const CellStruct coords{static_cast<int16_t>(at.first), static_cast<int16_t>(at.second)};
        waypoints_[i] = coords;
        startingPoints_.emplace_back(i,coords);
        DiagLog("START-AREA player=%d xyz=%d,%d,%d cells=%zu team=%d",i,at.first,at.second,
            scene.cells.at(at).level,startingAreas_[i].size(),startingTeams_.empty() ? 0 : startingTeams_[i]);
        if (IsReservedWaterfallApron(at.first,at.second) && scene.cells.at(at).level > scene.baseLevel)
            DiagLog("WATERFALL-START player=%d center=%d,%d cells=%zu",i,at.first,at.second,startingAreas_[i].size());
    }
}

// ---------------------------------------------------------------------------
// Step 1 - sub_594B50 (0x594B50 - 0x5953FF)
//
// Picks the regions the starting points sit in:
//
//   1. prepares the five MovementZones (3 x Amphibious, 2 x Normal) and selects
//      one through the global n3 (0xABE014) - the same global the tech-building
//      stage gates on;
//   2. throws away every region smaller than
//      max(dword_ABE15C * dword_ABE158 * 0.03, 400.0);
//   3. seeds regions over the cells that pass sub_5AC230, carry no region mark
//      (work +14 == -1), are Passable and whose move error matches the reference
//      read through sub_56C510;
//   4. ranks the survivors by id + regionCount * (500000 - cellCount);
//   5. splits the global starting-point budget (dword_ABE028) across the
//      selected regions in proportion to their CUMULATIVE cellCount: each
//      share is F2I64(running / total * budget + 0.5) minus what is already
//      spent (subtracting the integer spent commutes with the truncation), and
//      the last region takes the remainder so no point is lost to rounding;
//   6. stamps each region's cells (sub_594870).
//
// Always answers true.
// ---------------------------------------------------------------------------
bool RandomMapGenerator::SelectStartingPointRegions()
{
    // ---- 1. movement zone (0x594b53 - 0x594b9b) ---------------------------
    // The vanilla builds a five-slot table and indexes it with the global n3:
    //     nMovementZone[5] = { 5, 5, 5, 0, 0 }     (0x594b59: eax = 5 for the
    //                                               first three, 0 for the rest)
    //     selected = nMovementZone[n3]             (n3 is 1..3)
    // so n3 == 3 lands on 0 and n3 == 1 or 2 land on 5. The value indexes
    // MapClass::MovementZones.
    static const int kZoneTable[5] = { 5, 5, 5, 0, 0 };
    const int n3 = config_.global.n3;
    const int movementZone = kZoneTable[(n3 >= 0 && n3 < 5) ? n3 : 0];

    // ---- 2. the reference move error (0x594b62 - 0x594bb0) ----------------
    // sub_56C510 rebuilds the zones and answers the number of the LARGEST zone;
    // that number indexes the selected zone's cost table to give the value every
    // seeded cell must match.
    const int largestZone = RebuildMoveZones();
    int referenceError = 0;
    if (movementZone >= 0 && movementZone < 13)
    {
        const std::vector<int>& table = movementZones_[movementZone];
        if (largestZone >= 0 && largestZone < static_cast<int>(table.size()))
            referenceError = table[static_cast<size_t>(largestZone)];
    }

    // ---- 3. the region size floor (0x594b53 - 0x594b9b) -------------------
    //     number = this[97] (map HEIGHT) * this[96] (map WIDTH) * 0.03
    //     if (number < 400) number = 400;   minCells = F2I64(number)
    // Both are size_ fields, not the constant 0 an earlier reading used (see the
    // file header): 70*70*0.03 = 147 -> floor 400, 120*120*0.03 = 432.
    double number = static_cast<double>(size_.height)
                  * static_cast<double>(size_.width) * 0.03;
    if (number < 400.0)
        number = 400.0;
    const int minCells = static_cast<int>(number);         // F2I64 truncates

    // ---- 4. clear every region (0x594bc0, sub_58CE90) ---------------------
    // The vanilla first zeroes both work marks of every cell, then tears the
    // region objects down and resets the id counter.
    {
        const int side = size_.workSide;
        const int workCount = side * side;
        for (int idx = 0; idx < workCount; ++idx)
        {
            workCells_[idx].data[14] = -1;
            workCells_[idx].data[15] = -1;
        }
        for (int i = static_cast<int>(regions_.size()) - 1; i >= 0; --i)
        {
            if (regions_[i] != nullptr)
                ReleaseRegionObject(regions_[i], true);
        }
        regionIdCounter_ = 0;
    }

    // ---- 5. seed one region per qualifying cell (0x594be0 - 0x594e00) -----
    // Every diamond cell that is in the usable diamond, carries no region mark,
    // is Passable and whose move error equals the reference value starts a
    // region (sub_594420 flood-fills it).
    {
        int diagInDiamond = 0;
        int diagPassable = 0;
        int diagMatchErr = 0;
        CellIterator it;
        it.Reset(cellSlots_, size_.mapWidth, slotStride_);
        while (MapCell* cell = it.Next())
        {
            const int16_t x = static_cast<int16_t>(cell->MapCoords & 0xFFFF);
            const int16_t y = static_cast<int16_t>((uint32_t)cell->MapCoords >> 16);

            if (!CellExists(x, y))
                continue;
            ++diagInDiamond;
            if (cell->Passability != PassabilityType_Passable)
                continue;
            ++diagPassable;
            if (GetMoveError(CellStruct{ x, y }, movementZone) != referenceError)
                continue;
            ++diagMatchErr;

            if (workCells_[x + size_.workSide * y].data[14] != -1)
                continue;

            SeedRegionFromCell(cell, movementZone, referenceError);
        }
        DiagLog("SP-CELLS inDiamond=%d passable=%d passableAndErrMatch=%d refErr=%d",
                diagInDiamond, diagPassable, diagMatchErr, referenceError);
    }

    // Cutting-cause diagnostic: count every diamond cell by Passability class; among pure
    // passable cells (Passable=0) look at the distribution of GetMoveError values (only
    // == referenceError is usable flat ground for a start point; the rest are water / beach /
    // trees etc. that the Normal region maps to other cost classes - the things that cut the
    // flat ground apart).
    {
        int passHist[8] = { 0, 0, 0, 0, 0, 0, 0, 0 };
        int errMatch = 0;
        int errOther = 0;
        int errOtherVals[16] = { 0 };
        CellIterator it;
        it.Reset(cellSlots_, size_.mapWidth, slotStride_);
        while (MapCell* cell = it.Next())
        {
            const int16_t x = static_cast<int16_t>(cell->MapCoords & 0xFFFF);
            const int16_t y = static_cast<int16_t>((uint32_t)cell->MapCoords >> 16);
            if (!CellExists(x, y))
                continue;
            int pc = cell->Passability;
            if (pc < 0 || pc > 7)
                pc = 7;
            ++passHist[pc];
            if (cell->Passability == PassabilityType_Passable)
            {
                const int e = GetMoveError(CellStruct{ x, y }, movementZone);
                if (e == referenceError)
                    ++errMatch;
                else
                {
                    ++errOther;
                    if (e >= 0 && e < 16)
                        ++errOtherVals[e];
                }
            }
        }
        DiagLog("SP-PASS pass0=%d crush1=%d destroy2=%d beach3=%d water4=%d free5=%d impass6=%d outside7=%d",
                passHist[0], passHist[1], passHist[2], passHist[3],
                passHist[4], passHist[5], passHist[6], passHist[7]);
        std::string errDist = "SP-ERRDIST";
        for (int e = 0; e < 16; ++e)
            if (errOtherVals[e] > 0)
                errDist += " e" + std::to_string(e) + "=" + std::to_string(errOtherVals[e]);
        DiagLog("%s (passableErrMatch=%d passableErrOther=%d)",
                errDist.c_str(), errMatch, errOther);
    }

    // ---- 6. cull the small regions (0x594e10 - 0x594e78) ------------------
    int seededRegions = 0;
    int maxSeenCells = 0;
    int hist200 = 0, hist300 = 0, hist400 = 0;
    for (size_t i = 0; i < regions_.size(); ++i)
    {
        if (regions_[i] == nullptr)
            continue;
        ++seededRegions;
        const int cc = regions_[i]->cellCount;
        if (cc > maxSeenCells)
            maxSeenCells = cc;
        if (cc >= 200) ++hist200;
        if (cc >= 300) ++hist300;
        if (cc >= 400) ++hist400;
    }
    for (int i = static_cast<int>(regions_.size()) - 1; i >= 0; --i)
    {
        MapRegion* region = regions_[i];
        if (region != nullptr && region->cellCount < minCells)
            ReleaseRegionObject(region, true);
    }
    DiagLog("SP-SIZE maxRegionCells=%d  >=200:%d >=300:%d >=400:%d",
            maxSeenCells, hist200, hist300, hist400);

    // Isolation diagnostic: one-shot 8-neighbour flood fill over "Passable and err ==
    // referenceError" cells (same criterion as SeedRegionFromCell), stamping a block id on
    // each; then, for the largest 5 blocks, tally the classes of the ineligible cells just
    // outside their border to see what mostly cuts the flat ground apart.
    {
        const int side = size_.workSide;
        static const int16_t kDX[8] = { 0,1,1,1,0,-1,-1,-1 };
        static const int16_t kDY[8] = { -1,-1,0,1,1,1,0,-1 };

        auto isGood = [&](int x, int y) -> bool
        {
            if (!CellExists(static_cast<int16_t>(x), static_cast<int16_t>(y)))
                return false;
            const MapCell* c = CellAt(x, y);
            return c->Passability == PassabilityType_Passable
                && GetMoveError(CellStruct{ static_cast<int16_t>(x),
                                            static_cast<int16_t>(y) },
                                movementZone) == referenceError;
        };

        std::vector<int> blockOf(static_cast<size_t>(side) * side, -1);
        std::vector<int> blockSize;
        for (int sy = 0; sy < side; ++sy)
        {
            for (int sx = 0; sx < side; ++sx)
            {
                const int seedIdx = sx + side * sy;
                if (blockOf[seedIdx] != -1 || !isGood(sx, sy))
                    continue;
                const int bid = static_cast<int>(blockSize.size());
                blockSize.push_back(0);
                std::vector<int> st;
                st.push_back(seedIdx);
                blockOf[seedIdx] = bid;
                while (!st.empty())
                {
                    const int idx = st.back();
                    st.pop_back();
                    ++blockSize[bid];
                    const int px = idx % side;
                    const int py = idx / side;
                    for (int d = 0; d < 8; ++d)
                    {
                        const int nx = px + kDX[d];
                        const int ny = py + kDY[d];
                        if (nx < 0 || ny < 0 || nx >= side || ny >= side)
                            continue;
                        const int ni = nx + side * ny;
                        if (blockOf[ni] != -1 || !isGood(nx, ny))
                            continue;
                        blockOf[ni] = bid;
                        st.push_back(ni);
                    }
                }
            }
        }

        std::vector<std::pair<int,int> > bySize;
        for (size_t bi = 0; bi < blockSize.size(); ++bi)
            bySize.push_back(std::make_pair(static_cast<int>(bi), blockSize[bi]));
        std::sort(bySize.begin(), bySize.end(),
                  [](const std::pair<int,int>& a, const std::pair<int,int>& b)
                  { return a.second > b.second; });

        for (int rank = 0; rank < 5 && rank < static_cast<int>(bySize.size()); ++rank)
        {
            const int bid = bySize[rank].first;
            int nbBeach=0, nbWater=0, nbImpass=0, nbE1=0, nbOut=0, nbOther=0;
            for (int idx = 0; idx < side*side; ++idx)
            {
                if (blockOf[idx] != bid)
                    continue;
                const int px = idx % side;
                const int py = idx / side;
                for (int d = 0; d < 8; ++d)
                {
                    const int nx = px + kDX[d], ny = py + kDY[d];
                    if (nx<0||ny<0||nx>=side||ny>=side) { ++nbOut; continue; }
                    if (!CellExists(static_cast<int16_t>(nx), static_cast<int16_t>(ny)))
                    { ++nbOut; continue; }
                    const MapCell* nc = CellAt(nx, ny);
    if (isGood(nx, ny)) continue;          // eligible flat ground (this block or another)
                    if (nc->Passability == PassabilityType_Beach) ++nbBeach;
                    else if (nc->Passability == PassabilityType_Water) ++nbWater;
                    else if (nc->Passability == PassabilityType_Impassable) ++nbImpass;
                    else if (nc->Passability == PassabilityType_OutsideMap) ++nbOut;
                    else if (nc->Passability == PassabilityType_Passable) ++nbE1;
                    else ++nbOther;
                }
            }
            DiagLog("SP-BLOCK rank=%d size=%d neighbours: beach=%d water=%d impass=%d otherFlat=%d outside=%d other=%d",
                    rank + 1, bySize[rank].second,
                    nbBeach, nbWater, nbImpass, nbE1, nbOut, nbOther);
        }
    }
    int survivingRegions = 0;
    for (size_t i = 0; i < regions_.size(); ++i)
        if (regions_[i] != nullptr)
            ++survivingRegions;
    DiagLog("SP-REGIONS n3=%d zone=%d refErr=%d minCells=%d seeded=%d surviving=%d",
            n3, movementZone, referenceError, minCells,
            seededRegions, survivingRegions);

    // ---- 7. rank, select and split the starting-point budget --------------
    // (0x594e80 - 0x5952xx). Ranked by `id + regionCount * (500000 - cellCount)`,
    // i.e. the biggest regions first; the global budget dword_ABE028 is then
    // handed out in proportion to cellCount, the LAST region taking whatever is
    // left so rounding cannot lose a point.
    std::vector<MapRegion*> selected;
    {
        // vanilla keeps at most 10 candidates (sub_5AD930(10))
        std::vector<std::pair<int, MapRegion*> > ranked;
        ranked.reserve(regions_.size());
        const int regionCount = static_cast<int>(regions_.size());
        for (size_t i = 0; i < regions_.size(); ++i)
        {
            MapRegion* r = regions_[i];
            if (r == nullptr)
                continue;
            const int score = r->id + regionCount * (500000 - r->cellCount);
            ranked.push_back(std::make_pair(score, r));
        }
        std::stable_sort(ranked.begin(), ranked.end(),
                         [](const std::pair<int, MapRegion*>& a,
                            const std::pair<int, MapRegion*>& b)
                         {
                             return a.first < b.first;
                         });

        const size_t take = ranked.size() < 10 ? ranked.size() : 10;
        for (size_t i = 0; i < take; ++i)
            selected.push_back(ranked[i].second);
    }

    {
        long long total = 0;
        for (size_t i = 0; i < selected.size(); ++i)
            total += selected[i]->cellCount;

        const long long budget = config_.playerCount;    // dword_ABE028 = NumPlayers
        long long running = 0;
        long long spent = 0;
        for (size_t i = 0; i < selected.size(); ++i)
        {
            running += selected[i]->cellCount;           // 0x5951xx: v21 += cellCount

            long long share;
            if (i + 1 == selected.size())
            {
                share = budget - spent;                  // the last takes the rest
            }
            else
            {
                // F2I64(running / total * budget + 0.5 - spent). The vanilla
                // carries `spent` in the high dword of the same 64-bit value
                // that holds the budget, which is where the subtraction comes
                // from; subtracting it outside the truncation is the same thing
                // because it is an integer.
                share = (total > 0)
                          ? F2I64(static_cast<double>(running)
                                  / static_cast<double>(total)
                                  * static_cast<double>(budget) + 0.5) - spent
                          : 0;
            }
            selected[i]->startingPoints = static_cast<int>(share);
            spent += share;
            DiagLog("SP-SELECT rank=%d total=%lld budget=%lld region id=%d cells=%d share=%lld",
                    static_cast<int>(i), total, budget,
                    selected[i]->id, selected[i]->cellCount, share);
        }
    }
    if (selected.empty())
        DiagLog("SP-SELECT no region passed the size floor - budget cannot be assigned");

    // ---- 8. stamp the starting-point cells (0x5952xx, sub_594870) ---------
    // The offset is the running starting-point number, and it advances by the
    // region's share even when the region could not supply that many picks.
    int offset = 0;
    for (size_t i = 0; i < selected.size(); ++i)
    {
        StampStartingPointCells(selected[i], offset);
        offset += selected[i]->startingPoints;
    }
    startingPointCount_ = offset;

    // ---- 8b. stable start-point fallback: when the strict rule places nothing, widen the ring --
    // Vanilla insists on "purely passable + movement cost == the largest component". On this
    // port's mountains (ramp density raised on purpose) cliffs and slopes cut one piece of
    // walkable flat ground into different movement components, so the largest component
    // splinters into chunks of <400 cells and there is nowhere to put the players (seed
    // 0x524E55BC measured: the largest chunk is 327 cells, with another 1090 walkable flat
    // cells in other components). The relax is "pure passable flat ground only", which merges
    // adjacent flat cells of different components into one big area; allocation and placement
    // then run as before. This only changes the enclosure criterion of the start-point stage -
    // not the terrain, and not normal maps (they place their points under the strict rule and
    // never reach here).
    if (startingPoints_.empty())
    {
        startpointRelaxedMove_ = true;
        DiagLog("SP-RELAX strict pass produced 0 start points - reseeding on plain-passable ground");

    // clear the field (same as step 4)
        {
            const int side2 = size_.workSide;
            const int workCount2 = side2 * side2;
            for (int idx = 0; idx < workCount2; ++idx)
            {
                workCells_[idx].data[14] = -1;
                workCells_[idx].data[15] = -1;
            }
            for (int i = static_cast<int>(regions_.size()) - 1; i >= 0; --i)
                if (regions_[i] != nullptr)
                    ReleaseRegionObject(regions_[i], true);
            regionIdCounter_ = 0;
        }

    // relaxed seeding: inside the diamond, unmarked, purely passable (the flood ignores movement components too)
        {
            CellIterator it;
            it.Reset(cellSlots_, size_.mapWidth, slotStride_);
            while (MapCell* cell = it.Next())
            {
                const int16_t x = static_cast<int16_t>(cell->MapCoords & 0xFFFF);
                const int16_t y = static_cast<int16_t>((uint32_t)cell->MapCoords >> 16);
                if (!CellExists(x, y))
                    continue;
                if (workCells_[x + size_.workSide * y].data[14] != -1)
                    continue;
                if (cell->Passability != PassabilityType_Passable)
                    continue;
                SeedRegionFromCell(cell, movementZone, referenceError);
            }
        }

    // Drop small blocks. A flat plateau can fragment more than vanilla's 400-cell threshold;
    // the threshold is min(400, largest block size) so the largest plateau always qualifies
    // (otherwise there would be 0 start points again).
        int maxRelaxCells = 0;
        for (size_t i = 0; i < regions_.size(); ++i)
            if (regions_[i] != nullptr && regions_[i]->cellCount > maxRelaxCells)
                maxRelaxCells = regions_[i]->cellCount;
        const int relaxFloor = (maxRelaxCells < minCells) ? maxRelaxCells : minCells;
        for (int i = static_cast<int>(regions_.size()) - 1; i >= 0; --i)
        {
            MapRegion* region = regions_[i];
            if (region != nullptr && region->cellCount < relaxFloor)
                ReleaseRegionObject(region, true);
        }
        DiagLog("SP-RELAX-FLOOR floor=%d maxSameLevelCells=%d", relaxFloor, maxRelaxCells);

    // take the top 10 by size
        std::vector<MapRegion*> relaxedSelected;
        {
            std::vector<std::pair<int, MapRegion*> > ranked;
            ranked.reserve(regions_.size());
            const int regionCount = static_cast<int>(regions_.size());
            for (size_t i = 0; i < regions_.size(); ++i)
            {
                MapRegion* r = regions_[i];
                if (r == nullptr)
                    continue;
                ranked.push_back(std::make_pair(
                    r->id + regionCount * (500000 - r->cellCount), r));
            }
            std::stable_sort(ranked.begin(), ranked.end(),
                [](const std::pair<int, MapRegion*>& a,
                   const std::pair<int, MapRegion*>& b)
                { return a.first < b.first; });
            const size_t take = ranked.size() < 10 ? ranked.size() : 10;
            for (size_t i = 0; i < take; ++i)
                relaxedSelected.push_back(ranked[i].second);
        }

    // Allocation: under the relaxed rule the blocks are separated by water / cliffs with no
    // land route between them (they only split because even the 8-neighbourhood does not
    // connect). Spreading the players over different blocks would leave them unable to reach
    // each other overland, so every slot goes to the largest block (the main continent) and
    // the rest get 0 - all players then land on one orthogonally connected piece of walkable
    // ground. Within the block, sites are still spread as far apart as possible.
        {
            const long long budget = config_.playerCount;
            for (size_t i = 0; i < relaxedSelected.size(); ++i)
            {
                const long long share = (i == 0) ? budget : 0;
                relaxedSelected[i]->startingPoints = static_cast<int>(share);
                DiagLog("SP-RELAX-SELECT rank=%d budget=%lld region id=%d cells=%d share=%lld%s",
                        static_cast<int>(i), budget,
                        relaxedSelected[i]->id, relaxedSelected[i]->cellCount, share,
                        i == 0 ? " (mainland, all players)" : " (separated by water/cliff, 0)");
            }
        }

    // Re-place the start points (first clearing the empty slots and waypoint counters the strict path left behind)
        startingPoints_.clear();
        offset = 0;
        for (size_t i = 0; i < relaxedSelected.size(); ++i)
        {
            StampStartingPointCells(relaxedSelected[i], offset);
            offset += relaxedSelected[i]->startingPoints;
        }
        startingPointCount_ = offset;
        DiagLog("SP-RELAX done: regions=%d startPoints=%d",
                static_cast<int>(relaxedSelected.size()),
                static_cast<int>(startingPoints_.size()));

        startpointRelaxedMove_ = false;
    }

    // ---- 9. start-point connectivity guarantee (port customisation, CreateHills untouched) --
    // The allocation above may place players in different regions; even at the same movement
    // cost they may not be adjacent in the 8-neighbour equal-height sense (other cell classes
    // in between). Right after placement the current height field is checked: every start
    // point must lie on one "passable + same elevation + orthogonally connected" plane (zero
    // height difference inside it, so units reach each other without relying on ramp
    // orientation). Otherwise all points are pulled onto the largest such plane and spread
    // again.
    EnsureStartingPointsConnected();

    return true;
}

bool RandomMapGenerator::IsCliffClearAround(CellStruct anchor, int radius)
{
    if (!CellExists(anchor.X, anchor.Y))
        return false;
    const int baseLevel = CellAt(anchor.X, anchor.Y)->Level;

    for (int cy = anchor.Y - radius; cy <= anchor.Y + radius; ++cy)
    {
        for (int cx = anchor.X - radius; cx <= anchor.X + radius; ++cx)
        {
            const int16_t ax = static_cast<int16_t>(cx);
            const int16_t ay = static_cast<int16_t>(cy);
            if (!CellExists(ax, ay))
                continue;
            const MapCell* q = CellAt(ax, ay);
            const int diff = q->Level - baseLevel;
            if (q->SlopeIndex != 0
                || q->Passability == PassabilityType_Impassable
                || diff >= 2 || diff <= -2)
            {
                return false;
            }
        }
    }
    return true;
}

// ---------------------------------------------------------------------------
// BuildCoastalDistance [port-only]
//
    // Step-count table behind the "near the sea" test for start points on large islands.
    // Vanilla RMG has no such rule; it is a custom rule: a start point must reach the sea
    // overland within 15 steps (kCoastalSteps).
//
    //   1. Flood the "outer sea" first: start from water cells "against the map rim" - the rim
    //      being the unusable band (Passability == OutsideMap, the ring outside IsWithinUsableArea).
    //      Orthogonal flood only between cells with Passability == Water. Water that cannot
    //      reach the rim (inland lakes, rivers) drops out - exactly "water that does not count
    //      as the island's surrounding sea".
    //      Note: a neighbour leaving the diamond (CellExists == false) is NOT a boundary - on
    //      that big-island map the outermost ring is all OutsideMap, not water, so no water
    //      cell touches the diamond edge and the flood finds 0 sea cells (rmg_20261003_210359
    //      had seaCells=0 and every candidate rejected because of exactly this).
    //   2. Then seed from land cells touching the outer sea and run a multi-source BFS with the
    //      very same land criterion used for start-point connectivity: walkable = Passable/Beach;
    //      equal Level = direct; difference 1 needs a real slope (SlopeIndex != 0); 2 or more
    //      is blocked. Record the number of steps from each walkable cell to the sea.
//
    // Outer sea cells are 0, land cells touching the sea are 1, the rest increase by steps; unreachable cells stay -1.
// ---------------------------------------------------------------------------
static const int kCoastalSteps = 15;

std::vector<int> RandomMapGenerator::BuildCoastalDistance()
{
    const int side = size_.workSide;
    const size_t total = static_cast<size_t>(side) * static_cast<size_t>(side);
    static const int16_t kDX[4] = { 0, 1, 0, -1 };
    static const int16_t kDY[4] = { -1, 0, 1, 0 };

    std::vector<uint8_t> sea(total, 0);
    std::vector<int> distance(total, -1);
    std::vector<int> queue;

    // ---- 1. outer-sea flood (water cells only, and they must touch the OutsideMap rim) --
    CellIterator it;
    it.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (MapCell* cell = it.Next())
    {
        if (cell->Passability != PassabilityType_Water)
            continue;
        const int x = cell->MapCoords & 0xFFFF;
        const int y = static_cast<uint32_t>(cell->MapCoords) >> 16;
        bool onRim = false;
        for (int d = 0; d < 4 && !onRim; ++d)
        {
            const int16_t nx = static_cast<int16_t>(x + kDX[d]);
            const int16_t ny = static_cast<int16_t>(y + kDY[d]);
            if (!CellExists(nx, ny))
                continue;
            if (CellAt(nx, ny)->Passability == PassabilityType_OutsideMap)
                onRim = true;
        }
        if (!onRim)
            continue;
        const int idx = x + side * y;
        if (sea[idx])
            continue;
        sea[idx] = 1;
        queue.push_back(idx);
    }

    for (size_t head = 0; head < queue.size(); ++head)
    {
        const int idx = queue[head];
        const int x = idx % side;
        const int y = idx / side;
        for (int d = 0; d < 4; ++d)
        {
            const int16_t nx = static_cast<int16_t>(x + kDX[d]);
            const int16_t ny = static_cast<int16_t>(y + kDY[d]);
            if (!CellExists(nx, ny))
                continue;
            const int nidx = nx + side * ny;
            if (sea[nidx] || CellAt(nx, ny)->Passability != PassabilityType_Water)
                continue;
            sea[nidx] = 1;
            queue.push_back(nidx);
        }
    }
    const int seaCells = static_cast<int>(queue.size());

    // When no outer sea is found (extreme case: not a drop of water on the map) return an empty
    // table and disable the coastal constraint for this run. An empty table would judge every
    // candidate as "cannot reach the sea" and reject them all, not even the far-spread
    // fallback would run.
    if (seaCells == 0)
    {
        DiagLog("SP-COAST seaCells=0 - coastal constraint skipped this round");
        return std::vector<int>();
    }

    // ---- 2. land step BFS: seeds = walkable land cells touching the outer sea --------
    queue.clear();
    const auto walkableLand = [](const MapCell* c) -> bool
    {
        return c != nullptr
            && (c->Passability == PassabilityType_Passable
                || c->Passability == PassabilityType_Beach);
    };

    CellIterator seedIt;
    seedIt.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (MapCell* cell = seedIt.Next())
    {
        const int x = cell->MapCoords & 0xFFFF;
        const int y = static_cast<uint32_t>(cell->MapCoords) >> 16;
        if (!walkableLand(cell))
            continue;
        for (int d = 0; d < 4; ++d)
        {
            const int16_t nx = static_cast<int16_t>(x + kDX[d]);
            const int16_t ny = static_cast<int16_t>(y + kDY[d]);
            if (!CellExists(nx, ny) || !sea[nx + side * ny])
                continue;
            const int idx = x + side * y;
            if (distance[idx] >= 0)
                break;
            distance[idx] = 1;
            queue.push_back(idx);
            break;
        }
    }

    for (size_t head = 0; head < queue.size(); ++head)
    {
        const int idx = queue[head];
        const int x = idx % side;
        const int y = idx / side;
        const MapCell* a = CellAt(x, y);
        for (int d = 0; d < 4; ++d)
        {
            const int16_t nx = static_cast<int16_t>(x + kDX[d]);
            const int16_t ny = static_cast<int16_t>(y + kDY[d]);
            if (!CellExists(nx, ny))
                continue;
            const MapCell* b = CellAt(nx, ny);
            if (!walkableLand(b))
                continue;
            const int diff = b->Level - a->Level;
            if (diff != 0
                && !((diff == 1 || diff == -1)
                     && (a->SlopeIndex != 0 || b->SlopeIndex != 0)))
                continue;
            const int nidx = nx + side * ny;
            if (distance[nidx] >= 0)
                continue;
            distance[nidx] = distance[idx] + 1;
            queue.push_back(nidx);
        }
    }

    DiagLog("SP-COAST seaCells=%d walkable=%zu",
            seaCells, queue.size());
    return distance;
}

// ---------------------------------------------------------------------------
// RelocateStartingPointsLandConnected [port-only]
//
    // The old EnsureStartingPointsConnected forced every start point onto one "same-elevation
    // orthogonally connected plane": a point below a cliff and one above it did not count as
    // connected even with a ramp carved between them.
    // This function uses the real land-route criterion instead:
//
    //   two orthogonally adjacent cells A and B are walk-connected iff
    //     1. both are walkable land: Passability is Passable or Beach (water / impassable /
    //        out of bounds never is - measured, the cliff wall tiles (CliffSet 49..88) are all
    //        Impassable/OutsideMap after RecalculateCellAttributes, so walls block the flood
    //        naturally and only the ramp tiles let it through);
    //     2. equal Level -> directly connected;
    //     3. Levels differing by exactly 1 -> one of the two must have SlopeIndex != 0, a real
    //        slope. Ramp carving writes level n-1 with a non-zero SlopeIndex per band
    //        (RampBuilder: ownerLevel-n-1), and the +-1 micro-slopes of the hill stage are the
    //        same; a one-step vertical wall without a ramp tile still counts as broken;
    //     4. Levels differing by 2 or more -> not connected (no single-cell slope spans that).
//
    // This matches the neighbour test of vanilla's movement-zone flood sub_56CB90 (|level diff|
    // < 2 and the same walkable class), plus the extra "crossing a level needs a ramp tile"
    // rule that strictly excludes wall-only steps. Only orthogonal contacts count; diagonal
    // touches are not connections (same criterion as the start-point enclosure).
//
    // Once a land block is chosen, spread players points over its candidates that are "passable
    // + flat itself (SlopeIndex=0) + 6x6 equal-height clearance", using the same geometric
    // farthest-pair + greedy rule as the old version, so different start points may sit on
    // terraces of different heights while still being reachable overland via slopes.
// ---------------------------------------------------------------------------
bool RandomMapGenerator::RelocateStartingPointsLandConnected(int players)
{
    const int side = size_.workSide;
    static const int16_t kDX[4] = { 0, 1, 0, -1 };
    static const int16_t kDY[4] = { -1, 0, 1, 0 };

    const auto walkableLand = [](const MapCell* c) -> bool
    {
        return c != nullptr
            && (c->Passability == PassabilityType_Passable
                || c->Passability == PassabilityType_Beach);
    };

    // Tests whether the orthogonal step (px,py)->(nx,ny) is one and the same land route (the four rules above).
    const auto landEdge = [&](const MapCell* a, int nx, int ny) -> bool
    {
        if (nx < 0 || ny < 0 || nx >= side || ny >= side)
            return false;
        if (!CellExists(static_cast<int16_t>(nx), static_cast<int16_t>(ny)))
            return false;
        const MapCell* b = CellAt(nx, ny);
        if (!walkableLand(b))
            return false;
        const int d = b->Level - a->Level;
        if (d == 0)
            return true;
        if (d == 1 || d == -1)
            return a->SlopeIndex != 0 || b->SlopeIndex != 0;
        return false;
    };

    // ---- land-route connected components (4-way flood) ---------------------------------
    std::vector<int> compOf(static_cast<size_t>(side) * side, -1);
    std::vector<std::vector<CellStruct> > compCells;
    const bool useActualSurface = config_.landType == RmLandType::Inland
        || config_.landType == RmLandType::Mountainous;
    const auto surface = useActualSurface ? CaptureTerrainConnections() : MapGenConnections::Snapshot{};
    const auto occupied = useActualSurface ? OccupiedLandCells(surface) : std::set<MapGenConnections::XY>{};
    for (int sy = 0; sy < side; ++sy)
    {
        for (int sx = 0; sx < side; ++sx)
        {
            const int seedIdx = sx + side * sy;
            if (compOf[seedIdx] != -1)
                continue;
            if (!CellExists(static_cast<int16_t>(sx), static_cast<int16_t>(sy)))
                continue;
            const MapCell* seed = CellAt(sx, sy);
            if (!walkableLand(seed))
                continue;

            const int cid = static_cast<int>(compCells.size());
            if (useActualSurface)
            {
                const auto reachable = MapGenConnections::LandRouteParents(surface, {sx, sy}, occupied);
                if (reachable.empty())
                {
                    compOf[seedIdx] = -2;
                    continue;
                }
                compCells.emplace_back();
                auto& cells = compCells.back();
                cells.reserve(reachable.size());
                for (const auto& entry : reachable)
                {
                    const auto& at = entry.first;
                    compOf[at.first + side * at.second] = cid;
                    cells.push_back({static_cast<int16_t>(at.first), static_cast<int16_t>(at.second)});
                }
                continue;
            }
            compCells.emplace_back();
            std::vector<int> st;
            st.push_back(seedIdx);
            compOf[seedIdx] = cid;
            while (!st.empty())
            {
                const int idx = st.back();
                st.pop_back();
                const int px = idx % side;
                const int py = idx / side;
                compCells[cid].push_back(
                    CellStruct{ static_cast<int16_t>(px), static_cast<int16_t>(py) });
                const MapCell* cur = CellAt(px, py);
                for (int dir = 0; dir < 4; ++dir)
                {
                    const int nx = px + kDX[dir];
                    const int ny = py + kDY[dir];
                    if (nx < 0 || ny < 0 || nx >= side || ny >= side)
                        continue;
                    const int ni = nx + side * ny;
                    if (compOf[ni] != -1)
                        continue;
                    if (landEdge(cur, nx, ny))
                    {
                        compOf[ni] = cid;
                        st.push_back(ni);
                    }
                }
            }
        }
    }

    if (compCells.empty())
        return false;

    // ---- pick a land block: if all original points are in it, lock it; else take the largest --
    int target = -1;
    int originComp = -1;
    bool allSame = true;
    for (size_t i = 0; i < startingPoints_.size(); ++i)
    {
        const CellStruct c = startingPoints_[i].coords;
        const int cid = CellExists(c.X, c.Y) ? compOf[c.X + side * c.Y] : -1;
        if (cid < 0) { allSame = false; break; }
        if (originComp < 0) originComp = cid;
        else if (cid != originComp) allSame = false;
    }
    if (allSame && originComp >= 0)
        target = originComp;
    else
        for (size_t i = 0; i < compCells.size(); ++i)
            if (target < 0 || compCells[i].size() > compCells[target].size())
                target = static_cast<int>(i);

    const std::vector<CellStruct>& land = compCells[target];

    // elevation span of the block (for the log: how many terraces this block strings together)
    int loLevel = 1000, hiLevel = -1000;
    for (size_t i = 0; i < land.size(); ++i)
    {
        const int lv = CellAt(land[i].X, land[i].Y)->Level;
        if (lv < loLevel) loLevel = lv;
        if (lv > hiLevel) hiLevel = lv;
    }
    DiagLog("SP-LAND components=%zu target=%d cells=%d levelSpan=%d..%d originsSame=%s",
            compCells.size(), target, static_cast<int>(land.size()),
            loLevel, hiLevel, allSame ? "YES" : "NO");

    // ---- enumerate every placeable cell in the block: passable, flat itself, 6x6 equal-height
    //      clearance, inside the visible area ----
    // Plus a "cliff buffer": the 6x6 clearance only guarantees the MCV a flat patch at the same
    // height, the point can still sit right at a cliff edge (measured rmg_20261003_185613 pt3:
    // the anchor itself is flat, but 3 cells north is an L3 slope and the east side touches an
    // L8 cliff-top plateau). So also require no slope (SlopeIndex != 0), no impassable cell
    // (cliff wall) and no plateau with a height difference >= 2 within kCliffClear cells of the
    // anchor, leaving a ring of flat ground between the start point and the cliff.
    const int kCliffClear = 4;
    const int visX = kVisibleOffsetX + 4;
    const int visY = kVisibleOffsetY + 4;
    const int visW = size_.width - 8;
    const int visH = size_.height - 8;
    // Hard constraint for large islands: the start point must reach the sea overland within
    // kCoastalSteps steps (inland lakes / rivers do not count). Sea maps (archipelago / team
    // continent) and inland / mountainous do not add it.
    const bool needCoastal = (config_.landType == RmLandType::Continent);
    std::vector<int> coastalDist;
    if (needCoastal)
        coastalDist = BuildCoastalDistance();
    std::vector<CellStruct> candidates;
    candidates.reserve(land.size());
    for (size_t i = 0; i < land.size(); ++i)
    {
        const CellStruct picked = land[i];
        const MapCell* c = CellAt(picked.X, picked.Y);
    // The anchor must be purely passable (Beach is only a road surface - no MCV) and flat itself.
        if (c->Passability != PassabilityType_Passable || c->SlopeIndex != 0)
            continue;
    // 6x6 equal-height clearance: deploying the MCV needs a flat patch at the anchor's elevation;
    // slopes / cliffs may only stay outside that patch (connectivity comes from the flood, so
    // the player can still walk to another terrace over a ramp).
        if (!TileRectLevelClear(picked.X - kStartClearOuter, picked.Y - kStartClearOuter,
                                kStartClearSize, kStartClearSize, false))
            continue;
        // Region assembly can put a bridge repair hut on an otherwise flat tile.
        // Select the entire deployment footprint against the same occupancy as the audit.
        if (useActualSurface && !HasClearStartingFootprint(surface, occupied, picked))
            continue;
        if (!IsWithinUsableRect(picked, true, visX, visY, visW, visH))
            continue;

    // Cliff buffer ring: no ramp tile / impassable cliff wall / height difference >= 2 inside it.
        if (!IsCliffClearAround(picked, kCliffClear))
            continue;

    // Hard coastal constraint: cannot reach the sea (-1) or farther than kCoastalSteps -> reject
    // the point and pick another. An empty coastalDist means no outer sea was enclosed this run
    // (the constraint is disabled) and nothing is filtered.
        if (needCoastal && !coastalDist.empty())
        {
            const int steps = coastalDist[static_cast<size_t>(picked.X)
                                         + static_cast<size_t>(side) * picked.Y];
            if (steps < 1 || steps > kCoastalSteps)
                continue;
        }

        candidates.push_back(picked);
    }
    if (static_cast<int>(candidates.size()) < players)
    {
        DiagLog("SP-LAND component cells=%d only %d flat clear spots for %d players - fallback to same-level plane",
                static_cast<int>(land.size()),
                static_cast<int>(candidates.size()), players);
        return false;
    }

    // ---- geometric farthest pair + greedy farthest spread (same algorithm as the old version, candidates span several elevations) --
    std::vector<CellStruct> picks;
    int bi = -1, bj = -1;
    double bd = -1.0;
    for (int i = 0; i + 1 < static_cast<int>(candidates.size()); ++i)
        for (int j = i + 1; j < static_cast<int>(candidates.size()); ++j)
        {
            const int dx = candidates[i].X - candidates[j].X;
            const int dy = candidates[i].Y - candidates[j].Y;
            const double d = std::sqrt(static_cast<double>(dx * dx + dy * dy));
            if (d > bd) { bd = d; bi = i; bj = j; }
        }
    if (bi >= 0)
    {
        picks.push_back(candidates[bi]);
        picks.push_back(candidates[bj]);
    }
    while (static_cast<int>(picks.size()) < players)
    {
        int ci = -1;
        double bestMin = -1.0;
        for (size_t i = 0; i < candidates.size(); ++i)
        {
            double mn = 1e18;
            for (size_t j = 0; j < picks.size(); ++j)
            {
                const int dx = candidates[i].X - picks[j].X;
                const int dy = candidates[i].Y - picks[j].Y;
                const double d = std::sqrt(static_cast<double>(dx * dx + dy * dy));
                if (d < mn) mn = d;
            }
            if (mn > bestMin) { bestMin = mn; ci = static_cast<int>(i); }
        }
        if (ci < 0) break;
        picks.push_back(candidates[ci]);
    }
    if (static_cast<int>(picks.size()) < players)
    {
        DiagLog("SP-LAND could only spread %d/%d - fallback to same-level plane",
                static_cast<int>(picks.size()), players);
        return false;
    }

    // ---- clear the old points, write the new ones (waypoint indices 0..players-1 contiguous) --
    for (size_t i = 0; i < startingPoints_.size(); ++i)
    {
        MapCell* old = CellAt(startingPoints_[i].coords.X,
                              startingPoints_[i].coords.Y);
        if (old)
            old->CellFlags &= ~4;
    }
    startingPoints_.clear();
    if (waypoints_.size() < 702)
        waypoints_.resize(702, CellStruct{ 0, 0 });
    for (int i = 0; i < players; ++i)
    {
        const CellStruct c = picks[static_cast<size_t>(i)];
        waypoints_[static_cast<size_t>(i)] = c;
        CellAt(c.X, c.Y)->CellFlags |= 4;
        startingPoints_.push_back(StartingPointRecord(i, c));
    }
    startingPointCount_ = players;

    DiagLog("SP-LAND relocated %d points across one landmass cells=%d levels=%d..%d",
            players, static_cast<int>(land.size()), loLevel, hiLevel);
    for (int i = 0; i < players; ++i)
        DiagLog("SP-LAND pt%d=(%d,%d) L%d", i, picks[i].X, picks[i].Y,
                CellAt(picks[i].X, picks[i].Y)->Level);
    return true;
}

// ---------------------------------------------------------------------------
    // Team continent (RmLandType::TeamContinent) only: split the start points between two islands.
//
    // This type differs from every other terrain: it does **not require land connectivity**
    // ("all start points reachable overland" is only the rule for inland / mountainous / large
    // islands) and does not require one elevation plane. Only two rules:
    //   1. spread the start points evenly over the two largest land masses (8 players -> 4 per
    //      island; odd numbers give the first island one more);
    //   2. keep the large-island "near the sea" hard constraint: reach the outer sea overland
    //      within kCoastalSteps steps.
    // Inside an island the "geometric farthest pair + greedy farthest" rule still spreads the
    // points - that is a global preference, not a connectivity rule.
//
    // Both islands are found with the very same land criterion and 4-way flood as land
    // connectivity (passable / beach, equal height direct, difference 1 needs a real slope);
    // take the two with the most cells, order them by bounding box "top first, then left", and
    // give the first island the first batch of players (the lower indices). If any step cannot
    // be completed (island too small, no coastal flat ground) return false and let the caller
    // fall back to the old logic.
// ---------------------------------------------------------------------------
bool RandomMapGenerator::RelocateStartingPointsTwoIslands(int players)
{
    const int side = size_.workSide;
    static const int16_t kDX[4] = { 0, 1, 0, -1 };
    static const int16_t kDY[4] = { -1, 0, 1, 0 };

    const auto walkableLand = [](const MapCell* c) -> bool
    {
        return c != nullptr
            && (c->Passability == PassabilityType_Passable
                || c->Passability == PassabilityType_Beach);
    };

    // Whether the orthogonal neighbour belongs to the same land route (same criterion as the land-connectivity version).
    const auto landEdge = [&](const MapCell* a, int nx, int ny) -> bool
    {
        if (nx < 0 || ny < 0 || nx >= side || ny >= side)
            return false;
        if (!CellExists(static_cast<int16_t>(nx), static_cast<int16_t>(ny)))
            return false;
        const MapCell* b = CellAt(nx, ny);
        if (!walkableLand(b))
            return false;
        const int d = b->Level - a->Level;
        if (d == 0)
            return true;
        if (d == 1 || d == -1)
            return a->SlopeIndex != 0 || b->SlopeIndex != 0;
        return false;
    };

    // ---- 4-way flood of land blocks ----------------------------------------------
    std::vector<int> compOf(static_cast<size_t>(side) * side, -1);
    std::vector<std::vector<CellStruct> > compCells;
    for (int sy = 0; sy < side; ++sy)
    {
        for (int sx = 0; sx < side; ++sx)
        {
            const int seedIdx = sx + side * sy;
            if (compOf[seedIdx] != -1)
                continue;
            if (!CellExists(static_cast<int16_t>(sx), static_cast<int16_t>(sy)))
                continue;
            const MapCell* seed = CellAt(sx, sy);
            if (!walkableLand(seed))
                continue;

            const int cid = static_cast<int>(compCells.size());
            compCells.push_back(std::vector<CellStruct>());
            std::vector<int> st;
            st.push_back(seedIdx);
            compOf[seedIdx] = cid;
            while (!st.empty())
            {
                const int idx = st.back();
                st.pop_back();
                const int px = idx % side;
                const int py = idx / side;
                compCells[cid].push_back(
                    CellStruct{ static_cast<int16_t>(px), static_cast<int16_t>(py) });
                const MapCell* cur = CellAt(px, py);
                for (int dir = 0; dir < 4; ++dir)
                {
                    const int nx = px + kDX[dir];
                    const int ny = py + kDY[dir];
                    if (nx < 0 || ny < 0 || nx >= side || ny >= side)
                        continue;
                    const int ni = nx + side * ny;
                    if (compOf[ni] != -1)
                        continue;
                    if (landEdge(cur, nx, ny))
                    {
                        compOf[ni] = cid;
                        st.push_back(ni);
                    }
                }
            }
        }
    }

    if (compCells.size() < 2)
    {
        DiagLog("SP-TEAM only %d landmass(es) - fallback",
                static_cast<int>(compCells.size()));
        return false;
    }

    // ---- take the two largest land blocks ----------------------------------------
    int isl[2] = { -1, -1 };
    for (size_t i = 0; i < compCells.size(); ++i)
    {
        const int cellCount = static_cast<int>(compCells[i].size());
        if (isl[0] < 0
            || cellCount > static_cast<int>(compCells[isl[0]].size()))
        {
            isl[1] = isl[0];
            isl[0] = static_cast<int>(i);
        }
        else if (isl[1] < 0
                 || cellCount > static_cast<int>(compCells[isl[1]].size()))
        {
            isl[1] = static_cast<int>(i);
        }
    }
    if (isl[1] < 0)
    {
        DiagLog("SP-TEAM cannot find two landmasses - fallback");
        return false;
    }

    // Top-left corner of the bounding box (orders the two islands: top first, then left).
    const auto boxMin = [&](int id) -> CellStruct
    {
        int minX = 0x7FFFFFFF;
        int minY = 0x7FFFFFFF;
        const std::vector<CellStruct>& cells = compCells[static_cast<size_t>(id)];
        for (size_t i = 0; i < cells.size(); ++i)
        {
            if (cells[i].X < minX) minX = cells[i].X;
            if (cells[i].Y < minY) minY = cells[i].Y;
        }
        return CellStruct{ static_cast<int16_t>(minX), static_cast<int16_t>(minY) };
    };
    const CellStruct top0 = boxMin(isl[0]);
    const CellStruct top1 = boxMin(isl[1]);
    if (top1.Y < top0.Y || (top1.Y == top0.Y && top1.X < top0.X))
    {
        const int swap = isl[0];
        isl[0] = isl[1];
        isl[1] = swap;
    }

    const int firstCount = (players + 1) / 2;
    const int secondCount = players - firstCount;

    const int kCliffClear = 4;
    const int visX = kVisibleOffsetX + 4;
    const int visY = kVisibleOffsetY + 4;
    const int visW = size_.width - 8;
    const int visH = size_.height - 8;

    // Coastal distance table (shared with large islands; empty = no outer sea this run, the constraint is disabled).
    std::vector<int> coastalDist = BuildCoastalDistance();

    // Pick count points inside one island: anchor purely passable, flat itself, 6x6 equal-height
    // clearance, inside the visible area, far enough from cliffs and near the sea; then spread
    // them with the geometric farthest pair + greedy farthest rule. A point is only compared
    // with the points already chosen on this island, so it never crosses to the other one.
    const auto spreadOnIsland =
        [&](const std::vector<CellStruct>& island, int count,
            std::vector<CellStruct>& out) -> bool
    {
        std::vector<CellStruct> candidates;
        candidates.reserve(island.size());
        for (size_t i = 0; i < island.size(); ++i)
        {
            const CellStruct picked = island[i];
            const MapCell* c = CellAt(picked.X, picked.Y);
            if (c->Passability != PassabilityType_Passable || c->SlopeIndex != 0)
                continue;
            if (!TileRectLevelClear(picked.X - 3, picked.Y - 3, 6, 6, false))
                continue;
            if (!IsWithinUsableRect(picked, true, visX, visY, visW, visH))
                continue;
            if (!IsCliffClearAround(picked, kCliffClear))
                continue;
            if (!coastalDist.empty())
            {
                const int steps =
                    coastalDist[static_cast<size_t>(picked.X)
                                + static_cast<size_t>(side) * picked.Y];
                if (steps < 1 || steps > kCoastalSteps)
                    continue;
            }
            candidates.push_back(picked);
        }
        if (static_cast<int>(candidates.size()) < count)
            return false;

        std::vector<CellStruct> local;
        if (count >= 2)
        {
            int bi = -1, bj = -1;
            double bd = -1.0;
            for (int i = 0; i + 1 < static_cast<int>(candidates.size()); ++i)
                for (int j = i + 1; j < static_cast<int>(candidates.size()); ++j)
                {
                    const int dx = candidates[i].X - candidates[j].X;
                    const int dy = candidates[i].Y - candidates[j].Y;
                    const double d =
                        std::sqrt(static_cast<double>(dx * dx + dy * dy));
                    if (d > bd) { bd = d; bi = i; bj = j; }
                }
            local.push_back(candidates[bi]);
            local.push_back(candidates[bj]);
        }
        else
        {
            local.push_back(candidates[0]);
        }
        while (static_cast<int>(local.size()) < count)
        {
            int ci = -1;
            double bestMin = -1.0;
            for (size_t i = 0; i < candidates.size(); ++i)
            {
                double mn = 1e18;
                for (size_t j = 0; j < local.size(); ++j)
                {
                    const int dx = candidates[i].X - local[j].X;
                    const int dy = candidates[i].Y - local[j].Y;
                    const double d =
                        std::sqrt(static_cast<double>(dx * dx + dy * dy));
                    if (d < mn) mn = d;
                }
                if (mn > bestMin) { bestMin = mn; ci = static_cast<int>(i); }
            }
            if (ci < 0)
                break;
            local.push_back(candidates[ci]);
        }
        if (static_cast<int>(local.size()) < count)
            return false;

        out.insert(out.end(), local.begin(), local.end());
        return true;
    };

    std::vector<CellStruct> picks;
    if (!spreadOnIsland(compCells[static_cast<size_t>(isl[0])], firstCount, picks)
        || !spreadOnIsland(compCells[static_cast<size_t>(isl[1])], secondCount,
                           picks))
    {
        DiagLog("SP-TEAM islands cells=%d/%d cannot host %d+%d players - fallback",
                static_cast<int>(compCells[isl[0]].size()),
                static_cast<int>(compCells[isl[1]].size()),
                firstCount, secondCount);
        return false;
    }

    // ---- clear the old points, write the new ones (waypoint indices 0..players-1 contiguous) --
    for (size_t i = 0; i < startingPoints_.size(); ++i)
    {
        MapCell* old = CellAt(startingPoints_[i].coords.X,
                              startingPoints_[i].coords.Y);
        if (old)
            old->CellFlags &= ~4;
    }
    startingPoints_.clear();
    if (waypoints_.size() < 702)
        waypoints_.resize(702, CellStruct{ 0, 0 });
    for (int i = 0; i < players; ++i)
    {
        const CellStruct c = picks[static_cast<size_t>(i)];
        waypoints_[static_cast<size_t>(i)] = c;
        CellAt(c.X, c.Y)->CellFlags |= 4;
        startingPoints_.push_back(StartingPointRecord(i, c));
    }
    startingPointCount_ = players;

    DiagLog("SP-TEAM split %d points over two landmasses (%d+%d) cells=%d/%d",
            players, firstCount, secondCount,
            static_cast<int>(compCells[isl[0]].size()),
            static_cast<int>(compCells[isl[1]].size()));
    for (int i = 0; i < players; ++i)
        DiagLog("SP-TEAM pt%d=(%d,%d) island=%d", i, picks[i].X, picks[i].Y,
                (i < firstCount ? 0 : 1));
    return true;
}

// ---------------------------------------------------------------------------
// RelocateStartingPointsOneIslandEach [port-only]
//
    // Archipelago (RmLandType::Archipelago) only: one start point per island.
//
    //   * Land is flooded with the land criterion into islands, 4-way; take the largest
    //     min(players, island count) blocks by cell count and place **exactly one** start point
    //     on each; islands beyond the player count are ignored.
    //   * No land-connectivity requirement, no equal-elevation plane, **no coastal requirement**.
    //   * The anchor follows the shared criterion (passable + flat itself + 6x6 equal-height
    //     clearance + inside the visible area + 4 cells from a cliff); when an island has no
    //     such cell, relax step by step to "passable + flat + visible area" and then to
    //     "passable", so every island gets a point if at all possible.
    //   * Fewer islands than players cannot be satisfied: return false so the caller falls back
    //     to the old logic.
// ---------------------------------------------------------------------------
bool RandomMapGenerator::RelocateStartingPointsOneIslandEach(int players)
{
    const int side = size_.workSide;
    static const int16_t kDX[4] = { 0, 1, 0, -1 };
    static const int16_t kDY[4] = { -1, 0, 1, 0 };

    const auto walkableLand = [](const MapCell* c) -> bool
    {
        return c != nullptr
            && (c->Passability == PassabilityType_Passable
                || c->Passability == PassabilityType_Beach);
    };

    // Whether the orthogonal neighbour belongs to the same land route (same criterion as the land-connectivity version).
    const auto landEdge = [&](const MapCell* a, int nx, int ny) -> bool
    {
        if (nx < 0 || ny < 0 || nx >= side || ny >= side)
            return false;
        if (!CellExists(static_cast<int16_t>(nx), static_cast<int16_t>(ny)))
            return false;
        const MapCell* b = CellAt(nx, ny);
        if (!walkableLand(b))
            return false;
        const int d = b->Level - a->Level;
        if (d == 0)
            return true;
        if (d == 1 || d == -1)
            return a->SlopeIndex != 0 || b->SlopeIndex != 0;
        return false;
    };

    // ---- 4-way flood of land blocks ----------------------------------------------
    std::vector<int> compOf(static_cast<size_t>(side) * side, -1);
    std::vector<std::vector<CellStruct> > compCells;
    for (int sy = 0; sy < side; ++sy)
    {
        for (int sx = 0; sx < side; ++sx)
        {
            const int seedIdx = sx + side * sy;
            if (compOf[seedIdx] != -1)
                continue;
            if (!CellExists(static_cast<int16_t>(sx), static_cast<int16_t>(sy)))
                continue;
            const MapCell* seed = CellAt(sx, sy);
            if (!walkableLand(seed))
                continue;

            const int cid = static_cast<int>(compCells.size());
            compCells.push_back(std::vector<CellStruct>());
            std::vector<int> st;
            st.push_back(seedIdx);
            compOf[seedIdx] = cid;
            while (!st.empty())
            {
                const int idx = st.back();
                st.pop_back();
                const int px = idx % side;
                const int py = idx / side;
                compCells[cid].push_back(
                    CellStruct{ static_cast<int16_t>(px), static_cast<int16_t>(py) });
                const MapCell* cur = CellAt(px, py);
                for (int dir = 0; dir < 4; ++dir)
                {
                    const int nx = px + kDX[dir];
                    const int ny = py + kDY[dir];
                    if (nx < 0 || ny < 0 || nx >= side || ny >= side)
                        continue;
                    const int ni = nx + side * ny;
                    if (compOf[ni] != -1)
                        continue;
                    if (landEdge(cur, nx, ny))
                    {
                        compOf[ni] = cid;
                        st.push_back(ni);
                    }
                }
            }
        }
    }

    if (static_cast<int>(compCells.size()) < players)
    {
        DiagLog("SP-ARCH only %d landmass(es) < %d players - fallback",
                static_cast<int>(compCells.size()), players);
        return false;
    }

    // ---- pick the first players islands, largest cell count first -----------------
    std::vector<char> used(compCells.size(), 0);
    std::vector<int> order;
    order.reserve(static_cast<size_t>(players));
    for (int k = 0; k < players; ++k)
    {
        int best = -1;
        for (size_t i = 0; i < compCells.size(); ++i)
        {
            if (used[i])
                continue;
            if (best < 0
                || compCells[i].size() > compCells[static_cast<size_t>(best)].size())
            {
                best = static_cast<int>(i);
            }
        }
        used[static_cast<size_t>(best)] = 1;
        order.push_back(best);
    }

    const int kCliffClear = 4;
    const int visX = kVisibleOffsetX + 4;
    const int visY = kVisibleOffsetY + 4;
    const int visW = size_.width - 8;
    const int visH = size_.height - 8;

    const auto commonAnchor = [&](CellStruct picked) -> bool
    {
        const MapCell* c = CellAt(picked.X, picked.Y);
        return c->Passability == PassabilityType_Passable
            && c->SlopeIndex == 0
            && TileRectLevelClear(picked.X - 3, picked.Y - 3, 6, 6, false)
            && IsWithinUsableRect(picked, true, visX, visY, visW, visH)
            && IsCliffClearAround(picked, kCliffClear);
    };

    // ---- exactly one point per island --------------------------------------------
    std::vector<CellStruct> picks;
    picks.reserve(static_cast<size_t>(players));
    for (int k = 0; k < players; ++k)
    {
        const std::vector<CellStruct>& island =
            compCells[static_cast<size_t>(order[static_cast<size_t>(k)])];

        CellStruct chosen = island[0];
        bool found = false;

        for (size_t i = 0; i < island.size() && !found; ++i)
        {
            if (commonAnchor(island[i]))
            {
                chosen = island[i];
                found = true;
            }
        }
        for (size_t i = 0; i < island.size() && !found; ++i)
        {
    // Relax one step: passable + flat itself + inside the visible area.
            const MapCell* c = CellAt(island[i].X, island[i].Y);
            if (c->Passability == PassabilityType_Passable && c->SlopeIndex == 0
                && IsWithinUsableRect(island[i], true, visX, visY, visW, visH))
            {
                chosen = island[i];
                found = true;
            }
        }
        for (size_t i = 0; i < island.size() && !found; ++i)
        {
    // Relax once more: any land cell a unit can stand on.
            const MapCell* c = CellAt(island[i].X, island[i].Y);
            if (c->Passability == PassabilityType_Passable)
            {
                chosen = island[i];
                found = true;
            }
        }
        if (!found)
        {
            DiagLog("SP-ARCH island %d cells=%d has no anchor - fallback",
                    order[static_cast<size_t>(k)],
                    static_cast<int>(island.size()));
            return false;
        }
        picks.push_back(chosen);
    }

    // ---- clear the old points, write the new ones (waypoint indices 0..players-1 contiguous) --
    for (size_t i = 0; i < startingPoints_.size(); ++i)
    {
        MapCell* old = CellAt(startingPoints_[i].coords.X,
                              startingPoints_[i].coords.Y);
        if (old)
            old->CellFlags &= ~4;
    }
    startingPoints_.clear();
    if (waypoints_.size() < 702)
        waypoints_.resize(702, CellStruct{ 0, 0 });
    for (int i = 0; i < players; ++i)
    {
        const CellStruct c = picks[static_cast<size_t>(i)];
        waypoints_[static_cast<size_t>(i)] = c;
        CellAt(c.X, c.Y)->CellFlags |= 4;
        startingPoints_.push_back(StartingPointRecord(i, c));
    }
    startingPointCount_ = players;

    DiagLog("SP-ARCH one point per island: %d points over %d landmasses",
            players, static_cast<int>(compCells.size()));
    for (int i = 0; i < players; ++i)
        DiagLog("SP-ARCH pt%d=(%d,%d) island=%d", i, picks[i].X, picks[i].Y,
                order[static_cast<size_t>(i)]);
    return true;
}

    // Connectivity correction inside the start-point stage: gather every start point onto the largest same-height walkable plane.
void RandomMapGenerator::EnsureStartingPointsConnected()
{
    const int players = config_.playerCount;
    if (players <= 1 || static_cast<int>(startingPoints_.size()) <= 1)
    return;   // 0 or 1 points cannot be interconnected

    // [port-only] Archipelago has its own path: one point per island - take the largest
    // min(players, island count) land islands and put one point on each. No coastal requirement,
    // no land-connectivity / equal-plane requirement. Falls back on failure.
    const int landType = static_cast<int>(config_.landType);
    if (landType == static_cast<int>(RmLandType::Archipelago)
        && RelocateStartingPointsOneIslandEach(players))
    {
        return;
    }

    // [port-only] Team continent has its own path: split the start points evenly over the two
    // largest land masses, **no land-connectivity requirement** ("reachable overland" is only
    // the rule for inland / mountainous / large islands) and no equal-elevation plane; only the
    // coastal constraint shared with large islands stays. Falls back to the old logic on failure.
    if (landType == static_cast<int>(RmLandType::TeamContinent)
        && RelocateStartingPointsTwoIslands(players))
    {
        return;
    }

    // [port-only] Three land types (large island / inland / mountainous): start points need not
    // share one elevation plane, they only have to be connected overland through real slopes
    // (one may be above a cliff and one below). Archipelago keeps the old "one same-height
    // plane" mechanism unchanged. The new path falls back to the old logic on failure (very
    // unlikely: one land block simply cannot hold a 6x6 flat patch for every player), so it is
    // never worse than the old one.
    if ((landType == static_cast<int>(RmLandType::Continent)
         || landType == static_cast<int>(RmLandType::Inland)
         || landType == static_cast<int>(RmLandType::Mountainous))
        && RelocateStartingPointsLandConnected(players))
    {
        return;
    }

    const int side = size_.workSide;
    static const int16_t kDX[4] = { 0, 1, 0, -1 };
    static const int16_t kDY[4] = { -1, 0, 1, 0 };

    // ---- same-height orthogonal connected components -----------------------------
    std::vector<int> blockOf(static_cast<size_t>(side) * side, -1);
    std::vector<std::vector<CellStruct> > blockCells;
    for (int sy = 0; sy < side; ++sy)
    {
        for (int sx = 0; sx < side; ++sx)
        {
            const int seedIdx = sx + side * sy;
            if (blockOf[seedIdx] != -1)
                continue;
            if (!CellExists(static_cast<int16_t>(sx), static_cast<int16_t>(sy)))
                continue;
            const MapCell* seed = CellAt(sx, sy);
            if (seed->Passability != PassabilityType_Passable)
                continue;

            const int level = seed->Level;
            const int bid = static_cast<int>(blockCells.size());
            blockCells.push_back(std::vector<CellStruct>());
            std::vector<int> st;
            st.push_back(seedIdx);
            blockOf[seedIdx] = bid;
            while (!st.empty())
            {
                const int idx = st.back();
                st.pop_back();
                const int px = idx % side;
                const int py = idx / side;
                blockCells[bid].push_back(
                    CellStruct{ static_cast<int16_t>(px), static_cast<int16_t>(py) });
                for (int d = 0; d < 4; ++d)
                {
                    const int nx = px + kDX[d];
                    const int ny = py + kDY[d];
                    if (nx < 0 || ny < 0 || nx >= side || ny >= side)
                        continue;
                    const int ni = nx + side * ny;
                    if (blockOf[ni] != -1)
                        continue;
                    if (!CellExists(static_cast<int16_t>(nx), static_cast<int16_t>(ny)))
                        continue;
                    const MapCell* nc = CellAt(nx, ny);
                    if (nc->Passability != PassabilityType_Passable
                        || nc->Level != level)
                        continue;
                    blockOf[ni] = bid;
                    st.push_back(ni);
                }
            }
        }
    }

    // ---- record whether the original points are already connected (log only); reselect either way to spread them further --
    int commonBlock = -1;
    bool allSame = true;
    for (size_t i = 0; i < startingPoints_.size(); ++i)
    {
        const CellStruct c = startingPoints_[i].coords;
        if (!CellExists(c.X, c.Y))
        {
            allSame = false;
            break;
        }
        const int b = blockOf[c.X + side * c.Y];
        if (b < 0)
        {
            allSame = false;
            break;
        }
        if (commonBlock < 0)
            commonBlock = b;
        else if (b != commonBlock)
            allSame = false;
    }
    DiagLog("SP-CONNECT original points connected=%s (block cells=%d) - spreading to maximize distance",
            allSame ? "YES" : "NO",
            (commonBlock >= 0 ? static_cast<int>(blockCells[commonBlock].size()) : 0));

    // ---- choose the connected plane that will hold every player -------------------
    // Prefer the plane the original points already share: pull them as far apart as possible
    // inside it and never move a player to another (even larger) terrace - that would change
    // the spawn terrain and the new plane is not necessarily safe. Only when the original
    // points are spread over different (unconnected) planes fall back to the largest plane that
    // can hold every player.
    int best = -1;
    if (allSame && commonBlock >= 0
        && static_cast<int>(blockCells[commonBlock].size()) >= players)
    {
        best = commonBlock;
    }
    else
    {
        for (size_t b = 0; b < blockCells.size(); ++b)
            if (static_cast<int>(blockCells[b].size()) >= players
                && (best < 0
                    || static_cast<int>(blockCells[b].size())
                       > static_cast<int>(blockCells[best].size())))
                best = static_cast<int>(b);
    }
    if (best < 0)
    {
        DiagLog("SP-CONNECT no single same-level plane holds %d players - leaving points as-is",
                players);
        return;
    }

    const std::vector<CellStruct>& plane = blockCells[best];
    const int planeLevel = CellAt(plane[0].X, plane[0].Y)->Level;

    // ---- enumerate every 6x6 free cell of the plane as a candidate (no random subset) --
    // Connectivity is a hard constraint, so to spread the players as far as possible the
    // geometric extremes have to be picked from every buildable cell of the whole plane, not
    // from a small random sample (that never reaches the two ends of the plane and the points
    // bunch up).
    const int visX = kVisibleOffsetX + 4;
    const int visY = kVisibleOffsetY + 4;
    const int visW = size_.width - 8;
    const int visH = size_.height - 8;
    // The same cliff buffer ring as the land-route version, so falling back to the equal-height plane never puts a point at a cliff edge.
    const int kCliffClear = 4;
    // The hard constraints of large island and team continent apply on the fallback path too: the point must be near the sea.
    const bool needCoastal = (config_.landType == RmLandType::Continent
                              || config_.landType == RmLandType::TeamContinent);
    std::vector<int> coastalDist;
    if (needCoastal)
        coastalDist = BuildCoastalDistance();
    std::vector<CellStruct> candidates;
    const int cellCount = static_cast<int>(plane.size());
    candidates.reserve(static_cast<size_t>(cellCount));
    const bool inland = config_.landType == RmLandType::Inland || config_.landType == RmLandType::Mountainous;
    const auto surface = inland ? CaptureTerrainConnections() : MapGenConnections::Snapshot{};
    const auto occupied = inland ? OccupiedLandCells(surface) : std::set<MapGenConnections::XY>{};
    for (int i = 0; i < cellCount; ++i)
    {
        const CellStruct picked = plane[static_cast<size_t>(i)];
        if (inland && !HasClearStartingFootprint(surface, occupied, picked))
            continue;
        if (!TileRectClear(picked.X - 3, picked.Y - 3, 6, 6, false, false))
            continue;
        if (!IsWithinUsableRect(picked, true, visX, visY, visW, visH))
            continue;
        if (!IsCliffClearAround(picked, kCliffClear))
            continue;
    // Hard coastal constraint (large islands): cannot reach the sea or farther than kCoastalSteps
    // -> reject. An empty coastalDist means no outer sea was enclosed this run (the constraint is
    // disabled) and nothing is filtered.
        if (needCoastal && !coastalDist.empty())
        {
            const int steps = coastalDist[static_cast<size_t>(picked.X)
                                         + static_cast<size_t>(side) * picked.Y];
            if (steps < 1 || steps > kCoastalSteps)
                continue;
        }
        candidates.push_back(picked);
    }
    if (static_cast<int>(candidates.size()) < players)
    {
        DiagLog("SP-CONNECT plane L%d cells=%d only %d clear spots - leaving points as-is",
                planeLevel, cellCount, static_cast<int>(candidates.size()));
        return;
    }

    // ---- spread and pick 'players' points ----------------------------------------
    std::vector<CellStruct> picks;
    int bi = -1, bj = -1;
    double bd = -1.0;
    for (int i = 0; i + 1 < static_cast<int>(candidates.size()); ++i)
        for (int j = i + 1; j < static_cast<int>(candidates.size()); ++j)
        {
            const int dx = candidates[i].X - candidates[j].X;
            const int dy = candidates[i].Y - candidates[j].Y;
            const double d = std::sqrt(static_cast<double>(dx * dx + dy * dy));
            if (d > bd) { bd = d; bi = i; bj = j; }
        }
    if (bi >= 0)
    {
        picks.push_back(candidates[bi]);
        picks.push_back(candidates[bj]);
    }
    while (static_cast<int>(picks.size()) < players)
    {
        int ci = -1;
        double bestMin = -1.0;
        for (size_t i = 0; i < candidates.size(); ++i)
        {
            double mn = 1e18;
            for (size_t j = 0; j < picks.size(); ++j)
            {
                const int dx = candidates[i].X - picks[j].X;
                const int dy = candidates[i].Y - picks[j].Y;
                const double d = std::sqrt(static_cast<double>(dx * dx + dy * dy));
                if (d < mn) mn = d;
            }
            if (mn > bestMin) { bestMin = mn; ci = static_cast<int>(i); }
        }
        if (ci < 0) break;
        picks.push_back(candidates[ci]);
    }
    if (static_cast<int>(picks.size()) < players)
    {
        DiagLog("SP-CONNECT could only spread %d/%d on plane L%d - leaving points as-is",
                static_cast<int>(picks.size()), players, planeLevel);
        return;
    }

    // ---- clear the old points, write the new ones (waypoint indices 0..players-1 contiguous) --
    for (size_t i = 0; i < startingPoints_.size(); ++i)
    {
        MapCell* old = CellAt(startingPoints_[i].coords.X,
                              startingPoints_[i].coords.Y);
        if (old)
            old->CellFlags &= ~4;
    }
    startingPoints_.clear();
    if (waypoints_.size() < 702)
        waypoints_.resize(702, CellStruct{ 0, 0 });
    for (int i = 0; i < players; ++i)
    {
        const CellStruct c = picks[static_cast<size_t>(i)];
        waypoints_[static_cast<size_t>(i)] = c;
        CellAt(c.X, c.Y)->CellFlags |= 4;
        startingPoints_.push_back(StartingPointRecord(i, c));
    }
    startingPointCount_ = players;

    DiagLog("SP-CONNECT relocated %d points onto one same-level plane L%d cells=%d",
            players, planeLevel, cellCount);
    for (int i = 0; i < players; ++i)
        DiagLog("SP-CONNECT pt%d=(%d,%d)", i, picks[i].X, picks[i].Y);
}

// ---------------------------------------------------------------------------
// sub_594420 (0x594420 - 0x59486F) - grow one region out of a seed cell.
//
// Full body in 594420.c (decompile folder). In short:
//
//   region = CreateRegionRecord(seed coords)   // sub_58BF70, id = ABED14++
//   mark   = region->id                       // the id is read back at +0x08
//   work[seed].data[15] = mark                // 0x594498
//   list   = { seed coords }
//   while (list not empty)
//   {
//       cur = list.pop_back()                 // pops the LAST entry -> a DFS
//       work[cur].data[14] = mark             // 0x59454a
//       ++region->cellCount                   // 0x594552
//       region->cells.push(cur coords)        // 0x59458b
//       for (dir = 0 .. 7)                    // Neighbours order, 16-bit adds
//       {
//           n = cur + Neighbours[dir]
//           if (!CellExists(n)) continue;
//           MapCell* nb = CellAt(n);
//           if (nb->Passability != Passable) continue;
//           if (GetMoveError(n, zone) != refErr) continue;
//           if (work[n].data[15] != -1) continue;   // 0x594664
//           work[n].data[15] = mark;                // 0x59466a, on discovery
//           list.push(n);
//       }
//   }
//
// The mark is stamped into data[15] on DISCOVERY and into data[14] on POP, so a
// cell that is already queued is never queued twice. No RNG is consumed.
// ---------------------------------------------------------------------------
void RandomMapGenerator::SeedRegionFromCell(MapCell* seedCell, int movementZone,
                                            int referenceError)
{
    if (seedCell == nullptr || workCells_ == nullptr)
        return;

    static const int16_t kDirX[8] = { 0, 1, 1, 1, 0, -1, -1, -1 };
    static const int16_t kDirY[8] = { -1, -1, 0, 1, 1, 1, 0, -1 };

    const int side = size_.workSide;

    MapRegion* region = CreateRegionRecord(seedCell->MapCoords);   // 0x59442e
    const int mark = region->id;                                   // 0x59444b

    const int seedPacked = seedCell->MapCoords;
    const int16_t seedX = static_cast<int16_t>(seedPacked & 0xFFFF);
    const int16_t seedY = static_cast<int16_t>((uint32_t)seedPacked >> 16);

    workCells_[seedX + side * seedY].data[15] = mark;              // 0x594498

    std::vector<CellStruct> pending;
    pending.push_back(CellStruct{ seedX, seedY });                 // 0x5944e0

    // The connectivity criterion follows the game's own movement components exactly (identical
    // to vanilla sub_594420): 8-neighbourhood, Passable and GetMoveError equal to the reference
    // component. Relaxing the ring only lowers the later region-size thresholds; it never
    // changes the connectivity criterion - otherwise cells the game's units cannot actually
    // walk between would be misjudged as connected.
    while (!pending.empty())
    {
        const CellStruct cur = pending.back();                     // 0x594503
        pending.pop_back();

        workCells_[cur.X + side * cur.Y].data[14] = mark;          // 0x59454a
        ++region->cellCount;                                       // 0x594552
        region->cells.push_back(cur);                              // 0x59458b

        for (int dir = 0; dir < 8; ++dir)                          // 0x594598
        {
            const int16_t nx = static_cast<int16_t>(cur.X + kDirX[dir]);
            const int16_t ny = static_cast<int16_t>(cur.Y + kDirY[dir]);
            if (!CellExists(nx, ny))
                continue;

            MapCell* neighbour = CellAt(nx, ny);
            if (neighbour->Passability != PassabilityType_Passable)
                continue;
            if (GetMoveError(CellStruct{ nx, ny }, movementZone) != referenceError)
                continue;

            WorkCell& nb = workCells_[nx + side * ny];
            if (nb.data[15] != -1)                                 // 0x594664
                continue;

            nb.data[15] = mark;                                    // 0x59466a
            pending.push_back(CellStruct{ nx, ny });               // 0x5946b0
        }
    }
}

// ---------------------------------------------------------------------------
// sub_594870 (0x594870 - 0x594A55) - stamp one region's starting-point cells.
//
// Full body in 594870.c (decompile folder); the helper it calls, sub_594F40,
// chooses WHICH candidates become starting points.
//
//   1. Sample candidates (0x594898 - 0x594a1b). The usable box is the
//      scenario's LocalSize rect inflated by (4, 4, -8, -8). One draw gives
//          do { n2 = F2I64(Random() * 3 * kUnitScale); } while (n2 > 2);
//      and the loop then tries to collect `n2 + 15 * region->startingPoints`
//      candidates - at most 300 tries - where each try draws one index into the
//      region's cell list,
//          do { i = F2I64(Random() * cellCount * kUnitScale); } while (i > n-1);
//      and keeps that cell when both tests pass:
//          TileRectClear(x - 3, y - 3, 6, 6, false, false)     (sub_5A7250)
//          && IsWithinUsableRect(cell, true, the inflated rect) (sub_578640)
//      Two RNG draws per try, and the cell list is never consumed, so one cell
//      can be drawn (and kept) more than once.
//
//   2. Choose the picks (sub_594F40, no RNG - see ChooseStartingPointCells).
//
//   3. Stamp (0x594a5e - 0x594ae0): for i in 0 .. points-1,
//          waypoints_[offset + i] = picks[i]                   (sub_68BF50)
//          the cell at picks[i] -> CellFlags |= 4               (0x594ac1)
//      then drop those `points` entries off the FRONT of the pick list and keep
//      the rest on the region as MapRegion::startPointPicks (the vanilla's
//      region +0x00).
//
// The vanilla also writes the first eight picks into the eight dwords at
// ScenarioClass+0x11C0 (after filling them with dword_ABE300 = 0) - the port
// does not carry that array, see the note in MapGen.h.
//
// Deviation: when region->startingPoints is larger than the pick list the
// vanilla's stamp loop reads past the end of the list. The port stops at the
// end instead of reading heap garbage.
// ---------------------------------------------------------------------------
void RandomMapGenerator::StampStartingPointCells(MapRegion* region, int offset)
{
    if (region == nullptr)
        return;

    const int points = region->startingPoints;      // region +0x20
    const int cellCount = static_cast<int>(region->cells.size());

    // A region always carries at least the cell it was seeded from, so this is
    // only here because the vanilla would spin forever on an empty list.
    if (cellCount == 0)
        return;

    // ---- 1. sample the candidates (0x594898 - 0x594a1b) -------------------
    const int visX = kVisibleOffsetX + 4;
    const int visY = kVisibleOffsetY + 4;
    const int visW = size_.width - 8;
    const int visH = size_.height - 8;

    int n2;
    do
    {
        n2 = F2I64(static_cast<double>(rng_.Next()) * (3.0 * kUnitScale));
    }
    while (n2 > 2);

    const int wanted = n2 + 15 * points;            // 12 * points + 3 * points

    const bool inland = config_.landType == RmLandType::Inland || config_.landType == RmLandType::Mountainous;
    const auto surface = inland ? CaptureTerrainConnections() : MapGenConnections::Snapshot{};
    const auto occupied = inland ? OccupiedLandCells(surface) : std::set<MapGenConnections::XY>{};
    std::vector<CellStruct> candidates;
    int rejectRect = 0;
    int rejectBand = 0;
    for (int attempt = 0; static_cast<int>(candidates.size()) < wanted; ++attempt)
    {
        if (attempt >= 300)                         // 0x594918
            break;

        int index;
        do
        {
            index = F2I64(static_cast<double>(rng_.Next())
                          * static_cast<double>(cellCount) * kUnitScale);
        }
        while (index > cellCount - 1);

        const CellStruct picked = region->cells[static_cast<size_t>(index)];
        if (!TileRectClear(picked.X - 3, picked.Y - 3, 6, 6, false, false)
            || (inland && !HasClearStartingFootprint(surface, occupied, picked)))
        {
            ++rejectRect;
            continue;
        }
        if (!IsWithinUsableRect(picked, true, visX, visY, visW, visH))
        {
            ++rejectBand;
            continue;
        }

        candidates.push_back(picked);               // 0x5949fb
    }
    if (points > 0 && static_cast<int>(candidates.size()) < wanted)
        DiagLog("SP-SAMPLE region=%d tries ran out: rejected by 6x6 TileRectClear=%d, by usable band=%d",
                region->id, rejectRect, rejectBand);

    // ---- 2. choose --------------------------------------------------------
    const std::vector<CellStruct> picks = ChooseStartingPointCells(region,
                                                                   candidates);
    DiagLog("SP-STAMP region=%d points=%d cellCount=%d wanted=%d candidates=%d picks=%d",
            region->id, points, cellCount, wanted,
            static_cast<int>(candidates.size()), static_cast<int>(picks.size()));
    if (picks.empty() && points > 0)
    {
        // The vanilla keeps going here and stamps garbage; with nothing to
        // stamp there is nothing to record either.
        region->startPointPicks = picks;
        return;
    }

    // ---- 3. stamp (0x594a5e - 0x594ac1) -----------------------------------
    const int stampable = (points < static_cast<int>(picks.size()))
                            ? points : static_cast<int>(picks.size());
    DiagLog("SP-STAMP region=%d stamped=%d (budget points=%d)",
            region->id, stampable, points);
    for (int i = 0; i < stampable; ++i)
    {
        const CellStruct cell = picks[static_cast<size_t>(i)];
        const int index = offset + i;

        if (index >= 0 && index < static_cast<int>(waypoints_.size()))
            waypoints_[static_cast<size_t>(index)] = cell;   // sub_68BF50

        MapCell* mapCell = CellAt(cell.X, cell.Y);
        mapCell->CellFlags |= 4;                             // 0x594ac1

        startingPoints_.push_back(StartingPointRecord(index, cell));
    }

    // The leftovers stay on the region (the vanilla's region +0x00).
    std::vector<CellStruct> rest(picks.begin() + stampable, picks.end());
    region->startPointPicks.swap(rest);
}

// ---------------------------------------------------------------------------
// sub_594F40 (0x594F40 - 0x5953F3) - which of the candidates become starting
// points.
//
// Full body in 594870.c. In short:
//
//   points = region->startingPoints
//   want   = F2I64((dword_ABE030 * 0.01 * 12.0 / dword_ABE028 + 2.0) * points)
//            - dword_ABE030 is 0 (its only xref is the read here) and
//              dword_ABE028 is the budget 4, so this is 2 * points;
//   limit  = want, capped at the candidate count. When points == 0 the whole
//            candidate list is used instead (and a list that is empty as well
//            answers an empty pick list).
//
//   First pick: over every pair (i, j), j > i, of candidates compute
//       d = sqrt(dx^2 + dy^2) + (mark_i != mark_j ? 20 : 0)
//   where the marks are the cells' work[+14] region marks, and keep the i of
//   the largest d (strict >, so the first maximum wins). That cell is the one
//   whose farthest partner is farthest.
//
//   Then fill: while (picks < limit) append the candidate whose MINIMUM distance
//   to the already picked cells is the largest (same distance formula). The pool
//   is not consumed, but a picked cell sits at distance 0 from itself once the
//   pick list is non-empty, so nothing is ever picked twice.
//
//   The comparison seeds are -1.0 for the first phase and 9999999.0 for the
//   inner minimum of the second, exactly as the vanilla.
//
// No RNG is consumed.
// ---------------------------------------------------------------------------
std::vector<CellStruct> RandomMapGenerator::ChooseStartingPointCells(
        const MapRegion* region, const std::vector<CellStruct>& candidates)
{
    std::vector<CellStruct> picks;
    if (region == nullptr)
        return picks;

    const int points = region->startingPoints;
    const int candidateCount = static_cast<int>(candidates.size());

    // dword_ABE030 = the rolled TiberiumLayout option and dword_ABE028 = the
    // player count; the vanilla's shape stays visible.
    const double wantDouble =
        (static_cast<double>(globalOptions_.tiberiumLayout) * 0.01 * 12.0
         / static_cast<double>(config_.playerCount) + 2.0)
        * static_cast<double>(points);
    int want = F2I64(wantDouble);

    int limit = want;                                       // vanilla's v36
    if (points == 0 && candidateCount > 0)
    {
        limit = candidateCount;
        want = limit;
    }
    if (want > candidateCount || want == 0)
    {
        if (points == 0)
            return picks;
        limit = candidateCount;
    }

    const int side = size_.workSide;

    // The cell's work[+14] region mark, -1 when the work array is missing (the
    // vanilla's `v9 ? ... : -1`).
    const std::vector<CellStruct>& pool = candidates;

    // ---- the first pick (0x595002 - 0x595198) -----------------------------
    if (candidateCount > 1 && limit > 0)
    {
        double best = -1.0;
        int bestIndex = -1;
        for (int i = 0; i + 1 < candidateCount; ++i)
        {
            const CellStruct a = pool[static_cast<size_t>(i)];
            const int markA = workCells_[a.X + side * a.Y].data[14];
            for (int j = i + 1; j < candidateCount; ++j)
            {
                const CellStruct b = pool[static_cast<size_t>(j)];
                const int markB = workCells_[b.X + side * b.Y].data[14];
                const int dx = a.X - b.X;
                const int dy = a.Y - b.Y;
                const double d = std::sqrt(static_cast<double>(dx * dx + dy * dy))
                               + (markA != markB ? 20 : 0);
                if (j != 0 && d > best)                     // 0x5950fd
                {
                    best = d;
                    bestIndex = i;
                }
            }
        }
        if (bestIndex != -1)
            picks.push_back(pool[static_cast<size_t>(bestIndex)]);
    }

    // ---- the fill (0x595198 - 0x5953f3) -----------------------------------
    while (static_cast<int>(picks.size()) < limit)
    {
        double best = -1.0;
        int bestIndex = -1;
        for (int i = 0; i < candidateCount; ++i)
        {
            const CellStruct a = pool[static_cast<size_t>(i)];
            const int markA = workCells_[a.X + side * a.Y].data[14];

            double nearest = 9999999.0;
            for (size_t j = 0; j < picks.size(); ++j)
            {
                const CellStruct b = picks[j];
                const int markB = workCells_[b.X + side * b.Y].data[14];
                const int dx = a.X - b.X;
                const int dy = a.Y - b.Y;
                const double d =
                    std::sqrt(static_cast<double>(dx * dx + dy * dy))
                    + (markA != markB ? 20 : 0);
                if (d < nearest)
                    nearest = d;
            }

            if (nearest > best)
            {
                best = nearest;
                bestIndex = i;
            }
        }

        if (bestIndex == -1)
            break;                                          // no candidates left
        picks.push_back(pool[static_cast<size_t>(bestIndex)]);
    }

    return picks;
}

// ---------------------------------------------------------------------------
// Locate one of the game's INI files: next to the executable first, then one and
// two levels up, then the project's rules-INI folder - the same candidate list
// LoadOverlayTypes (MapGenRecalc.cpp) uses. False when none of them exists.
// ---------------------------------------------------------------------------
static bool FindGameIni(const wchar_t* fileName, char* out, int outSize)
{
    // [FA2sp] One resolver for every INI the generator reads - see
    // RandomMapGenerator::ResolveGameIni.
    wchar_t path[MAX_PATH] = L"";
    if (!RandomMapGenerator::ResolveGameIni(fileName, path, MAX_PATH))
        return false;
    WideCharToMultiByte(CP_ACP, 0, path, -1, out, outSize, nullptr, nullptr);
    return true;
}

// ---------------------------------------------------------------------------
// Read the rules' neutral tech list and each entry's art foundation.
// ---------------------------------------------------------------------------
void RandomMapGenerator::LoadNeutralTechBuildings()
{
    neutralTechBuildings_.clear();

    char rulesPath[MAX_PATH];
    if (!FindGameIni(L"rulesmd.ini", rulesPath, MAX_PATH))
        return;

    char list[512] = "";
    RmReadString("AI", "NeutralTechBuildings", "", list, sizeof(list), rulesPath);
    list[strcspn(list, ";")] = '\0';

    char artPath[MAX_PATH];
    const bool haveArt = FindGameIni(L"artmd.ini", artPath, MAX_PATH);

    constexpr struct { const char* name; int score, width, height; } standard[] = {
        {"CAMACH", 10, 3, 3}, {"CAOUTP", 3, 4, 3}, {"CATHOSP", 8, 6, 4},
        {"CAAIRP", 6, 3, 3}, {"CAOILD", 6, 2, 2}, {"CASLAB", 8, 3, 3},
        {"CAPOWR", 4, 2, 2}
    };
    const auto addType = [&](const char* name) {
        if (!*name || std::any_of(neutralTechBuildings_.begin(), neutralTechBuildings_.end(),
            [&](const auto& type) { return !_stricmp(name, type.name); })) return;

        NeutralTechBuilding entry;
        strncpy_s(entry.name, name, _TRUNCATE);
        for (const auto& type : standard) {
            if (_stricmp(name, type.name)) continue;
            entry.score = type.score;
            entry.width = type.width;
            entry.height = type.height;
            break;
        }

        if (haveArt)
        {
            char image[64] = "";
            RmReadString(name, "Image", "", image,
                                     sizeof(image), artPath);

            char value[32] = "";
            if (image[0] != '\0')
                RmReadString(image, "Foundation", "", value,
                                         sizeof(value), artPath);
            if (value[0] == '\0')
                RmReadString(name, "Foundation", "", value,
                                         sizeof(value), artPath);

            int w = 0;
            int h = 0;
            if (value[0] != '\0' && sscanf_s(value, "%dx%d", &w, &h) == 2
                && w > 0 && h > 0)
            {
                entry.width = w;
                entry.height = h;
            }
        }

        neutralTechBuildings_.push_back(entry);
        DiagLog("TECH-TYPE name=%s score=%d foundation=%dx%d",
            entry.name, entry.score, entry.width, entry.height);
    };

    char* context = nullptr;
    for (char* name = strtok_s(list, ",", &context); name; name = strtok_s(nullptr, ",", &context)) {
        name += strspn(name, " \t");
        name[strcspn(name, " \t")] = '\0';
        addType(name);
    }

    // The stock rules define the capturable lab outside the AI's list.
    char capturable[16];
    RmReadString("CASLAB", "Capturable", "", capturable, sizeof(capturable), rulesPath);
    if (!_stricmp(capturable, "yes") || !_stricmp(capturable, "true"))
        addType("CASLAB");
}

// ---------------------------------------------------------------------------
// LoadMultiplayerHouses - the [Houses] ledger the multiplayer (.yrm) layout
// writes.
//
// FA2's multiplayer branch (CHouses::OnPreparehouses, Houses.cpp:253-284) takes
// the country list straight from the rules INI's [Countries] section and, for
// every country, registers the country name itself as a map house and stores
// that country's Color from the rules [<country>] section. The keys keep the
// [Countries] index order, so the .yrm carries the rules numbering
// (0=Americans ... 12=Neutral, 13=Special). A multiplayer map has no
// [Countries] section of its own - the shipped .yrm files match.
//
// The rules INI is located the same way LoadNeutralTechBuildings does it. When
// it is missing the list stays empty and SaveMapFile falls back to the neutral
// house alone.
// ---------------------------------------------------------------------------
void RandomMapGenerator::LoadMultiplayerHouses()
{
    multiplayerHouses_.clear();

    char rulesPath[MAX_PATH];
    if (!FindGameIni(L"rulesmd.ini", rulesPath, MAX_PATH))
        return;

    // Win32 profile reads retain inline comments. Resolve the country section
    // with its actual identifier before copying either identifier to the map.
    const auto readIdentifier = [&](const char* section, const char* key)
    {
        char buffer[64] = "";
        RmReadString(section, key, "", buffer, sizeof(buffer), rulesPath);
        if (auto* comment = std::strchr(buffer, ';'))
            *comment = '\0';
        const std::string value(buffer);
        const auto first = value.find_first_not_of(" \t\r\n");
        if (first == std::string::npos)
            return std::string{};
        return value.substr(first, value.find_last_not_of(" \t\r\n") - first + 1);
    };

    // The keys are contiguous from 0, so stop at the first missing identifier.
    for (int index = 0; index < 64; ++index)
    {
        char key[16];
        sprintf_s(key, sizeof(key), "%d", index);

        const auto country = readIdentifier("Countries", key);
        if (country.empty())
            break;

        MultiplayerHouse house;
        strncpy_s(house.country, country.c_str(), _TRUNCATE);
        const auto color = readIdentifier(country.c_str(), "Color");
        strncpy_s(house.color, color.empty() ? "Grey" : color.c_str(), _TRUNCATE);
        multiplayerHouses_.push_back(house);
    }

    DiagLog("HOUSES-DIAG LoadMultiplayerHouses: countries=%d",
            static_cast<int>(multiplayerHouses_.size()));
}

// ---------------------------------------------------------------------------
// The foundation fit test of sub_595400's inner loop (0x595548 - 0x5955e5).
//
// The vanilla walks the cell list BuildingTypeClass::GetFoundationData answers
// and rejects the position on the first bad cell:
//     pCell->FirstObject                  -> an object is in the way
//     !sub_486380(pCell)                  -> not a placeholder tile
//     pCell->Level != anchorLevel         -> a different layer
//     pCell->LandType == LandType_Rock
//     !IsWithinUsableArea_2(pCell, true)
//     work[cell + 69]                     -> the cliff / shore protection mark
//
// Two mappings to note:
//   - FirstObject: the port has no object chain, so this is
//     AltCellFlags_ContainsBuilding - the same stand-in
//     CreateNeutralBridgeRepairHut uses.
//   - the cell list: the port walks the type's W x H rectangle anchored at the
//     position cell - (col, row), col in [0, W), row in [0, H) - which is what
//     the engine's table holds (sub_45B1C0 fills it row-major from (0,0), and
//     FoundationData is 0x89C900 + Foundation * 120; see the NeutralTechBuilding
//     note in MapGen.h). GetFoundationData (0x45EC20) itself is a getter that
//     ignores includeBib and answers an empty list when the field is 0. The art
//     INI's AddOccupy / RemoveOccupy keys build the separate FoundationOutside
//     field, so they do not belong in this test.
// ---------------------------------------------------------------------------
bool RandomMapGenerator::FoundationFitsAt(CellStruct base, int level,
    int width, int height, int offshoreIsland, const std::set<MapGenConnections::XY>* bridgeRelayFloor)
{
    const int side = size_.workSide;

    for (int row = 0; row < height; ++row)
    {
        for (int col = 0; col < width; ++col)
        {
            const int16_t x = static_cast<int16_t>(base.X + col);
            const int16_t y = static_cast<int16_t>(base.Y + row);

            const MapCell* cell = GetCellAt(x, y);
            if (!cell || (cell->AltFlags & AltCellFlags_ContainsBuilding) != 0 || IsStartClearArea(x,y)
                || IsHighBridgeObjectClearance(x, y))
                return false;
            if (!IsPlaceholderTile(cell) && !(bridgeRelayFloor && IsGreenGroundTile(cell)))
                return false;
            if (cell->Level != level)                     // 0x5955b5
                return false;
            if (cell->LandType == 3)                      // 0x5955bf LandType_Rock
                return false;
            if (!IsWithinUsableArea(CellStruct{ x, y }, true))   // 0x5955c8
                return false;
            if (bridgeRelayFloor) {
                const MapGenConnections::XY at{x, y};
                if (!bridgeRelayFloor->count(at) || cell->SlopeIndex || cell->OverlayTypeIndex >= 0
                    || IsWoodBridgeLanding(x, y) || protectedLandRouteCells_.count(at)) return false;
            } else if (offshoreIsland) {
                // These cells were marked to preserve the native island during terrain edits.
                const auto floor = offshoreIslandFloors_.find({x,y});
                if (floor == offshoreIslandFloors_.end() || floor->second != offshoreIsland
                    || cell->SlopeIndex || cell->OverlayTypeIndex >= 0) return false;
            } else if (workCells_[x + side * y].Byte(69) != 0)   // 0x5955d6
                return false;
        }
    }
    return true;
}

// ---------------------------------------------------------------------------
// Record a neutral tech building and reserve its full foundation.
//
// Vanilla ends a successful placement with Unlimbo, which threads the new
// BuildingClass onto the object chain of EVERY foundation cell - that is what
// makes the FirstObject clause of FoundationFitsAt reject a later building that
// overlaps it. The port has no object chain, so each foundation cell of the
// W x H rectangle takes the same AltCellFlags_ContainsBuilding stand-in
// CreateNeutralBridgeRepairHut uses, and the building itself is appended to
// structures_ (the .map [Structures] source; see MapStructure).
// ---------------------------------------------------------------------------
void RandomMapGenerator::RecordPlacedBuilding(CellStruct base,
                                              const char* typeName,
                                              int width, int height)
{
    structures_.push_back(MapStructure(base, typeName, "Neutral House", 0 /*North*/));

    for (int row = 0; row < height; ++row)
    {
        for (int col = 0; col < width; ++col)
        {
            CellAt(static_cast<int16_t>(base.X + col),
                   static_cast<int16_t>(base.Y + row))->AltFlags
                |= AltCellFlags_ContainsBuilding;
        }
    }
}

// ---------------------------------------------------------------------------
// Step 2 - sub_5A1FB0 (0x5A1FB0 - 0x5A21AF): paint each starting point's
// surroundings.
//
// Full body in 598E9E_CreatingStartingPoints.c. For every starting point i
// (0-based, count = startingPointCount_):
//
//   1. coords = waypoints_[i]                           (GetWaypointCoords)
//   2. clear every diamond cell's work byte +15 (the start mark) to 0
//   3. seed: work[coords + 15] = i + 1, and push a distance-0 node for coords
//   4. flood: pop the nearest node. Once 400 cells have been painted the whole
//      point is done; otherwise stamp the popped cell's work byte +69 = 1 (the
//      "starting point" protection mark the hill stage avoids), then look at
//      its eight neighbours - an in-diamond neighbour whose +15 mark is 0 and
//      whose tile is a placeholder (sub_486380) goes into the pool with its
//      straight-line distance to the starting point, gets marked with i + 1 and
//      is pushed.
//   5. repeat until the heap drains; then the next starting point.
//
// No RNG. Always answers true (the stage's retry loop ends here).
//
// Two things about the vanilla's buffers:
//   - the pool is 800 nodes and a push is skipped once count + 1 reaches 800
//     (`if (v34 < v6[1])`), so a node discovered after that keeps its +15 mark
//     but is never queued. StartFloodHeap keeps that rule.
//   - the pool itself is modelled as a vector reserved to 3201 entries: the
//     flood paints at most 400 cells and every painted cell adds at most 8
//     nodes, so 1 + 400 * 8 is a hard bound and the heap's pointers stay valid.
//     The vanilla writes past its 800 nodes when a flood discovers that many
//     (undefined behaviour there, and not reproducible here).
// ---------------------------------------------------------------------------
bool RandomMapGenerator::PaintStartingPointTerrain()
{
    if (workCells_ == nullptr || cellSlots_ == nullptr)
        return true;

    static const int16_t kDirX[8] = { 0, 1, 1, 1, 0, -1, -1, -1 };
    static const int16_t kDirY[8] = { -1, -1, 0, 1, 1, 1, 0, -1 };

    const int side = size_.workSide;
    startHillFlats_.assign(static_cast<size_t>(side)*side,0);

    for (int i = 0; i < startingPointCount_; ++i)
    {
        if (i >= static_cast<int>(waypoints_.size()))
            break;                          // no waypoint stamped that far
        const CellStruct start = waypoints_[static_cast<size_t>(i)];

        for (int y = start.Y - kStartClearOuter; y <= start.Y + kStartClearOuter + 1; ++y)
            for (int x = start.X - kStartClearOuter; x <= start.X + kStartClearOuter + 1; ++x)
            {
                if (!CellExists(static_cast<int16_t>(x), static_cast<int16_t>(y))) continue;
                WorkAt(x, y).Byte(69) = 1;
                startHillFlats_[x + side * y] = 1;
            }

        std::vector<StartFloodNode> pool;
        pool.reserve(1 + 400 * 8);
        StartFloodHeap heap;

        // ---- clear every diamond cell's start mark ------------------------
        {
            CellIterator it;
            it.Reset(cellSlots_, size_.mapWidth, slotStride_);
            while (MapCell* cell = it.Next())
            {
                const int16_t x = static_cast<int16_t>(cell->MapCoords & 0xFFFF);
                const int16_t y = static_cast<int16_t>((uint32_t)cell->MapCoords >> 16);
                workCells_[x + side * y].data[15] = 0;
            }
        }

        const int mark = i + 1;

        // ---- the seed ------------------------------------------------------
        pool.push_back(StartFloodNode{ start, 0.0f });
        workCells_[start.X + side * start.Y].data[15] = mark;
        heap.Push(&pool[0]);

        // ---- the flood -----------------------------------------------------
        int painted = 0;
        StartFloodNode* node = heap.Pop();
        while (node != nullptr)
        {
            if (painted >= 400)
                break;

            const CellStruct cur = node->coords;
            workCells_[cur.X + side * cur.Y].Byte(69) = 1;
            startHillFlats_[cur.X + side * cur.Y]=1;

            for (int dir = 0; dir < 8; ++dir)
            {
                const int16_t nx = static_cast<int16_t>(cur.X + kDirX[dir]);
                const int16_t ny = static_cast<int16_t>(cur.Y + kDirY[dir]);
                if (!CellExists(nx, ny))
                    continue;
                if (workCells_[nx + side * ny].data[15] != 0)
                    continue;

                MapCell* cell = CellAt(nx, ny);
                if (!IsPlaceholderTile(cell))               // sub_486380
                    continue;

                const int dx = nx - start.X;
                const int dy = ny - start.Y;

                StartFloodNode entry;
                entry.coords = CellStruct{ nx, ny };
                entry.distance = static_cast<float>(
                    std::sqrt(static_cast<double>(dx * dx + dy * dy)));

                pool.push_back(entry);
                workCells_[nx + side * ny].data[15] = mark;
                heap.Push(&pool.back());
            }

            ++painted;
            node = heap.Pop();
        }

        DiagLog("SP-PAINT pt%d start=(%d,%d) painted=%d",
                i, start.X, start.Y, painted);
    }

    // Diagnostic: for every pair of start points, check whether they are connected along
    // "placeholder / passable, same height" cells, and whether the middle of the path is
    // covered by any byte69 protected zone.
    if (startingPointCount_ >= 2)
    {
        static const int16_t pDX[4] = { 0, 1, 0, -1 };
        static const int16_t pDY[4] = { -1, 0, 1, 0 };
        for (int a = 0; a < startingPointCount_; ++a)
            for (int b = a + 1; b < startingPointCount_; ++b)
            {
                const CellStruct sa = waypoints_[static_cast<size_t>(a)];
                const CellStruct sb = waypoints_[static_cast<size_t>(b)];
                const int lvl = CellAt(sa.X, sa.Y)->Level;
                std::vector<int> q;
                std::vector<unsigned char> seen(static_cast<size_t>(side) * side, 0);
                q.push_back(sa.X + side * sa.Y);
                seen[sa.X + side * sa.Y] = 1;
                bool reachable = false;
                int pathLen = 0;
                std::vector<int> parent(static_cast<size_t>(side) * side, -1);
                size_t head = 0;
                while (head < q.size())
                {
                    const int idx = q[head++];
                    const int px = idx % side, py = idx / side;
                    if (px == sb.X && py == sb.Y) { reachable = true; break; }
                    for (int d = 0; d < 4; ++d)
                    {
                        const int nx = px + pDX[d], ny = py + pDY[d];
                        if (nx < 0 || ny < 0 || nx >= side || ny >= side)
                            continue;
                        const int ni = nx + side * ny;
                        if (seen[ni])
                            continue;
                        if (!CellExists(static_cast<int16_t>(nx), static_cast<int16_t>(ny)))
                            continue;
                        const MapCell* nc = CellAt(nx, ny);
                        if (nc->Passability != PassabilityType_Passable || nc->Level != lvl)
                            continue;
                        seen[ni] = 1;
                        parent[ni] = idx;
                        q.push_back(ni);
                    }
                }
                if (reachable)
                {
                    int cur = sb.X + side * sb.Y;
                    int unprotected = 0, total = 0;
                    while (cur >= 0)
                    {
                        ++total;
                        if (workCells_[cur].Byte(69) == 0)
                            ++unprotected;
                        if (cur == sa.X + side * sa.Y)
                            break;
                        cur = parent[cur];
                    }
                    pathLen = total;
                    DiagLog("SP-PATHTEST %d->%d lvl=%d reachable=YES path=%d unprotected69=%d",
                            a, b, lvl, pathLen, unprotected);
                }
                else
                {
                    DiagLog("SP-PATHTEST %d->%d lvl=%d reachable=NO (a=(%d,%d)L%d b=(%d,%d)L%d)",
                            a, b, lvl, sa.X, sa.Y,
                            CellAt(sa.X, sa.Y)->Level, sb.X, sb.Y,
                            CellAt(sb.X, sb.Y)->Level);
                }
            }
    }

    return true;
}
